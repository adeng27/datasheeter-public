// R12: picture, route 2: two-exposure linear merge (short at E_sel, long at
// E_long <= 8 x E_sel), shadow-safe.  Built on r8-picture.c (same solid,
// pipeline_ctrl, metering, orientation and light checks).
//
// One power-up, five streams (a restart needs a reset, LESSONS R5).  Order:
//
//   stream A0  (0x0101 = 0):
//     bayer_order (solid part, before pipeline_ctrl): S1, then S1x (R<->B)
//     pipeline_ctrl (the FIRST image sent): colour bars -> gray8 192x108,
//         'pipeline_ctrl-repeat', colour bars at IMX_BINNED_EXPOSURE_MIN
//     metric controls (synthetic uniform / LCG)
//     metering: R8's series and rule -> E_sel; then E_long (largest E_k <= 8 E_sel)
//     triple S (E_sel), L (E_long), S2 (E_sel), each the first frame after settle;
//         S is frame A0; merge -> 'picture'; INFO: S alone through the single-frame pipeline
//     frame at IMX_BINNED_EXPOSURE_MIN (light_scene_ratio_pm; not sent)
//   streams H, V, R (0x0101 = 1, 2, 3): solid S1 (INFO), scene frame at E_sel
//   stream A0' (0x0101 = 0): scene frame A0', second triple -> 'picture-end'
//
// Host-side verdicts: tools/r12_judge.py (decode, LUT, band test, scene_test,
// the --serve blind panel).
#include "rpi.h"
#include "dtest.h"
#include "host.h"
#include "host-hw.h"
#include "device-facts.h"
#include "imx-cci.h"
#include "imx-config.h"
#include "cam-rx.h"
#include "cam-grab.h"
#include "build-audit.h"

#define Z 0                     // our choice: zero / index 0
#define ONE 1                   // our choice: one / increment
#define TWO 2                   // our choice: two (row parities, sites per row)
#define THREE 3                 // our choice: three (RGB channels, the third transform)
#define R12_ON 1                 // our choice: host_cam_connector_power() on
#define R12_OFF 0                // our choice: ... off
#define R12_LO 0                 // our choice: host_gpio_read() value of a low pin
#define R12_W8 1                 // our choice: 1-byte register access (ORIENTATION)
#define R12_W16 2                // our choice: 2-byte register access
#define R12_BAD 0xffffffff       // our choice: "no value read" marker
#define R12_CAP 0x01000000       // our choice: capture buffer (HOST-LESSONS safe 0x01000000-0x06000000)
#define R12_PARK 0x01800000      // our choice: park buffer (capture + 8 MB)
#define R12_META 0x01C00000      // our choice: meta buffer (LESSONS: real buffer >= 5760 bytes)
#define R12_META_BYTES 0x3000    // our choice: 12 KB meta buffer
#define R12_SLACK 0x10000        // our choice: 64 KB inside IBEA past the frame (sentinel-checked)
#define R12_LUMA0 0x02000000     // our choice: quad-luma frames (10 x 373248 bytes)
#define R12_LUMA_STEP 0x60000    // our choice: 384 KB per quad-luma frame
#define R12_LIN 0x02800000       // our choice: linear downscaled RGB (int32, <= 384x216x3)
#define R12_PIC1 0x02C00000      // our choice: luma of the first picture (stillness)
#define R12_PIC2 0x02D00000      // our choice: luma of the end picture / synthetic images / scratch
#define R12_SENT 0x5A5AA5A5      // our choice: sentinel word for the capture slack
#define R12_SETTLE 4             // our choice: frames skipped after a change (LESSONS R7)
#define R12_FRAME_US_MAX 1000000 // our choice: per-frame timeout bound (> 0xFFFF lines x 13.4 us)
#define R12_STOP_US 10000        // our choice: wait after standby before the receiver stops (as R7)
#define R12_SITES 4              // our choice: 2x2 Bayer site positions
#define R12_ROI 1024             // our choice: rung spec, central 1024x1024 for site means
#define R12_QL 4                 // our choice: rung spec, quad luma = 2x2 quads = 4x4 pixels -> 576x324
#define R12_PIC_DS 6             // our choice: rung spec, 2304x1296 -> 384x216 (3x3 quads)
#define R12_CTRL_DS 12           // our choice: rung spec, pipeline_ctrl 192x108 (6x6 quads)
#define R12_Q 16                 // our choice: linear image fixed point (1/16 code)
#define R12_GQ 16                // our choice: white-balance gain fixed point (Q16)
#define R12_LUT_BITS 12          // our choice: gamma LUT index resolution (4096 steps of full scale)
#define R12_LIMBS 6              // our choice: 6 x 32-bit limbs (> 170 bits) for the exact gamma LUT
#define R12_LIMB_BITS 32         // our choice: bits per limb
#define R12_LUT_P1 16            // our choice: logged LUT probe index (low end)
#define R12_LUT_P2 66            // our choice: logged LUT probe index (the old floor, ~1.6 percent)
#define R12_GAMMA_NUM 5          // our choice: gamma 1/2.2 = 5/11: out^11 = in^5
#define R12_GAMMA_DEN 11         // our choice: (see R12_GAMMA_NUM)
#define R12_OUT_MAX 255          // our choice: 8-bit output full scale
#define R12_YR 77                // our choice: luma weights (Rec.601 x 256): R
#define R12_YG 150               // our choice: G
#define R12_YB 29                // our choice: B
#define R12_YSH 8                // our choice: luma weight shift (/256)
#define R12_ORI_H 1              // our choice: 0x0101 h-mirror (imx.orientation.addr bit 0)
#define R12_ORI_V 2              // our choice: 0x0101 v-flip (imx.orientation.addr bit 1)
#define R12_MARGIN 3             // our choice: rung spec, orientation margin > 3x repeat error
#define R12_SEP 5                // our choice: rung spec, site-mean separation > 5x repeat spread
#define R12_STD_MIN 20           // our choice: rung spec, luma std > 20 (of 255)
#define R12_CORR_MIN 800         // our choice: rung spec, adjacent correlation > 0.8 (per mille)
#define R12_CLIP_PCT 1           // our choice: rung spec, < 1 percent clipped
#define R12_STILL_DIV 4          // our choice: rung spec, end-picture mean abs diff < std/4
#define R12_COLS_PCT 99          // our choice: rung spec, column constant in >= 99 percent
#define R12_BANDS_MIN 4          // our choice: rung spec, >= 4 bands
#define R12_HALF 128             // our choice: uniform synthetic value
#define R12_LCG_SEED 12345       // our choice: synthetic noise seed
#define R12_LCG_A 1664525        // our choice: LCG multiplier (Numerical Recipes)
#define R12_LCG_C 1013904223     // our choice: LCG increment (Numerical Recipes)
#define R12_LCG_SH 24            // our choice: top byte of the LCG state
#define R12_PCT 100              // our choice: percent scale
#define R12_PERMILLE 1000        // our choice: per-mille / milli scale
#define R12_BYTE_BITS 8          // our choice: bits per byte
#define R12_HIST_B 256           // our choice: byte histogram bins
#define R12_TRANSFORMS 4         // our choice: identity, h-mirror, v-flip, rotate 180
#define R12_SHIFT 1              // our choice: rung spec, +/-1 quad shift search
#define R12_BIG 0x7fffffffffffffffLL // our choice: "larger than any value" start for minima
#define R12_AGAIN_PIC 112        // our choice: rung spec "analogue gain code 112" (valid under both imx.again.min sources, R7)
#define R12_LIGHT_SCENE_PM 100   // our choice: rung spec, scene quad-luma std at minimum exposure < 1/10
#define R12_LIGHT_CB_PM 900      // our choice: rung spec, colour bars keep > 0.9 of their std
// R6's colour set S1 (rung spec R6.solid_map; written as in R6, mapping M1: code = v & 0x3FF)
#define S1_R 0x2C5              // our choice: rung spec (R6) S1 red
#define S1_GR 0x5AF             // our choice: rung spec (R6) S1 green (red row)
#define S1_B 0xD30              // our choice: rung spec (R6) S1 blue
#define S1_GB 0x86A             // our choice: rung spec (R6) S1 green (blue row)
#define R12_UNIF_PM 999          // our choice: rung spec, each site >= 99.9 percent uniform
// metering (rung spec R8.metering)
#define R12_MQ 8                 // our choice: Q8 for the sqrt(2) exposure series
#define R12_MAX_K 40             // our choice: series length bound (28 steps + cap needed)
#define R12_PCTL_PM 995          // our choice: rung spec, 99.5th percentile
#define R12_LIN_LO 20            // our choice: rung spec, method-control window 20..900 codes
#define R12_LIN_HI 900           // our choice: (see R12_LIN_LO)
#define R12_LIN_TOL 15           // our choice: rung spec, ratio within 15 percent
#define R12_REP_TOL 5            // our choice: rung spec, repeat within 5 percent
#define R12_PIC_TOL 10           // our choice: rung spec, picture P within 10 percent of P(E_sel)
#define R12_MIN_PAIRS 2          // our choice: rung spec, >= 2 consecutive pairs for the method control
// R12 merge (rung spec R12.metering / R12.merge)
#define R12_BUF_S 0x03000000    // our choice: frame S (4 MB slots, HOST-LESSONS safe range)
#define R12_BUF_L 0x03400000    // our choice: frame L
#define R12_BUF_S2 0x03800000   // our choice: frame S2
#define R12_RHIST 0x03C00000    // our choice: ratio histogram (R12_RBINS words)
#define R12_SHIST1 0x03D00000   // our choice: seam histogram |L/r - S|/S (R12_SBINS words)
#define R12_SHIST2 0x03E00000   // our choice: seam histogram |S2 - S|/S (R12_SBINS words)
#define R12_MEM_END 0x03F00000  // our choice: end of the buffers
#define R12_LONG_X 8            // our choice: rung spec, E_long = largest E_k <= 8 x E_sel
#define R12_LO_PM 10            // our choice: rung spec, INFO S(k) = 1st percentile (10 per mille)
#define R12_LONG_OK_PM 800      // our choice: rung spec, LONG-usable iff every L site <= 0.8 x (1023 - 64) = 767
#define R12_REF_SUM 128         // our choice: rung spec, reference quads need S quad sum >= 128 codes
#define R12_RQ_BITS 12          // our choice: r_meas fixed point Q12 (histogram bin = 1/4096)
#define R12_RBINS_X 16          // our choice: ratio histogram covers 0..16 (x Q12)
#define R12_SBINS_X 4           // our choice: seam histograms cover 0..4 relative (x Q12)
#define R12_R_TOL 5             // our choice: rung spec, r_meas within 5 percent of E_long/E_sel
#define R12_REFS_MIN 1000       // our choice: rung spec, >= 1000 reference quads
#define R12_STILL_TOL 5         // our choice: rung spec, S2's P within 5 percent of S's
#define R12_SEAM_X 2            // our choice: rung spec, seam median <= 2 x the S2-S median
#define R12_LUT_P3 256          // our choice: logged LUT probe index
#define R12_LUT_P4 3000         // our choice: logged LUT probe index
#define R12_LUT_P5 4095         // our choice: logged LUT probe index

#define W DF_IMX_BINNED_WIDTH
#define H DF_IMX_BINNED_HEIGHT
#define STRIDE HW_RAW10_STRIDE(W)
#define IMG_BYTES (STRIDE * H)
#define CODES (ONE << HF_UNICAM_RAW10_BITS)
#define FULL (CODES - ONE)
#define BLACK (DF_IMX_BLACK_LEVEL_16 >> (R12_BYTE_BITS * TWO - HF_UNICAM_RAW10_BITS))
#define HI_SH (HF_UNICAM_RAW10_BITS - R12_BYTE_BITS)
#define GROUP (R12_SITES + ONE)  /* 5-byte RAW10 group: 4 high bytes + 1 low-bits byte */
#define FL_DEF (DF_IMX_BINNED_HEIGHT + DF_IMX_BINNED_VBLANK_DEFAULT)
#define EXP_CAP ((DF_IMX_FRAME_LENGTH_MAX - DF_IMX_EXPOSURE_OFFSET) / DF_IMX_BINNED_EXPOSURE_STEP * DF_IMX_BINNED_EXPOSURE_STEP)
#define EXP_MIN DF_IMX_BINNED_EXPOSURE_MIN
#define LW (W / R12_QL)
#define LH (H / R12_QL)
#define ROI_X0 ((W - R12_ROI) / TWO)
#define ROI_Y0 ((H - R12_ROI) / TWO)
#define ROI_PER_SITE ((R12_ROI / TWO) * (R12_ROI / TWO))
#define PER_SITE ((W / TWO) * (H / TWO))
#define PW (W / R12_PIC_DS)
#define PH (H / R12_PIC_DS)
#define CW (W / R12_CTRL_DS)
#define CH (H / R12_CTRL_DS)
#define LUT_N (ONE << R12_LUT_BITS)
#define RQ_ONE (ONE << R12_RQ_BITS)
#define RBINS (R12_RBINS_X * RQ_ONE)
#define SBINS (R12_SBINS_X * RQ_ONE)
#define LONG_OK ((FULL - BLACK) * R12_LONG_OK_PM / R12_PERMILLE)
_Static_assert(R12_PIC_DS % TWO == Z && R12_CTRL_DS % TWO == Z, "box sizes hold whole quads");
_Static_assert(IMG_BYTES + R12_SLACK <= R12_BUF_L - R12_BUF_S, "frame slots");
_Static_assert(W % R12_QL == Z && H % R12_QL == Z, "quad luma");
_Static_assert(ROI_X0 % TWO == Z && ROI_Y0 % TWO == Z, "ROI keeps parity");
_Static_assert(W % R12_CTRL_DS == Z && H % R12_CTRL_DS == Z && W % R12_PIC_DS == Z && H % R12_PIC_DS == Z, "ds");

// site positions p = (y&1)*2 + (x&1); colour channels
enum { P00, P01, P10, P11 };
enum { C_R, C_G, C_B };
// imx.bayer.order_noflip: RGGB with 0x0101 = 0 (R at 00, G at 01/10, B at 11)
static const unsigned bayer_a0[R12_SITES] = { C_R, C_G, C_G, C_B };
// site permutations: identity, columns swapped, rows swapped, both (index = 0x0101 value predicted)
static const unsigned perm[R12_TRANSFORMS][R12_SITES] = {
    { P00, P01, P10, P11 }, { P01, P00, P11, P10 }, { P10, P11, P00, P01 }, { P11, P10, P01, P00 } };
static const char *perm_name[R12_TRANSFORMS] = { "RGGB(id)", "GRBG(col)", "GBRG(row)", "BGGR(both)" };
static const char *tr_name[R12_TRANSFORMS] = { "identity", "h-mirror", "v-flip", "rot180" };

static const char *st(int s) { return host_i2c_strerror(s); }
static int n_wfail, n_rfail, n_rbbad;
static int ws(int s, const char *what) {
    if(s != HOST_I2C_OK) { n_wfail++; t_note("write %s: %s", what, st(s)); }
    return s == HOST_I2C_OK;
}
static uint32_t rd(uint16_t reg, unsigned n) {
    uint32_t v;
    int s = imx_cci_read(reg, n, &v);
    if(s != HOST_I2C_OK) { n_rfail++; t_note("read %x: %s", reg, st(s)); return R12_BAD; }
    return v;
}
static int wr(uint16_t reg, unsigned n, uint32_t v) {
    ws(imx_cci_write(reg, n, v), "reg");
    uint32_t r = rd(reg, n);
    if(r != v) { n_rbbad++; t_note("readback %x: wrote %x read %x", reg, v, r); }
    return r == v;
}
static void wait_since(uint32_t t0, uint32_t us) { while(t_since(t0) < us) ; }
static int64_t absd(int64_t a) { return a < Z ? -a : a; }
static uint64_t isqrt(uint64_t x) {
    uint64_t r = Z, b = (uint64_t)ONE << (sizeof(uint64_t) * R12_BYTE_BITS - TWO);
    while(b > x) b >>= TWO;
    while(b) {
        if(x >= r + b) { x -= r + b; r = (r >> ONE) + b; } else r >>= ONE;
        b >>= TWO;
    }
    return r;
}
#define MC(x) (int)((x) / R12_PERMILLE), (int)(absd(x) % R12_PERMILLE)

// ------------------------------------------------------------ stream control
static cam_grab_t G;
static host_unicam_cfg_t cfg;
static uint32_t cur_fl;
static int rx_on, streaming;
static uint8_t line_buf[STRIDE];
static uint16_t dec[W];

static void stream_stop(void) {
    if(streaming) ws(imx_stream_off(), "MODE_SELECT standby");
    streaming = Z;
    delay_us(R12_STOP_US);
    if(rx_on) host_unicam_rx_stop();
    rx_on = Z;
}
// (reset +) configure, orientation, pattern off, gains unity, start
static int stream_start(uint32_t orient, int first) {
    int ok = first ? ws(imx_config_binned(NULL), "config") : ws(imx_reset_config_binned(NULL), "reset + config");
    ok = wr(DF_IMX_REG_ORIENTATION, R12_W8, orient) && ok;
    ok = ws(imx_write_test_pattern(DF_IMX_TEST_PATTERN_DISABLE), "TEST_PATTERN") && ok;
    ok = wr(DF_IMX_REG_DIGITAL_GAIN, R12_W16, DF_IMX_DGAIN_UNITY) && ok;
    ok = wr(DF_IMX_REG_WB_GAIN_R, R12_W16, DF_IMX_WB_GAIN_UNITY) && ok;
    ok = wr(DF_IMX_REG_WB_GAIN_B, R12_W16, DF_IMX_WB_GAIN_UNITY) && ok;
    ok = wr(DF_IMX_REG_ANALOG_GAIN, R12_W16, R12_AGAIN_PIC) && ok;
    cur_fl = FL_DEF;
    host_unicam_rx_start(&cfg);
    rx_on = ONE;
    cam_rx_clear();
    streaming = ws(imx_stream_on(), "MODE_SELECT streaming");
    t_note("stream 0x0101=%d: ORIENTATION %x TEST_PATTERN %x ANALOG %d DGAIN %x setup %s", orient,
           rd(DF_IMX_REG_ORIENTATION, R12_W8), rd(DF_IMX_REG_TEST_PATTERN, R12_W16),
           rd(DF_IMX_REG_ANALOG_GAIN, R12_W16), rd(DF_IMX_REG_DIGITAL_GAIN, R12_W16), ok ? "ok" : "BAD");
    return ok && streaming;
}
static void set_exposure(uint32_t e) {
    uint32_t fl = e + DF_IMX_EXPOSURE_OFFSET > FL_DEF ? e + DF_IMX_EXPOSURE_OFFSET : FL_DEF;
    if(fl > cur_fl) wr(DF_IMX_REG_FRAME_LENGTH, R12_W16, fl);   // lengthen before
    wr(DF_IMX_REG_EXPOSURE, R12_W16, e);
    if(fl < cur_fl) wr(DF_IMX_REG_FRAME_LENGTH, R12_W16, fl);   // shorten after
    cur_fl = fl;
}
static uint32_t e_sel;          // R8.metering's selection (final, no retry)
static int scene_settings(uint32_t e) {
    int ok = ws(imx_write_test_pattern(DF_IMX_TEST_PATTERN_DISABLE), "TEST_PATTERN off");
    ok = rd(DF_IMX_REG_TEST_PATTERN, R12_W16) == DF_IMX_TEST_PATTERN_DISABLE && ok;
    ok = rd(DF_IMX_REG_ANALOG_GAIN, R12_W16) == R12_AGAIN_PIC && ok;
    ok = rd(DF_IMX_REG_DIGITAL_GAIN, R12_W16) == DF_IMX_DGAIN_UNITY && ok;
    set_exposure(e);
    return ok;
}
// one frame into buffer a after R12_SETTLE skipped; 1 if complete and the slack untouched.
// cur = the buffer read_row() reads.
static uint32_t cur = R12_CAP;
static int grab_to(uint32_t a) {
    host_mem_fill(a, IMG_BYTES + R12_SLACK, R12_SENT);
    uint32_t bus[ONE] = { HW_RAM_BUS(a) };
    unsigned got = cam_grab(&G, bus, ONE, R12_SETTLE, (R12_SETTLE + THREE) * R12_FRAME_US_MAX, NULL);
    uint32_t first;
    uint32_t slack = host_mem_count_changed(a + IMG_BYTES, R12_SLACK, R12_SENT, &first);
    if(got != ONE || slack) t_note("grab %x: complete %d slack words changed %d", a, got, slack);
    cur = a;
    return got == ONE && !slack;
}
static int grab(void) { return grab_to(R12_CAP); }
static void read_raw(unsigned y) {
    uint32_t a = cur + y * STRIDE;
    for(unsigned i = Z; i < STRIDE; i++) line_buf[i] = GET8(a + i);
}
static void read_row_to(uint32_t buf, unsigned y, uint16_t *out) {
    uint32_t a = buf + y * STRIDE;
    for(unsigned i = Z; i < STRIDE; i++) line_buf[i] = GET8(a + i);
    host_raw10_unpack_line(line_buf, W, out);
}
static void read_row(unsigned y) { read_row_to(cur, y, dec); }

// ------------------------------------------------------------ highlight statistic
// P = max over the four site classes of the 99.5th percentile of (code - black),
// full 2304x1296 frame (rung spec R8.metering).  Histogram filled by the caller.
static uint32_t hist[R12_SITES][CODES];
static void hist_clear(void) { for(unsigned p = Z; p < R12_SITES; p++) for(unsigned c = Z; c < CODES; c++) hist[p][c] = Z; }
static int32_t hist_p(void) {
    uint64_t need = ((uint64_t)PER_SITE * R12_PCTL_PM + R12_PERMILLE - ONE) / R12_PERMILLE;
    int32_t best = -(int32_t)CODES;
    for(unsigned p = Z; p < R12_SITES; p++) {
        uint64_t cum = Z;
        unsigned c = Z;
        for(; c < CODES; c++) { cum += hist[p][c]; if(cum >= need) break; }
        int32_t v = (int32_t)c - BLACK;
        if(v > best) best = v;
    }
    return best;
}
// INFO S = min over the four site classes of the 1st percentile of (code - black)
static int32_t hist_lo(void) {
    uint64_t need = ((uint64_t)PER_SITE * R12_LO_PM + R12_PERMILLE - ONE) / R12_PERMILLE;
    int32_t best = (int32_t)CODES;
    for(unsigned p = Z; p < R12_SITES; p++) {
        uint64_t cum = Z;
        unsigned c = Z;
        for(; c < CODES; c++) { cum += hist[p][c]; if(cum >= need) break; }
        int32_t v = (int32_t)c - BLACK;
        if(v < best) best = v;
    }
    return best;
}
// metering frame: only the histogram (never demosaiced, sent or used as the picture)
static int32_t meter_frame(void) {
    hist_clear();
    for(unsigned y = Z; y < H; y++) {
        read_row(y);
        unsigned par = (y % TWO) * TWO;
        for(unsigned x = Z; x < W; x++) hist[par + x % TWO][dec[x]]++;
    }
    return hist_p();
}

// ------------------------------------------------------------ frame reductions
typedef struct {
    int ok;
    int64_t site[R12_SITES];         // site means, central 1024x1024, milli-codes
    int32_t p;                      // highlight statistic P (logged)
} scene_t;
// A0, H, V, R, A0', the scene at the minimum exposure (picture-dark), colour
// bars at their exposure / at the minimum, the picture frame
enum { F_A0, F_H, F_V, F_R, F_A0P, F_DARK, F_CB, F_CB0, F_PIC, F_N };
static scene_t S[F_N];
static const char *fname[F_N] = { "A0", "H", "V", "R", "A0'", "dark", "cbars", "cbars-dark", "S2" };
static volatile uint16_t *luma(unsigned f) { return (volatile uint16_t *)(R12_LUMA0 + f * R12_LUMA_STEP); }
static uint32_t lacc[LW];

// quad luma (sum of each 4x4 block = 2x2 quads, independent of Bayer order), site means, P
static void reduce(unsigned f) {
    uint64_t sum[R12_SITES] = { Z };
    volatile uint16_t *L = luma(f);
    hist_clear();
    for(unsigned y = Z; y < H; y++) {
        read_row(y);
        unsigned par = (y % TWO) * TWO;
        if(y % R12_QL == Z) for(unsigned i = Z; i < LW; i++) lacc[i] = Z;
        for(unsigned x = Z; x < W; x++) { lacc[x / R12_QL] += dec[x]; hist[par + x % TWO][dec[x]]++; }
        if(y % R12_QL == R12_QL - ONE) for(unsigned i = Z; i < LW; i++) L[(y / R12_QL) * LW + i] = (uint16_t)lacc[i];
        if(y >= ROI_Y0 && y < ROI_Y0 + R12_ROI)
            for(unsigned x = ROI_X0; x < ROI_X0 + R12_ROI; x++) sum[par + x % TWO] += dec[x];
    }
    for(unsigned p = Z; p < R12_SITES; p++) S[f].site[p] = (int64_t)(sum[p] * R12_PERMILLE / ROI_PER_SITE);
    S[f].p = hist_p();
    t_note("frame %s: sites 00 %d.%d 01 %d.%d 10 %d.%d 11 %d.%d; P %d%s", fname[f], MC(S[f].site[P00]),
           MC(S[f].site[P01]), MC(S[f].site[P10]), MC(S[f].site[P11]), (int)S[f].p, S[f].ok ? "" : " (grab BAD)");
}

// ------------------------------------------------------------ solid pattern (raw high bytes)
// register order of the arrays: R, GR, GB, B (= the site each should land on)
static const char *sol_name[R12_SITES] = { "R", "GR", "GB", "B" };
static const uint32_t S1v[R12_SITES] = { S1_R, S1_GR, S1_GB, S1_B };
static const uint32_t S1x[R12_SITES] = { S1_B, S1_GR, S1_GB, S1_R };   // R and B exchanged
static const uint16_t sol_reg[R12_SITES] = { DF_IMX_REG_TEST_PATTERN_R, DF_IMX_REG_TEST_PATTERN_GR,
                                            DF_IMX_REG_TEST_PATTERN_GB, DF_IMX_REG_TEST_PATTERN_B };
static uint8_t hi_of(uint32_t v) { return (uint8_t)((v & FULL) >> HI_SH); }   // imx.test_pattern.solid M1
typedef struct { int ok; uint8_t mode[R12_SITES]; uint32_t cnt[R12_SITES]; } solid_t;
static uint32_t hib[R12_SITES][R12_HIST_B];
static int solid_capture(const uint32_t *v, solid_t *s, const char *tag) {
    int ok = ONE;
    for(unsigned r = Z; r < R12_SITES; r++) {
        ok = ws(imx_cci_write(sol_reg[r], R12_W16, v[r]), sol_name[r]) && ok;
        uint32_t rb = rd(sol_reg[r], R12_W16);
        ok = rb == (v[r] & FULL) && ok;     // M1: the register keeps v & 0x3FF (R6 readback)
    }
    ok = ws(imx_write_test_pattern(DF_IMX_TEST_PATTERN_SOLID), "SOLID") && ok;
    ok = rd(DF_IMX_REG_TEST_PATTERN, R12_W16) == DF_IMX_TEST_PATTERN_SOLID && ok;
    ok = grab() && ok;
    for(unsigned p = Z; p < R12_SITES; p++) for(unsigned b = Z; b < R12_HIST_B; b++) hib[p][b] = Z;
    for(unsigned y = Z; y < H; y++) {
        read_raw(y);
        unsigned par = (y % TWO) * TWO;
        for(unsigned g = Z; g < STRIDE / GROUP; g++)
            for(unsigned b = Z; b < R12_SITES; b++) hib[par + b % TWO][line_buf[g * GROUP + b]]++;
    }
    for(unsigned p = Z; p < R12_SITES; p++) {
        unsigned m = Z;
        for(unsigned b = Z; b < R12_HIST_B; b++) if(hib[p][b] > hib[p][m]) m = b;
        s->mode[p] = (uint8_t)m;
        s->cnt[p] = hib[p][m];
    }
    s->ok = ok;
    t_note("solid %s: regs R/GR/GB/B %x %x %x %x (hi %x %x %x %x); high-byte modes 00 %x (%d) 01 %x (%d) 10 %x (%d) 11 %x (%d) "
           "of %d; setup %d", tag, v[Z], v[ONE], v[TWO], v[THREE], hi_of(v[Z]), hi_of(v[ONE]), hi_of(v[TWO]), hi_of(v[THREE]),
           s->mode[P00], s->cnt[P00], s->mode[P01], s->cnt[P01], s->mode[P10], s->cnt[P10], s->mode[P11], s->cnt[P11],
           PER_SITE, ok);
    return ok;
}
// which register (index into v) is at position p, R12_SITES if none or not >= 99.9 percent uniform
static unsigned solid_reg_at(const solid_t *s, const uint32_t *v, unsigned p) {
    if((uint64_t)s->cnt[p] * R12_PERMILLE < (uint64_t)R12_UNIF_PM * PER_SITE) return R12_SITES;
    unsigned found = R12_SITES, n = Z;
    for(unsigned r = Z; r < R12_SITES; r++) if(hi_of(v[r]) == s->mode[p]) { found = r; n++; }
    return n == ONE ? found : R12_SITES;
}

// ------------------------------------------------------------ picture pipeline
static uint8_t lut[LUT_N + ONE];
// lut[i] = round(255 * (i / LUT_N)^(5/11)), exact in integers (no fixed-point underflow; the
// Q30 bisection of attempts <= R8-20261116-125816 floored every input below ~1.6 percent of
// full scale at 39): lut[i] = the largest o in 1..255 with ((o - 1/2) / 255)^11 <= (i / LUT_N)^5,
// i.e. (2o - 1)^11 * LUT_N^5 <= i^5 * 510^11, else 0.  Multi-limb integers (< 2^170).
typedef struct { uint32_t l[R12_LIMBS]; } big_t;
static void big_set(big_t *b, uint32_t v) { for(unsigned k = Z; k < R12_LIMBS; k++) b->l[k] = Z; b->l[Z] = v; }
static void big_mul(big_t *b, uint32_t m) {
    uint64_t c = Z;
    for(unsigned k = Z; k < R12_LIMBS; k++) { c += (uint64_t)b->l[k] * m; b->l[k] = (uint32_t)c; c >>= R12_LIMB_BITS; }
}
static void big_pow(big_t *b, uint32_t base, unsigned n, uint32_t f, unsigned fn) {   // base^n * f^fn
    big_set(b, ONE);
    while(n--) big_mul(b, base);
    while(fn--) big_mul(b, f);
}
static int big_le(const big_t *a, const big_t *b) {
    for(unsigned k = R12_LIMBS; k-- > Z; ) if(a->l[k] != b->l[k]) return a->l[k] < b->l[k];
    return ONE;
}
static big_t lut_edge[R12_OUT_MAX + ONE];       // (2o - 1)^11 * LUT_N^5, o = 1..255
static void gamma_lut(void) {
    for(unsigned o = ONE; o <= R12_OUT_MAX; o++) big_pow(&lut_edge[o], TWO * o - ONE, R12_GAMMA_DEN, LUT_N, R12_GAMMA_NUM);
    unsigned o = Z;
    for(unsigned i = Z; i <= LUT_N; i++) {
        big_t rhs;
        big_pow(&rhs, i, R12_GAMMA_NUM, TWO * R12_OUT_MAX, R12_GAMMA_DEN);
        while(o < R12_OUT_MAX && big_le(&lut_edge[o + ONE], &rhs)) o++;
        lut[i] = (uint8_t)o;
    }
}
static int32_t acc[THREE][PW > CW ? PW : CW];
static uint8_t row_out[THREE * (PW > CW ? PW : CW)];
typedef struct { unsigned clip_px; int64_t mean[THREE], gain[THREE]; } pipe_t;
// image source: one frame (l == 0) or the R12.merge of S (s) and L (l) with ratio r_q (Q12);
// values are held in L units (1/R12_Q code); a single frame has r_q = RQ_ONE
typedef struct { uint32_t s, l; int64_t r_q; } src_t;
static uint16_t rs0[W], rs1[W], rl0[W], rl1[W], rt0[W], rt1[W];
static void site_codes(const uint16_t *r0, const uint16_t *r1, unsigned x, int32_t *c) {
    c[P00] = (int32_t)r0[x] - BLACK;       c[P01] = (int32_t)r0[x + ONE] - BLACK;
    c[P10] = (int32_t)r1[x] - BLACK;       c[P11] = (int32_t)r1[x + ONE] - BLACK;
}
static int long_usable(const int32_t *l) {
    for(unsigned p = Z; p < R12_SITES; p++) if(l[p] > (int32_t)LONG_OK) return Z;
    return ONE;
}
static int32_t qsum(const int32_t *c) { return c[P00] + c[P01] + c[P10] + c[P11]; }
// merged quad x (even) of the quad row in rs0/rs1 (S) and rl0/rl1 (L): L if LONG-usable, else S x r_meas
static void quad_vals(const src_t *src, unsigned x, int32_t *v) {
    int32_t sc[R12_SITES], lc[R12_SITES];
    site_codes(rs0, rs1, x, sc);
    if(src->l) {
        site_codes(rl0, rl1, x, lc);
        if(long_usable(lc)) { for(unsigned p = Z; p < R12_SITES; p++) v[p] = lc[p] * R12_Q; return; }
    }
    for(unsigned p = Z; p < R12_SITES; p++) v[p] = (int32_t)((int64_t)sc[p] * src->r_q * R12_Q / RQ_ONE);
}

// black subtract (+ merge), quad demosaic (site -> channel map), box downscale by ds
// pixels, gray-world white balance, gamma 1/2.2 with input full scale r_q x (1023 - 64)
// (L units); sends the image (RGB8 or gray8) if send, and stores its luma in *y_out (dw x dh)
static void pipeline(const src_t *src, unsigned ds, int rgb, const char *name, volatile uint8_t *y_out, pipe_t *r,
                     int send) {
    unsigned dw = W / ds, dh = H / ds;
    volatile int32_t *lin = (volatile int32_t *)R12_LIN;
    int64_t cnt[THREE] = { Z }, sum[THREE] = { Z };
    for(unsigned p = Z; p < R12_SITES; p++) cnt[bayer_a0[p]] += ds * ds / R12_SITES;
    for(unsigned y = Z; y < H; y += TWO) {
        read_row_to(src->s, y, rs0);
        read_row_to(src->s, y + ONE, rs1);
        if(src->l) { read_row_to(src->l, y, rl0); read_row_to(src->l, y + ONE, rl1); }
        if(y % ds == Z) for(unsigned c = Z; c < THREE; c++) for(unsigned i = Z; i < dw; i++) acc[c][i] = Z;
        for(unsigned x = Z; x < W; x += TWO) {
            int32_t v[R12_SITES];
            quad_vals(src, x, v);
            for(unsigned p = Z; p < R12_SITES; p++) acc[bayer_a0[p]][x / ds] += v[p];
        }
        if((y + TWO) % ds == Z)
            for(unsigned i = Z; i < dw; i++) for(unsigned c = Z; c < THREE; c++) {
                int32_t v = (int32_t)(acc[c][i] / cnt[c]);
                if(v < Z) v = Z;
                lin[((y / ds) * dw + i) * THREE + c] = v;
                sum[c] += v;
            }
    }
    for(unsigned c = Z; c < THREE; c++) {
        r->mean[c] = sum[c] * R12_PERMILLE / R12_Q / (dw * dh);
        r->gain[c] = sum[c] > Z ? (sum[C_G] << R12_GQ) / sum[c] : (int64_t)ONE << R12_GQ;
    }
    int64_t fs = (int64_t)(FULL - BLACK) * R12_Q * src->r_q;    // full scale x RQ_ONE
    r->clip_px = Z;
    if(send) host_img_tx_begin(name, dw, dh, rgb ? HOST_IMG_RGB8 : HOST_IMG_GRAY8);
    for(unsigned by = Z; by < dh; by++) {
        for(unsigned i = Z; i < dw; i++) {
            unsigned o[THREE], clip = Z;
            for(unsigned c = Z; c < THREE; c++) {
                int64_t v = ((int64_t)lin[(by * dw + i) * THREE + c] * r->gain[c]) >> R12_GQ;
                int64_t idx = v * LUT_N * RQ_ONE / fs;
                if(idx > LUT_N) idx = LUT_N;
                o[c] = lut[idx];
                clip |= o[c] == Z || o[c] == R12_OUT_MAX;
            }
            r->clip_px += clip;
            uint8_t Y = (uint8_t)((R12_YR * o[C_R] + R12_YG * o[C_G] + R12_YB * o[C_B]) >> R12_YSH);
            y_out[by * dw + i] = Y;
            if(rgb) for(unsigned c = Z; c < THREE; c++) row_out[i * THREE + c] = (uint8_t)o[c];
            else row_out[i] = Y;
        }
        if(send) host_img_tx_row(by, row_out);
    }
    if(send) host_img_tx_end();
    t_note("%s %dx%d (%s, r_q %d/%d): linear means R %d.%d G %d.%d B %d.%d (L-codes); WB gains R %d B %d (Q16); "
           "clipped px %d%s", name, dw, dh, src->l ? "merged" : "single", (int)src->r_q, RQ_ONE, MC(r->mean[C_R]),
           MC(r->mean[C_G]), MC(r->mean[C_B]), (int)r->gain[C_R], (int)r->gain[C_B], r->clip_px,
           send ? "" : " (not sent)");
}

// ------------------------------------------------------------ image metrics
typedef struct { int64_t mean_m, std_m, corr_pm; } metric_t;
static metric_t metrics(volatile const uint8_t *y, unsigned w, unsigned h) {
    int64_t n = Z, s = Z, ss = Z, cn = Z, sx = Z, sy = Z, sxx = Z, syy = Z, sxy = Z;
    for(unsigned j = Z; j < h; j++) for(unsigned i = Z; i < w; i++) {
        int64_t a = y[j * w + i];
        n++; s += a; ss += a * a;
        if(i + ONE < w) {
            int64_t b = y[j * w + i + ONE];
            cn++; sx += a; sy += b; sxx += a * a; syy += b * b; sxy += a * b;
        }
    }
    metric_t m;
    m.mean_m = s * R12_PERMILLE / n;
    m.std_m = (int64_t)isqrt((uint64_t)(n * ss - s * s)) * R12_PERMILLE / n;
    int64_t vx = cn * sxx - sx * sx, vy = cn * syy - sy * sy, cv = cn * sxy - sx * sy;
    int64_t den = (int64_t)isqrt((uint64_t)vx) * (int64_t)isqrt((uint64_t)vy);
    m.corr_pm = den > Z ? cv * R12_PERMILLE / den : Z;
    return m;
}
static int std_pass(const metric_t *m) { return m->std_m > (int64_t)R12_STD_MIN * R12_PERMILLE; }
static int corr_pass(const metric_t *m) { return m->corr_pm > R12_CORR_MIN; }
static unsigned col_const_pct(volatile const uint8_t *y, unsigned w, unsigned h) {
    uint32_t eq = Z;
    for(unsigned j = ONE; j < h; j++) for(unsigned i = Z; i < w; i++) eq += y[j * w + i] == y[(j - ONE) * w + i];
    return eq * R12_PCT / (w * (h - ONE));
}
static unsigned bands(volatile const uint8_t *y, unsigned w) {
    unsigned b = ONE;
    for(unsigned i = ONE; i < w; i++) b += y[i] != y[i - ONE];
    return b;
}
static int64_t luma_std_m(unsigned f) {
    volatile uint16_t *L = luma(f);
    int64_t n = LW * LH, s = Z, ss = Z;
    for(unsigned i = Z; i < LW * LH; i++) { int64_t a = L[i]; s += a; ss += a * a; }
    return (int64_t)isqrt((uint64_t)(n * ss - s * s)) * R12_PERMILLE / n;
}

// ------------------------------------------------------------ R12.bayer_order (solid part)
static solid_t sol1, sol1x, solf[R12_TRANSFORMS];
static int solid_named_ok, solid_swap_ok;
static void bayer_solid(void) {
    unsigned at[R12_SITES], atx[R12_SITES];
    for(unsigned p = Z; p < R12_SITES; p++) { at[p] = solid_reg_at(&sol1, S1v, p); atx[p] = solid_reg_at(&sol1x, S1x, p); }
    // positive: position p carries the register of index p (R, GR, GB, B at 00, 01, 10, 11)
    solid_named_ok = sol1.ok;
    for(unsigned p = Z; p < R12_SITES; p++) solid_named_ok = solid_named_ok && at[p] == p;
    // negative: S1x exchanges the high bytes at 00 and 11, 01 and 10 unchanged
    solid_swap_ok = sol1.ok && sol1x.ok && sol1x.mode[P00] == sol1.mode[P11] && sol1x.mode[P11] == sol1.mode[P00]
                    && sol1x.mode[P00] != sol1.mode[P00] && sol1x.mode[P01] == sol1.mode[P01]
                    && sol1x.mode[P10] == sol1.mode[P10];
    for(unsigned p = Z; p < R12_SITES; p++) solid_swap_ok = solid_swap_ok && atx[p] == p;   // uniform, S1x's own register
    t_note("R12.bayer_order solid S1 (0x0101=0): 00 %s 01 %s 10 %s 11 %s", at[P00] < R12_SITES ? sol_name[at[P00]] : "?",
           at[P01] < R12_SITES ? sol_name[at[P01]] : "?", at[P10] < R12_SITES ? sol_name[at[P10]] : "?",
           at[P11] < R12_SITES ? sol_name[at[P11]] : "?");
    t_note("R12.bayer_order swap S1x: 00 %x->%x 11 %x->%x 01 %x->%x 10 %x->%x; swap seen %d", sol1.mode[P00], sol1x.mode[P00],
           sol1.mode[P11], sol1x.mode[P11], sol1.mode[P01], sol1x.mode[P01], sol1.mode[P10], sol1x.mode[P10], solid_swap_ok);
    t_fact("imx.bayer.order_noflip", "R12.bayer_order", solid_named_ok, solid_swap_ok, "solid_%s/%s/%s/%s",
           at[P00] < R12_SITES ? sol_name[at[P00]] : "?", at[P01] < R12_SITES ? sol_name[at[P01]] : "?",
           at[P10] < R12_SITES ? sol_name[at[P10]] : "?", at[P11] < R12_SITES ? sol_name[at[P11]] : "?");
    t_fact("imx.test_pattern.solid", "R12.bayer_order", solid_named_ok, solid_swap_ok, "M1");
}

// ------------------------------------------------------------ R12.pipeline_ctrl
static int ctrl_ok, ctrl_grab_ok;
static void pipeline_ctrl(void) {
    set_exposure(EXP_CAP);      // the colour bars' own exposure (any fixed value; light_cb uses it)
    int ok = ws(imx_write_test_pattern(DF_IMX_TEST_PATTERN_COLOR_BARS), "COLOR_BARS");
    ok = rd(DF_IMX_REG_TEST_PATTERN, R12_W16) == DF_IMX_TEST_PATTERN_COLOR_BARS && ok;
    ctrl_grab_ok = grab() && ok;
    S[F_CB].ok = ctrl_grab_ok;
    pipe_t r;
    volatile uint8_t *y = (volatile uint8_t *)R12_PIC2;
    src_t one = { R12_CAP, Z, RQ_ONE };
    pipeline(&one, R12_CTRL_DS, Z, "pipeline_ctrl", y, &r, ONE);
    unsigned cc = col_const_pct(y, CW, CH), nb = bands(y, CW);
    reduce(F_CB);
    ctrl_ok = ctrl_grab_ok && nb >= R12_BANDS_MIN && cc >= R12_COLS_PCT;
    t_result("ctrl_bands", (int32_t)nb);
    t_result("ctrl_col_const_pct", (int32_t)cc);
    t_result("ctrl_exposure", (int32_t)EXP_CAP);
    t_check("R12.pipeline_ctrl", ctrl_ok, "on-target only (the judged pass is host-side, r8_judge.py): bands %d (>= %d), "
            "column-constant %d pct (>= %d), grab %d", nb, R12_BANDS_MIN, cc, R12_COLS_PCT, ctrl_grab_ok);
    // repeat colour-bar frame for scene_verdict (c), then the bars at the minimum exposure (light_cb)
    int g2 = grab();
    pipeline(&one, R12_CTRL_DS, Z, "pipeline_ctrl-repeat", y, &r, ONE);
    set_exposure(EXP_MIN);
    S[F_CB0].ok = grab() && g2;
    reduce(F_CB0);
}

static int ctrl_uniform_fails, ctrl_noise_fails;
static void metric_controls(void) {
    volatile uint8_t *y = (volatile uint8_t *)R12_PIC2;
    for(unsigned i = Z; i < PW * PH; i++) y[i] = R12_HALF;
    metric_t u = metrics(y, PW, PH);
    uint32_t s = R12_LCG_SEED;
    for(unsigned i = Z; i < PW * PH; i++) { s = s * R12_LCG_A + R12_LCG_C; y[i] = (uint8_t)(s >> R12_LCG_SH); }
    metric_t n = metrics(y, PW, PH);
    ctrl_uniform_fails = !std_pass(&u);
    ctrl_noise_fails = !corr_pass(&n);
    t_note("metric controls: uniform std %d.%d corr %d pm (std fails %d); LCG std %d.%d corr %d pm (corr fails %d)",
           MC(u.std_m), (int)u.corr_pm, ctrl_uniform_fails, MC(n.std_m), (int)n.corr_pm, ctrl_noise_fails);
}

// ------------------------------------------------------------ R12.metering
static uint32_t me[R12_MAX_K];
static int32_t mp[R12_MAX_K], mlo[R12_MAX_K];
static uint32_t e_long;
static int long_ok;
static unsigned mn, msel;
static int meter_ok;
static uint32_t exp_k(unsigned k) {      // MIN x sqrt(2)^k rounded to a multiple of STEP
    uint64_t base = (uint64_t)EXP_MIN << (k / TWO);
    uint64_t vq = (k % TWO) ? isqrt((base * base * TWO) << (R12_MQ * TWO)) : base << R12_MQ;
    uint64_t half = ((uint64_t)DF_IMX_BINNED_EXPOSURE_STEP << R12_MQ) / TWO;
    return (uint32_t)((vq + half) / ((uint64_t)DF_IMX_BINNED_EXPOSURE_STEP << R12_MQ) * DF_IMX_BINNED_EXPOSURE_STEP);
}
static void metering(void) {
    int ok = scene_settings(EXP_MIN);
    mn = Z;
    for(unsigned k = Z; mn < R12_MAX_K - ONE; k++) {
        uint32_t e = exp_k(k);
        if(e >= EXP_CAP) break;
        me[mn++] = e;
    }
    me[mn++] = EXP_CAP;
    int threshold = FULL - BLACK;    // P <= 0.5 x threshold  <=>  2P <= threshold
    int rejects = Z, found = Z;
    msel = Z;
    for(unsigned k = Z; k < mn; k++) {
        set_exposure(me[k]);
        int g = grab();
        ok = g && ok;
        mp[k] = meter_frame();
        mlo[k] = hist_lo();             // INFO only, never used to choose anything
        int under = TWO * mp[k] <= threshold;
        // rule: the LARGEST E_k with P <= threshold (series ascending); none -> E_0
        if(under) { msel = k; found = ONE; } else rejects = ONE;
        t_note("metering k=%d E=%d P=%d (<= %d.5: %d) grab %d; INFO S=%d", k, me[k], (int)mp[k], threshold / TWO, under, g,
               (int)mlo[k]);
    }
    if(!found) msel = Z;
    e_sel = me[msel];
    // E_long: the largest E_k <= 8 x E_sel (fixed by rule before any picture frame; the cap applies)
    unsigned kl = msel;
    for(unsigned k = Z; k < mn; k++) if(me[k] <= R12_LONG_X * e_sel && me[k] > me[kl]) kl = k;
    e_long = me[kl];
    long_ok = e_long > e_sel;
    t_note("metering: E_long %d (k=%d, P %d, INFO S %d) <= %d x E_sel %d; E_long > E_sel: %d", e_long, kl, (int)mp[kl],
           (int)mlo[kl], R12_LONG_X, e_sel, long_ok);
    if(!long_ok) t_note("R12.metering INCONCLUSIVE: E_long = E_sel, the merge degenerates");
    t_result("e_long", (int32_t)e_long);
    // method control: consecutive pairs with both P in 20..900
    unsigned pairs = Z, lin_bad = Z;
    for(unsigned k = Z; k + ONE < mn; k++) {
        if(mp[k] < R12_LIN_LO || mp[k] > R12_LIN_HI || mp[k + ONE] < R12_LIN_LO || mp[k + ONE] > R12_LIN_HI) continue;
        pairs++;
        // |P1/P0 - E1/E0| <= 15 percent of E1/E0   <=>   |P1 E0 - E1 P0| x 100 <= 15 x E1 P0
        int64_t lhs = absd((int64_t)mp[k + ONE] * me[k] - (int64_t)me[k + ONE] * mp[k]) * R12_PCT;
        int64_t rhs = (int64_t)R12_LIN_TOL * me[k + ONE] * mp[k];
        int good = lhs <= rhs;
        lin_bad += !good;
        t_note("metering pair k=%d,%d: P ratio %d pm, E ratio %d pm, within %d pct: %d", k, k + ONE,
               (int)((int64_t)mp[k + ONE] * R12_PERMILLE / mp[k]), (int)((int64_t)me[k + ONE] * R12_PERMILLE / me[k]),
               R12_LIN_TOL, good);
    }
    // repeat at E_sel, immediately after the series
    set_exposure(e_sel);
    int g = grab();
    int32_t prep = meter_frame();
    int rep_ok = g && absd(prep - mp[msel]) * R12_PCT <= (int64_t)R12_REP_TOL * absd(mp[msel]);
    t_note("metering: E_sel %d (k=%d, P %d); repeat P %d (within %d pct: %d); threshold rejects some E_k: %d; "
           "linearity pairs %d bad %d; grabs %d", e_sel, msel, (int)mp[msel], (int)prep, R12_REP_TOL, rep_ok, rejects,
           pairs, lin_bad, ok);
    t_result("e_sel", (int32_t)e_sel);
    t_result("p_sel", mp[msel]);
    t_result("p_repeat", prep);
    t_result("meter_pairs", (int32_t)pairs);
    if(!rejects) t_note("R12.metering INCONCLUSIVE: no E_k above the threshold, the cap was selected without discriminating");
    if(pairs < R12_MIN_PAIRS) t_note("R12.metering method control INCONCLUSIVE: fewer than %d pairs in %d..%d", R12_MIN_PAIRS,
                                    R12_LIN_LO, R12_LIN_HI);
    meter_ok = ok && rep_ok && rejects && pairs >= R12_MIN_PAIRS && !lin_bad && long_ok;
    t_fact("imx.exposure.addr", "R12.metering", pairs >= R12_MIN_PAIRS && !lin_bad,
           ok && rep_ok && rejects && pairs >= R12_MIN_PAIRS && long_ok, "E_sel=%d_E_long=%d", e_sel, e_long);
    t_check("R12.metering", meter_ok, "E_sel %d E_long %d; repeat %d, rejects %d, pairs %d (bad %d), grabs %d", e_sel, e_long,
            rep_ok, rejects, pairs, lin_bad, ok);
}

// ------------------------------------------------------------ R12.merge
// one triple S (E_sel), L (E_long), S2 (E_sel), each the first full frame after settle
static int triple(void) {
    int ok = scene_settings(e_sel);
    ok = grab_to(R12_BUF_S) && ok;
    set_exposure(e_long);
    ok = grab_to(R12_BUF_L) && ok;
    set_exposure(e_sel);
    ok = grab_to(R12_BUF_S2) && ok;
    return ok;
}
static int32_t frame_p(uint32_t buf) { cur = buf; return meter_frame(); }
static uint32_t hist_median(volatile uint32_t *h, unsigned nb, uint64_t n) {
    uint64_t need = (n + ONE) / TWO, cum = Z;
    unsigned b = Z;
    for(; b < nb; b++) { cum += h[b]; if(cum >= need) break; }
    return b;
}
typedef struct {
    int ok, r_ok, still, seam_ok;
    int64_t r_q;                    // r_meas, Q12
    uint64_t refs, usable;
    int32_t ps, ps2;
    uint32_t seam_m, rep_m;         // medians, Q12 relative
    int64_t mad_m;                  // mean |S - S2| quad sum, milli-codes
} merge_t;
static void merge_rows(unsigned y) {
    read_row_to(R12_BUF_S, y, rs0); read_row_to(R12_BUF_S, y + ONE, rs1);
    read_row_to(R12_BUF_L, y, rl0); read_row_to(R12_BUF_L, y + ONE, rl1);
    read_row_to(R12_BUF_S2, y, rt0); read_row_to(R12_BUF_S2, y + ONE, rt1);
}
static void merge_stats(const char *tag, merge_t *m) {
    volatile uint32_t *rh = (volatile uint32_t *)R12_RHIST, *h1 = (volatile uint32_t *)R12_SHIST1,
                      *h2 = (volatile uint32_t *)R12_SHIST2;
    for(unsigned b = Z; b < RBINS; b++) rh[b] = Z;
    for(unsigned b = Z; b < SBINS; b++) { h1[b] = Z; h2[b] = Z; }
    m->refs = Z; m->usable = Z;
    uint64_t sad = Z;
    // pass 1: LONG-usable fraction, reference quads, ratio histogram, |S - S2|
    for(unsigned y = Z; y < H; y += TWO) {
        merge_rows(y);
        for(unsigned x = Z; x < W; x += TWO) {
            int32_t sc[R12_SITES], lc[R12_SITES], tc[R12_SITES];
            site_codes(rs0, rs1, x, sc); site_codes(rl0, rl1, x, lc); site_codes(rt0, rt1, x, tc);
            int32_t ss = qsum(sc), ls = qsum(lc), ts = qsum(tc);
            sad += (uint64_t)absd((int64_t)ss - ts);
            if(!long_usable(lc)) continue;
            m->usable++;
            if(ss < R12_REF_SUM) continue;
            m->refs++;
            int64_t q = ls > Z ? (int64_t)ls * RQ_ONE / ss : Z;
            if(q >= RBINS) q = RBINS - ONE;
            rh[q]++;
        }
    }
    m->r_q = m->refs ? hist_median(rh, RBINS, m->refs) : RQ_ONE;
    if(m->r_q <= Z) m->r_q = ONE;
    // pass 2: seam control over the same reference quads
    for(unsigned y = Z; y < H; y += TWO) {
        merge_rows(y);
        for(unsigned x = Z; x < W; x += TWO) {
            int32_t sc[R12_SITES], lc[R12_SITES], tc[R12_SITES];
            site_codes(rs0, rs1, x, sc); site_codes(rl0, rl1, x, lc); site_codes(rt0, rt1, x, tc);
            int32_t ss = qsum(sc), ls = qsum(lc), ts = qsum(tc);
            if(!long_usable(lc) || ss < R12_REF_SUM) continue;
            // |L / r - S| / S = |L x RQ - S x r_q| / (S x r_q), Q12
            int64_t d1 = absd((int64_t)ls * RQ_ONE - (int64_t)ss * m->r_q) * RQ_ONE / ((int64_t)ss * m->r_q);
            int64_t d2 = absd((int64_t)ts - ss) * RQ_ONE / ss;
            h1[d1 < SBINS ? d1 : SBINS - ONE]++;
            h2[d2 < SBINS ? d2 : SBINS - ONE]++;
        }
    }
    m->seam_m = m->refs ? hist_median(h1, SBINS, m->refs) : Z;
    m->rep_m = m->refs ? hist_median(h2, SBINS, m->refs) : Z;
    m->mad_m = (int64_t)(sad * R12_PERMILLE / ((W / TWO) * (H / TWO)));
    m->ps = frame_p(R12_BUF_S);
    m->ps2 = frame_p(R12_BUF_S2);
    // positive: r_meas within 5 percent of E_long / E_sel:  |r_q E_sel - RQ E_long| x 100 <= 5 x RQ E_long
    m->r_ok = m->refs >= R12_REFS_MIN &&
              absd(m->r_q * e_sel - (int64_t)RQ_ONE * e_long) * R12_PCT <= (int64_t)R12_R_TOL * RQ_ONE * e_long;
    m->still = absd((int64_t)m->ps2 - m->ps) * R12_PCT <= (int64_t)R12_STILL_TOL * absd(m->ps);
    m->seam_ok = m->refs && m->seam_m <= R12_SEAM_X * m->rep_m;
    uint64_t nq = (W / TWO) * (H / TWO);
    t_note("%s merge: r_meas %d/%d (E_long/E_sel %d/%d = %d pm; r_meas %d pm), reference quads %d, LONG-usable %d of %d "
           "(%d pm); r within %d pct and refs >= %d: %d", tag, (int)m->r_q, RQ_ONE, e_long, e_sel,
           (int)((int64_t)e_long * R12_PERMILLE / e_sel), (int)(m->r_q * R12_PERMILLE / RQ_ONE), (int)m->refs,
           (int)m->usable, (int)nq, (int)(m->usable * R12_PERMILLE / nq), R12_R_TOL, R12_REFS_MIN, m->r_ok);
    t_note("%s merge controls: P S %d S2 %d (within %d pct: %d); mean |S - S2| quad sum %d.%d codes; seam median "
           "|L/r - S|/S %d/%d vs |S2 - S|/S %d/%d (<= %d x: %d)", tag, (int)m->ps, (int)m->ps2, R12_STILL_TOL, m->still,
           MC(m->mad_m), (int)m->seam_m, RQ_ONE, (int)m->rep_m, RQ_ONE, R12_SEAM_X, m->seam_ok);
}

// ------------------------------------------------------------ picture
static metric_t pic1_m;
static unsigned pic1_clip, pic1_cc;
static int pic1_grab_ok, merge_ok;
static merge_t M1;
static void picture(void) {
    pipe_t r;
    volatile uint8_t *y = (volatile uint8_t *)R12_PIC1;
    pic1_grab_ok = triple();            // exactly one pre-registered triple, never re-grabbed
    cur = R12_BUF_S;                    // frame S is frame A0
    S[F_A0].ok = pic1_grab_ok;
    reduce(F_A0);
    cur = R12_BUF_S2;
    S[F_PIC].ok = pic1_grab_ok;
    reduce(F_PIC);                      // S2 (logged)
    merge_stats("picture", &M1);
    M1.ok = pic1_grab_ok;
    merge_ok = M1.ok && M1.r_ok && M1.still && M1.seam_ok;
    t_result("r_meas_q12", (int32_t)M1.r_q);
    t_result("merge_refs", (int32_t)M1.refs);
    t_result("merge_long_usable_pm", (int32_t)(M1.usable * R12_PERMILLE / ((W / TWO) * (H / TWO))));
    t_result("merge_seam_q12", (int32_t)M1.seam_m);
    t_result("merge_rep_q12", (int32_t)M1.rep_m);
    t_result("merge_ps", M1.ps);
    t_result("merge_ps2", M1.ps2);
    if(!M1.still) t_note("R12.merge INCONCLUSIVE: S2's P differs from S's by more than %d pct (scene changed)", R12_STILL_TOL);
    t_check("R12.merge", merge_ok, "r_meas %d/%d vs E ratio %d/%d: %d; refs %d; stillness %d; seam %d; grabs %d",
            (int)M1.r_q, RQ_ONE, e_long, e_sel, M1.r_ok, (int)M1.refs, M1.still, M1.seam_ok, M1.ok);
    t_fact("imx.exposure.addr", "R12.merge", M1.r_ok, M1.ok && M1.still && M1.seam_ok, "r_meas_q12=%d", (int)M1.r_q);
    t_fact("imx.black_level.16bit", "R12.merge", M1.r_ok, M1.ok && M1.still && M1.seam_ok, "r_meas_q12=%d", (int)M1.r_q);
    src_t mg = { R12_BUF_S, R12_BUF_L, M1.r_q };
    pipeline(&mg, R12_PIC_DS, ONE, "picture", y, &r, ONE);
    pic1_m = metrics(y, PW, PH);
    pic1_clip = r.clip_px;
    pic1_cc = col_const_pct(y, PW, PH);
    t_result("pic_exposure", (int32_t)e_sel);
    t_result("pic_exposure_long", (int32_t)e_long);
    t_result("pic_p", S[F_A0].p);
    t_result("pic_std_milli", (int32_t)pic1_m.std_m);
    t_result("pic_corr_pm", (int32_t)pic1_m.corr_pm);
    t_result("pic_clip_px", (int32_t)pic1_clip);
    t_result("pic_col_const_pct", (int32_t)pic1_cc);
    t_note("picture (merged): E_sel %d E_long %d, luma mean %d.%d std %d.%d corr %d pm clipped %d of %d px, "
           "column-constant %d pct, S's P %d", e_sel, e_long, MC(pic1_m.mean_m), MC(pic1_m.std_m), (int)pic1_m.corr_pm,
           pic1_clip, PW * PH, pic1_cc, (int)S[F_A0].p);
    // INFO counterfactual (never judged or used): S alone through the single-frame pipeline
    src_t one = { R12_BUF_S, Z, RQ_ONE };
    pipeline(&one, R12_PIC_DS, ONE, "picture-single", (volatile uint8_t *)R12_PIC2, &r, Z);
    t_note("INFO counterfactual: S alone (single-frame pipeline) clipped %d of %d px; merged %d", r.clip_px, PW * PH,
           pic1_clip);
    t_result("info_single_clip_px", (int32_t)r.clip_px);
}
static void picture_dark(void) {       // frame at IMX_BINNED_EXPOSURE_MIN for light_scene_ratio_pm (not sent)
    scene_settings(EXP_MIN);
    S[F_DARK].ok = grab();
    reduce(F_DARK);
    t_result("dark_exposure", (int32_t)EXP_MIN);
}

// ------------------------------------------------------------ R12.orientation
static int64_t mse(unsigned fa, unsigned fb, unsigned t, int dx, int dy) {
    volatile uint16_t *A = luma(fa), *B = luma(fb);
    int64_t s = Z, n = Z;
    for(int y = R12_SHIFT; y < LH - R12_SHIFT; y++) {
        int sy = y + dy;
        unsigned ay = (t & R12_ORI_V) ? (unsigned)(LH - ONE - sy) : (unsigned)sy;
        for(int x = R12_SHIFT; x < LW - R12_SHIFT; x++) {
            int sx = x + dx;
            unsigned ax = (t & R12_ORI_H) ? (unsigned)(LW - ONE - sx) : (unsigned)sx;
            int64_t d = (int64_t)B[y * LW + x] - A[ay * LW + ax];
            s += d * d; n++;
        }
    }
    return s / n;
}
static void transform_errors(unsigned fb, int64_t *err) {
    for(unsigned t = Z; t < R12_TRANSFORMS; t++) {
        err[t] = R12_BIG;
        for(int dy = -R12_SHIFT; dy <= R12_SHIFT; dy++) for(int dx = -R12_SHIFT; dx <= R12_SHIFT; dx++) {
            int64_t e = mse(F_A0, fb, t, dx, dy);
            if(e < err[t]) err[t] = e;
        }
    }
    t_note("orient %s vs A0: MSE identity %d h-mirror %d v-flip %d rot180 %d", fname[fb],
           (int)err[Z], (int)err[ONE], (int)err[TWO], (int)err[THREE]);
}
static unsigned argmin(const int64_t *v, unsigned n, int64_t *second) {
    unsigned b = Z;
    for(unsigned i = Z; i < n; i++) if(v[i] < v[b]) b = i;
    *second = R12_BIG;
    for(unsigned i = Z; i < n; i++) if(i != b && v[i] < *second) *second = v[i];
    return b;
}
static void orientation(void) {
    int64_t er[R12_TRANSFORMS], sec;
    transform_errors(F_A0P, er);
    unsigned rb = argmin(er, R12_TRANSFORMS, &sec);
    int64_t rep = er[Z];
    int rep_ok = rb == Z && S[F_A0].ok && S[F_A0P].ok;
    t_note("orient control A0' vs A0: best %s, repeat error %d", tr_name[rb], (int)rep);
    t_result("orient_repeat_mse", (int32_t)rep);
    for(unsigned f = F_H; f <= F_R; f++) {
        int64_t e[R12_TRANSFORMS];
        transform_errors(f, e);
        unsigned b = argmin(e, R12_TRANSFORMS, &sec);
        int margin = sec - e[b] > R12_MARGIN * rep;
        t_note("orient %s: best %s (predicted %s) err %d, second %d, margin %d > %d x %d: %d", fname[f], tr_name[b],
               tr_name[f], (int)e[b], (int)sec, (int)(sec - e[b]), R12_MARGIN, (int)rep, margin);
        t_fact("imx.orientation.addr", "R12.orientation", b == f, rep_ok && margin && S[f].ok, "%s:%s", fname[f], tr_name[b]);
    }
}

// ------------------------------------------------------------ R12.bayer_order (scene part)
static void bayer_scene(void) {
    const int64_t *a = S[F_A0].site, *ap = S[F_A0P].site;
    static const unsigned pr[][TWO] = { { P00, P01 }, { P00, P10 }, { P00, P11 }, { P01, P10 }, { P01, P11 }, { P10, P11 } };
    unsigned npr = sizeof pr / sizeof pr[Z], bp = Z;
    for(unsigned i = Z; i < npr; i++) if(absd(a[pr[i][Z]] - a[pr[i][ONE]]) < absd(a[pr[bp][Z]] - a[pr[bp][ONE]])) bp = i;
    int diag_ok = pr[bp][Z] == P01 && pr[bp][ONE] == P10;
    t_note("bayer A0: closest pair %d/%d (diff %d.%d codes); want 01/10", pr[bp][Z], pr[bp][ONE],
           MC(absd(a[pr[bp][Z]] - a[pr[bp][ONE]])));
    int perm_ok = ONE;
    unsigned best_rep = Z;
    for(unsigned f = F_H; f <= F_A0P; f++) {
        unsigned fi = f == F_A0P ? Z : f;
        int64_t e[R12_TRANSFORMS], sec;
        for(unsigned k = Z; k < R12_TRANSFORMS; k++) {
            e[k] = Z;
            for(unsigned p = Z; p < R12_SITES; p++) {
                int64_t d = S[f].site[p] - a[perm[k][p]];   // milli-codes
                e[k] += d * d / R12_PERMILLE;
            }
        }
        unsigned b = argmin(e, R12_TRANSFORMS, &sec);
        t_note("bayer %s: best %s (predicted %s) err %d second %d (milli-codes^2 / 1000)", fname[f], perm_name[b],
               perm_name[fi], (int)e[b], (int)sec);
        if(f == F_A0P) best_rep = b; else perm_ok = perm_ok && b == f;
    }
    int64_t spread = Z;
    for(unsigned p = Z; p < R12_SITES; p++) if(absd(a[p] - ap[p]) > spread) spread = absd(a[p] - ap[p]);
    int64_t rb = absd(a[P00] - a[P11]), rg = absd(a[P00] - (a[P01] + a[P10]) / TWO), gb = absd((a[P01] + a[P10]) / TWO - a[P11]);
    int sep_ok = rb > R12_SEP * spread && rg > R12_SEP * spread && gb > R12_SEP * spread;
    t_note("bayer separations (milli-codes): R-B %d R-G %d G-B %d; repeat spread %d; > %dx: %d; A0' best %s",
           (int)rb, (int)rg, (int)gb, (int)spread, R12_SEP, sep_ok, perm_name[best_rep]);
    t_note("INFO A0 red-site / blue-site mean ratio %d pm", a[P11] > Z ? (int)(a[P00] * R12_PERMILLE / a[P11]) : Z);
    for(unsigned t = ONE; t < R12_TRANSFORMS; t++)
        t_note("INFO solid S1 under 0x0101=%d: high-byte modes 00 %x 01 %x 10 %x 11 %x", t, solf[t].mode[P00],
               solf[t].mode[P01], solf[t].mode[P10], solf[t].mode[P11]);
    int scene_trust = best_rep == Z && sep_ok && S[F_A0].ok && S[F_A0P].ok;
    t_fact("imx.bayer.order_noflip", "R12.bayer_order_scene", diag_ok && perm_ok, scene_trust, "diag%d%d_perm%d",
           pr[bp][Z], pr[bp][ONE], perm_ok);
    if(!scene_trust) t_note("R12.bayer_order scene part INCONCLUSIVE (corroborating only, does not block): separations > %dx %d, "
                            "A0' identity %d", R12_SEP, sep_ok, best_rep == Z);
    int contradiction = scene_trust && !(diag_ok && perm_ok);
    t_check("R12.bayer_order", solid_named_ok && solid_swap_ok && !contradiction,
            "deciding: solid map %d, R/B swap %d; scene part %s (diag %d perm %d)", solid_named_ok, solid_swap_ok,
            scene_trust ? (contradiction ? "CONTRADICTS" : "agrees") : "INCONCLUSIVE (not blocking)", diag_ok, perm_ok);
}

// ------------------------------------------------------------ light, picture_content, picture_png
static void light_check(void) {
    int64_t sp = luma_std_m(F_A0), sd = luma_std_m(F_DARK), sc = luma_std_m(F_CB), sc0 = luma_std_m(F_CB0);
    int64_t rs = sp > Z ? sd * R12_PERMILLE / sp : R12_PERMILLE, rc = sc > Z ? sc0 * R12_PERMILLE / sc : Z;
    t_note("light: quad-luma std picture %d.%d at %d, %d.%d at %d (ratio %d pm, < %d: %d); colour bars %d.%d at %d -> "
           "%d.%d (ratio %d pm, > %d: %d)", MC(sp), e_sel, MC(sd), EXP_MIN, (int)rs, R12_LIGHT_SCENE_PM,
           rs < R12_LIGHT_SCENE_PM, MC(sc), EXP_CAP, MC(sc0), (int)rc, R12_LIGHT_CB_PM, rc > R12_LIGHT_CB_PM);
    t_result("light_scene_ratio_pm", (int32_t)rs);
    t_result("light_cb_ratio_pm", (int32_t)rc);
}

static void picture_end_and_content(void) {
    // picture-end: a second full triple with the same E_sel, E_long and merge rule, r_meas recomputed
    merge_t m2;
    int g2 = triple();
    merge_stats("picture-end", &m2);
    t_result("end_r_meas_q12", (int32_t)m2.r_q);
    pipe_t r;
    volatile uint8_t *y2 = (volatile uint8_t *)R12_PIC2, *y1 = (volatile uint8_t *)R12_PIC1;
    src_t mg = { R12_BUF_S, R12_BUF_L, m2.r_q };
    pipeline(&mg, R12_PIC_DS, ONE, "picture-end", y2, &r, ONE);
    int64_t sad = Z;
    for(unsigned i = Z; i < PW * PH; i++) sad += absd((int64_t)y1[i] - y2[i]);
    int64_t mad_m = sad * R12_PERMILLE / (PW * PH);
    int still = g2 && mad_m * R12_STILL_DIV < pic1_m.std_m;
    int clip_ok = pic1_clip * R12_PCT < R12_CLIP_PCT * PW * PH;
    int pos = std_pass(&pic1_m) && corr_pass(&pic1_m) && clip_ok;
    int32_t ps = mp[msel], pp = S[F_A0].p;
    int p_same = absd(pp - ps) * R12_PCT <= (int64_t)R12_PIC_TOL * absd(ps);
    int neg = ctrl_uniform_fails && ctrl_noise_fails && still && pic1_grab_ok && p_same;
    t_note("picture_content: std %d.%d (> %d) corr %d pm (> %d) clip %d px (< %d pct); uniform fails %d, noise fails %d; "
           "end mean abs diff %d.%d < std/4: %d; S's P %d vs P(E_sel) %d within %d pct: %d", MC(pic1_m.std_m), R12_STD_MIN,
           (int)pic1_m.corr_pm, R12_CORR_MIN, pic1_clip, R12_CLIP_PCT, ctrl_uniform_fails, ctrl_noise_fails, MC(mad_m), still,
           (int)pp, (int)ps, R12_PIC_TOL, p_same);
    t_result("pic_end_mad_milli", (int32_t)mad_m);
    if(!neg) t_note("R12.picture_content INCONCLUSIVE: a control failed (see above)");
    t_check("R12.picture_content", pos && neg, "positive %d, controls %d (on target; host recomputation in r12_judge.py)",
            pos, neg);
    int nonconst = pic1_cc < R12_COLS_PCT;
    t_note("picture_png: triple complete %d, merge %d, pipeline_ctrl on-target ok %d, picture column-constant %d pct (< %d: %d)",
           pic1_grab_ok, merge_ok, ctrl_ok, pic1_cc, R12_COLS_PCT, nonconst);
    t_fact("imx.mode.binned.width", "R12.picture_png", pic1_grab_ok, ctrl_ok && nonconst && merge_ok, "%dx%d", W, H);
    t_fact("imx.mode.binned.height", "R12.picture_png", pic1_grab_ok, ctrl_ok && nonconst && merge_ok, "%dx%d", W, H);
}

// ------------------------------------------------------------ main
void notmain(void) {
    t_begin("R12");
    t_note("build stamp: hash %s tree_files %d files %d werror_ok=%d werror_in_cflags=%d canary_warn_failed=%d",
           BUILD_AUDIT_TREE_HASH, BUILD_AUDIT_TREE_FILES, BUILD_AUDIT_FILES, BUILD_AUDIT_WERROR_OK,
           BUILD_AUDIT_WERROR_IN_CFLAGS, BUILD_AUDIT_CANARY_WARN_FAILED);
    t_note("build stamp: untraced=%d unknown_macro=%d canary_findings=%d", BUILD_AUDIT_UNTRACED,
           BUILD_AUDIT_UNKNOWN_MACRO, BUILD_AUDIT_CANARY_FINDINGS);
    t_result("werror_ok", BUILD_AUDIT_WERROR_OK);
    t_result("untraced", BUILD_AUDIT_UNTRACED);
    t_result("unknown_macro", BUILD_AUDIT_UNKNOWN_MACRO);
    t_result("canary_warn_failed", BUILD_AUDIT_CANARY_WARN_FAILED);
    t_result("canary_findings", BUILD_AUDIT_CANARY_FINDINGS);
    t_check("R12.build_trace", BUILD_AUDIT_WERROR_OK == ONE && !BUILD_AUDIT_UNTRACED && !BUILD_AUDIT_UNKNOWN_MACRO
            && BUILD_AUDIT_CANARY_WARN_FAILED == ONE && BUILD_AUDIT_CANARY_FINDINGS == TWO,
            "stamp %s (reviewer re-runs make + audit for the hash)", BUILD_AUDIT_TREE_HASH);

    int was_on = host_cam_connector_powered();
    host_cam_connector_init();
    uint32_t t_off = timer_get_usec();
    t_check("R12.entry", !host_cam_connector_powered() && host_gpio_read(HW_CAM_POWER_PIN) == R12_LO,
            "ENABLE (gpio%d) low (was %s at entry)", HW_CAM_POWER_PIN, was_on ? "ON: turned off" : "off");
    t_check("R12.entry", host_i2c_init(IMX_CCI_BUS, HW_CAM_I2C_HZ) == Z, "BSC0 init at %d Hz", HW_CAM_I2C_HZ);
    uint32_t mb, ms;
    int mem = host_mem_check(R12_CAP, R12_MEM_END, &mb, &ms);
    t_check("R12.entry", mem, "buffers fit the ARM RAM (%x + %x)", mb, ms);
    unsigned prot0 = host_protect_count();
    gamma_lut();
    t_note("gamma LUT (exact): lut[0] %d lut[1] %d lut[%d] %d lut[%d] %d lut[%d] %d lut[%d] %d lut[%d] %d lut[%d] %d lut[%d] %d",
           lut[Z], lut[ONE], R12_LUT_P1, lut[R12_LUT_P1], R12_LUT_P2, lut[R12_LUT_P2], R12_LUT_P3, lut[R12_LUT_P3],
           LUT_N / TWO, lut[LUT_N / TWO], R12_LUT_P4, lut[R12_LUT_P4], R12_LUT_P5, lut[R12_LUT_P5], LUT_N, lut[LUT_N]);

    wait_since(t_off, DF_BRD_ENABLE_OFF_ON_DELAY_US);
    uint32_t t = timer_get_usec();
    host_cam_connector_power(R12_ON);
    wait_since(t, DF_BRD_ENABLE_STARTUP_DELAY_US);
    uint32_t chip = rd(DF_IMX_REG_CHIP_ID, R12_W16), mod = rd(DF_IMX_REG_MODULE_ID, R12_W16);
    int up = t_check("R12.entry", chip == DF_IMX_CHIP_ID && mod == DF_IMX_MODULE_ID_STANDARD,
                     "precondition: chip ID %x module ID %x", chip, mod);
    int pw = Z;
    if(up && mem) {
        pw = host_unicam_power_on() == Z;
        t_check("R12.entry", pw, "Unicam power on");
    }
    if(up && mem && pw) {
        G.park_bus = HW_RAM_BUS(R12_PARK);
        G.buf_size = IMG_BYTES + R12_SLACK;
        G.img_bytes = IMG_BYTES;
        G.base_bus = HW_RAM_BUS(R12_CAP);
        cfg.buf_bus = G.park_bus;
        cfg.buf_size = G.buf_size;
        cfg.stride = STRIDE;
        cfg.height = H;
        cfg.data_type = HF_UNICAM_DT_RAW10;
        cfg.ipipe = HF_UNICAM_IPIPE_RAW10_PACKED;
        cfg.meta_bus = HW_RAM_BUS(R12_META);
        cfg.meta_size = R12_META_BYTES;
        cfg.clk_continuous = Z;     // board DT: clock-noncontinuous (as R5-R7)
        int ok = stream_start(Z, ONE);
        if(ok) {
            solid_capture(S1v, &sol1, "S1 0x0101=0");
            solid_capture(S1x, &sol1x, "S1x 0x0101=0");
            bayer_solid();
            pipeline_ctrl();            // the first image sent
            metric_controls();
            metering();
            picture();                  // the triple; frame S is A0
            picture_dark();
        }
        stream_stop();
        for(unsigned f = F_H; f <= F_R && ok; f++) {
            ok = stream_start(f, Z);
            if(ok) {
                solid_capture(S1v, &solf[f], fname[f]);
                ok = scene_settings(e_sel);
                S[f].ok = grab() && ok;
                reduce(f);
            }
            stream_stop();
        }
        if(ok && stream_start(Z, Z)) {
            ok = scene_settings(e_sel);
            S[F_A0P].ok = grab() && ok;
            reduce(F_A0P);
            picture_end_and_content();
            stream_stop();
            orientation();
            bayer_scene();
            light_check();
        } else {
            stream_stop();
            t_check("R12.setup", Z, "a stream did not start: no analyses");
        }
    }

    // leave as found
    stream_stop();
    if(pw) host_unicam_power_off();
    host_cam_connector_power(R12_OFF);
    unsigned prot = host_protect_count() - prot0;
    t_check("R12.exit", prot == Z, "no PROTECT refusals (%d)", prot);
    t_note("transfer failures: writes %d, reads %d; readback mismatches %d", n_wfail, n_rfail, n_rbbad);
    t_check("R12.exit", !host_cam_connector_powered(), "camera-connector supply off at exit");
    t_end();
}
