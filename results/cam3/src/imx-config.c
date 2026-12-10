// IMX708 standby mode configuration.  See include/imx-config.h.
#include "imx-config.h"
#include "imx-cci.h"
#include "imx-tables.h"
#include "device-facts.h"

#define CFG_ZERO 0              // our choice: loop start / "not written"
#define CFG_ONE 1               // our choice: "written" flag
#define CFG_W8 1                // our choice: 1-byte register access
#define CFG_W16 2               // our choice: 2-byte register access
#define CFG_BANK_L 0            // our choice: index of the L bank (pdaf_gains row 0)
#define CFG_BANK_R 1            // our choice: index of the R bank (pdaf_gains row 1)

const imx_reg8_t *imx_table(imx_table_id_t id, unsigned *n) {
    switch(id) {
    case IMX_TABLE_COMMON:      *n = IMX_TABLE_COMMON_N; return imx_table_common;
    case IMX_TABLE_MODE_BINNED: *n = IMX_TABLE_MODE_BINNED_N; return imx_table_mode_binned;
    case IMX_TABLE_LINK_450:    *n = IMX_TABLE_LINK_450MHZ_N; return imx_table_link_450mhz;
    default:                    *n = CFG_ZERO; return NULL;
    }
}

int imx_write_table(imx_table_id_t id) {
    unsigned n;
    const imx_reg8_t *t = imx_table(id, &n);
    if(!t)
        return HOST_I2C_BADARG;
    for(unsigned i = CFG_ZERO; i < n; i++) {
        int s = imx_cci_write(t[i].reg, CFG_W8, t[i].val);
        if(s != HOST_I2C_OK)
            return s;
    }
    return HOST_I2C_OK;
}

int imx_write_clklane(uint8_t v) {
    return imx_cci_write(DF_IMX_REG_CLKLANE_BLANK, CFG_W8, v);
}

uint8_t imx_pdaf_gain(unsigned bank, unsigned i) {
    // gain for register i is row[i % period] (imx.pdaf_gains.period, L1524/L1530)
    return imx_table_pdaf_gains[bank][i % DF_IMX_PDAF_GAINS_PERIOD];
}

uint16_t imx_pdaf_reg(unsigned bank, unsigned i) {
    return (bank == CFG_BANK_L ? DF_IMX_REG_PDAF_GAINS_L : DF_IMX_REG_PDAF_GAINS_R) + i;
}

int imx_write_pdaf_gains(uint32_t *marker, int *wrote) {
    *wrote = CFG_ZERO;
    int s = imx_cci_read(DF_IMX_REG_PDAF_GAINS_L, CFG_W8, marker);
    if(s != HOST_I2C_OK || *marker != DF_IMX_PDAF_GAINS_MARKER)
        return s;               // driver: no writes unless the read worked and matched
    for(unsigned b = CFG_BANK_L; b <= CFG_BANK_R; b++)
        for(unsigned i = CFG_ZERO; i < DF_IMX_PDAF_GAINS_COUNT; i++) {
            s = imx_cci_write(imx_pdaf_reg(b, i), CFG_W8, imx_pdaf_gain(b, i));
            if(s != HOST_I2C_OK)
                return s;
        }
    *wrote = CFG_ONE;
    return HOST_I2C_OK;
}

int imx_write_qbc_binned(void) {
    return imx_cci_write(DF_IMX_REG_LPF_INTENSITY_EN, CFG_W8, DF_IMX_LPF_INTENSITY_DISABLED);
}

int imx_write_frame_length(uint32_t lines) {
    return imx_cci_write(DF_IMX_REG_FRAME_LENGTH, CFG_W16, lines);
}

int imx_config_binned(int *pdaf_wrote) {
    int w, s;
    uint32_t marker;
    if((s = imx_write_table(IMX_TABLE_COMMON)) != HOST_I2C_OK) return s;
    // board DT: clock-noncontinuous (imx.csi.clock_noncontinuous)
    if((s = imx_write_clklane(DF_IMX_CLKLANE_BLANK_NONCONT)) != HOST_I2C_OK) return s;
    if((s = imx_write_pdaf_gains(&marker, &w)) != HOST_I2C_OK) return s;
    if(pdaf_wrote) *pdaf_wrote = w;
    if((s = imx_write_table(IMX_TABLE_MODE_BINNED)) != HOST_I2C_OK) return s;
    if((s = imx_write_table(IMX_TABLE_LINK_450)) != HOST_I2C_OK) return s;
    if((s = imx_write_qbc_binned()) != HOST_I2C_OK) return s;
    return imx_write_frame_length(DF_IMX_BINNED_HEIGHT + DF_IMX_BINNED_VBLANK_DEFAULT);
}

int imx_stream_on(void) {
    // imx.stream.start_sequence: MODE_SELECT = streaming is the last write;
    // then the RidgeRun port's wait (imx.stream.start_wait).
    int s = imx_cci_write(DF_IMX_REG_MODE_SELECT, CFG_W8, DF_IMX_MODE_STREAMING);
    delay_us(DF_IMX_STREAM_START_WAIT_US);
    return s;
}

int imx_stream_off(void) {
    return imx_cci_write(DF_IMX_REG_MODE_SELECT, CFG_W8, DF_IMX_MODE_STANDBY);
}

int imx_write_test_pattern(uint32_t mode) {
    return imx_cci_write(DF_IMX_REG_TEST_PATTERN, CFG_W16, mode);
}

int imx_reset_config_binned(int *pdaf_wrote) {
    // imx.sw_reset (R3: 0x0103 <- 1 + the reset wait restores power-up values)
    int s = imx_cci_write(DF_IMX_REG_SW_RESET, CFG_W8, DF_IMX_SW_RESET_ON);
    if(s != HOST_I2C_OK) return s;
    delay_us(DF_IMX_SW_RESET_WAIT_US);
    return imx_config_binned(pdaf_wrote);
}
