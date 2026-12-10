#ifndef __IMX_CONFIG_H__
#define __IMX_CONFIG_H__
// IMX708 mode configuration in standby: 2x2-binned 2304x1296 RAW10, 2 lanes,
// 450 MHz link.  The sequence is imx.stream.start_sequence (rpi-imx708-c-618
// L1491-1580) without the final MODE_SELECT = streaming:
//
//   common regs (imx.table.common), 0x3220 clock-lane mode, PDAF gains if
//   0x7B10 reads IMX_PDAF_GAINS_MARKER (imx.pdaf_gains.sequence), mode table
//   (imx.table.mode_binned), link regs (imx.table.link_450mhz), QBC LPF
//   disabled (binned mode is not re-mosaic), then the frame length control.
//
// The tables are extracted from the driver source at build time
// (tools/extract_tables.py); nothing here starts streaming.
#include "imx-regs.h"

typedef enum {
    IMX_TABLE_COMMON,
    IMX_TABLE_MODE_BINNED,
    IMX_TABLE_LINK_450,
    IMX_TABLE_COUNT,
} imx_table_id_t;

// the table, its length in *n (NULL for an unknown id)
const imx_reg8_t *imx_table(imx_table_id_t id, unsigned *n);
// write every entry of a table in order (8-bit writes); stops at the first
// failed transfer and returns its host_i2c_status_t (HOST_I2C_OK if all went)
int imx_write_table(imx_table_id_t id);

// 0x3220 <- v (the driver writes IMX_CLKLANE_BLANK_NONCONT for a
// non-continuous clock lane, as this board's DT asks, else 0)
int imx_write_clklane(uint8_t v);

// PDAF gains, the driver's branch: read IMX_REG_PDAF_GAINS_L (8-bit) into
// *marker; if it equals IMX_PDAF_GAINS_MARKER write the gain table to
// both banks and set *wrote = 1, else *wrote = 0.  Returns a status.
int imx_write_pdaf_gains(uint32_t *marker, int *wrote);
// the value the driver writes to PDAF bank <bank> (0 = L, 1 = R) register
// <i> (0 .. IMX_PDAF_GAINS_COUNT-1), and that register's address
uint8_t imx_pdaf_gain(unsigned bank, unsigned i);
uint16_t imx_pdaf_reg(unsigned bank, unsigned i);
#define IMX_PDAF_BANKS 2        // our choice: the driver writes two banks (L at 0x7B10, R at 0x7C00)

// QBC for a non-re-mosaic mode: LPF intensity enable <- disabled
int imx_write_qbc_binned(void);

// FRAME_LENGTH_LINES (16-bit) <- lines
int imx_write_frame_length(uint32_t lines);

// the whole standby configuration above, frame length = height + default
// vblank.  Returns the first failing status.  *pdaf_wrote may be NULL.
int imx_config_binned(int *pdaf_wrote);

// MODE_SELECT <- streaming (the last write of imx.stream.start_sequence),
// then wait IMX_STREAM_START_WAIT_US.  Start the receiver first.
int imx_stream_on(void);
// MODE_SELECT <- standby.  Stop the receiver after this.
int imx_stream_off(void);
// software reset, then imx_config_binned().  R5 (x-restart): after
// MODE_SELECT has gone streaming -> standby, a second MODE_SELECT =
// streaming gives no frames, even with every table re-written; it does
// after this.  Use it before every stream start but the first.
int imx_reset_config_binned(int *pdaf_wrote);
// TEST_PATTERN (16-bit) <- mode (IMX_TEST_PATTERN_*)
int imx_write_test_pattern(uint32_t mode);

#endif
