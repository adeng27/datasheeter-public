#ifndef __IMX_CCI_H__
#define __IMX_CCI_H__
// IMX708 CCI (I2C) register access on the camera bus (BSC0).
//
// Read = write [addr_hi, addr_lo] (imx.cci.reg_addr_bytes), repeated start,
// read <n> bytes MSB first (imx.cci.read_format); hardware-checked in R2.
#include "rpi.h"
#include "host.h"

#define IMX_CCI_BUS 0           // our choice: host.h bus 0 = BSC0, the camera connector
#define IMX_CCI_MAX_READ 4      // our choice: the Linux driver reads 1..4 bytes (imx.cci.read_format)
#define IMX_CCI_MAX_WRITE 4     // our choice: the Linux driver writes 1..4 data bytes (imx.cci.write_format)

// read <n> (1..IMX_CCI_MAX_READ) bytes from register <reg>, big-endian into
// *val, joined by <join>.  Returns a host_i2c_status_t.
int imx_cci_read_join(uint16_t reg, unsigned n, uint32_t *val, host_i2c_join_t join);
// the same with the repeated-start join.
int imx_cci_read(uint16_t reg, unsigned n, uint32_t *val);

// write the low <n> (1..IMX_CCI_MAX_WRITE) bytes of <val> to register <reg>,
// big-endian, as one I2C write [addr_hi, addr_lo, data_msb..data_lsb]
// (imx.cci.write_format).  Returns a host_i2c_status_t (HOST_EPROTECT if the
// policy refuses it).
int imx_cci_write(uint16_t reg, unsigned n, uint32_t val);

#endif
