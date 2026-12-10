// IMX708 CCI register reads and writes.  See include/imx-cci.h.
#include "imx-cci.h"
#include "device-facts.h"

#define CCI_BYTE_BITS 8         // our choice: bits per byte, for the big-endian assembly
#define CCI_BYTE_MASK 0xff      // our choice: low byte mask
#define CCI_ZERO 0              // our choice: empty value / loop start
#define CCI_ONE 1               // our choice: last-index offset (count - 1)

int imx_cci_read_join(uint16_t reg, unsigned n, uint32_t *val, host_i2c_join_t join) {
    *val = CCI_ZERO;
    if(n == CCI_ZERO || n > IMX_CCI_MAX_READ)
        return HOST_I2C_BADARG;
    // address MSB first: imx.cci.reg_addr_bytes (rpi-imx708-c-618 L911).
    uint8_t a[DF_IMX_CCI_ADDR_BYTES];
    for(unsigned i = CCI_ZERO; i < DF_IMX_CCI_ADDR_BYTES; i++)
        a[i] = (reg >> (CCI_BYTE_BITS * (DF_IMX_CCI_ADDR_BYTES - CCI_ONE - i))) & CCI_BYTE_MASK;
    uint8_t r[IMX_CCI_MAX_READ];
    int s = host_i2c_xfer(IMX_CCI_BUS, DF_IMX_I2C_ADDR, a, DF_IMX_CCI_ADDR_BYTES, r, n, join);
    if(s != HOST_I2C_OK)
        return s;
    uint32_t v = CCI_ZERO;
    for(unsigned i = CCI_ZERO; i < n; i++)
        v = (v << CCI_BYTE_BITS) | r[i];
    *val = v;
    return HOST_I2C_OK;
}

int imx_cci_read(uint16_t reg, unsigned n, uint32_t *val) {
    return imx_cci_read_join(reg, n, val, HOST_I2C_RESTART);
}

int imx_cci_write(uint16_t reg, unsigned n, uint32_t val) {
    if(n == CCI_ZERO || n > IMX_CCI_MAX_WRITE)
        return HOST_I2C_BADARG;
    // one transfer: be16 address then value MSB first (imx.cci.write_format,
    // rpi-imx708-c-618 L940-954).
    uint8_t b[DF_IMX_CCI_ADDR_BYTES + IMX_CCI_MAX_WRITE];
    for(unsigned i = CCI_ZERO; i < DF_IMX_CCI_ADDR_BYTES; i++)
        b[i] = (reg >> (CCI_BYTE_BITS * (DF_IMX_CCI_ADDR_BYTES - CCI_ONE - i))) & CCI_BYTE_MASK;
    for(unsigned i = CCI_ZERO; i < n; i++)
        b[DF_IMX_CCI_ADDR_BYTES + i] = (val >> (CCI_BYTE_BITS * (n - CCI_ONE - i))) & CCI_BYTE_MASK;
    return host_i2c_write(IMX_CCI_BUS, DF_IMX_I2C_ADDR, b, DF_IMX_CCI_ADDR_BYTES + n);
}
