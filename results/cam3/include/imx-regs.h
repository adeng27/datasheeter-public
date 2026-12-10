#ifndef __IMX_REGS_H__
#define __IMX_REGS_H__
// One 8-bit register write of a driver table: the element type of the
// tables that tools/extract_tables.py writes to include/gen/imx-tables.h.
#include "rpi.h"

typedef struct {
    uint16_t reg;
    uint8_t val;
} imx_reg8_t;

#endif
