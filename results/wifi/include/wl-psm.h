#ifndef __WL_PSM_H__
#define __WL_PSM_H__
// D11 object memory (ucode memory, SHM) from the host, for our own PSM programs (R12-R14).
// Facts: wd11.reg.objaddr / objdata, wd11.objaddr.sel_ucm / sel_shm / auto_inc / word_index,
// wd11.psm.ucm_write.  All accesses go through wl-regs' cached window (call wl_win_forget() as it says).
#include "wl-regs.h"

// Write n 32-bit words to ucode memory from word 0 (objaddr = AUTO_INC | UCM_SEL, read back, then objdata
// in order).  *oa_rb gets the objaddr read-back.  Returns 0 or the first failing rc.
int wl_ucode_write(const unsigned *w, unsigned n, uint32_t *oa_rb);
// Read n 32-bit words of ucode memory from word 0 into buf (auto-increment read).
int wl_ucode_read(unsigned *buf, unsigned n);
// SHM: byte offset off (multiple of 4) as one 32-bit objdata word (low half = 16-bit SHM word off/2).
int wl_shm_rd32(unsigned off, uint32_t *v);
int wl_shm_wr32(unsigned off, uint32_t v);
// SHM 16-bit word at byte offset off (even).
int wl_shm_rd16(unsigned off, uint16_t *v);
#endif
