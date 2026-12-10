# R8: our R6 VPU program (src/vpu/r6-vpu-prog.s) with one codec register
# load added.  Same syntax, ABI and formula as R6 (vpu.abi.args):
#   r0 = bus address of a 16-word result area (ARM-coherent 0x4 alias, R6),
#   r1..r4 = arguments, r5 = bus address of the codec register to read
#        (0x7E... control side, vpu.mmio.periph_bus_base, or the 0x7F core).
# It writes
#   word 0 = MARKER
#   word 1 = RESULT
#   word 2 = the word loaded from (r5)
# and returns RESULT in r0.  The other 13 words are not touched.
#
# Formula (all mod 2^32, as R6; r5 is the register address, so the result
# differs between argument sets that name different registers):
#   RESULT = r1 * r2 + (r3 ^ r4) - (r5 << 3)
#
# Leaf code: only r0-r5, no stack, no references to our own labels
# (vpu.code.position_independent).  tools/vpu-bin2h.py reads MARKER below.

        .equ    MARKER, 0x56505538      # our choice: 'VPU8'

        .org    0
entry:
        mul     r1, r2                  # r1 = r1 * r2
        eor     r3, r4                  # r3 = r3 ^ r4
        add     r1, r3                  # r1 = r1*r2 + (r3 ^ r4)
        ld      r4, (r5)                # r4 = the codec word (r4 no longer needed)
        lsl     r5, 3                   # r5 = r5 << 3
        sub     r1, r5                  # r1 = RESULT
        mov     r2, MARKER
        st      r2, (r0)                # word 0
        st      r1, 4(r0)               # word 1
        st      r4, 8(r0)               # word 2
        mov     r0, r1                  # return RESULT
        rts
