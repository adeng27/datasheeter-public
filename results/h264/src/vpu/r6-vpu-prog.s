# R6: our first assembled VPU program (vasm vidcore std syntax,
# vpu.toolchain.vasm_syntax).  Called by EXECUTE_CODE (vpu.abi.args):
#   r0 = bus address of a 16-word result area (0xC uncached alias,
#        vpu.alias.uncached), r1..r5 = arguments.
# It writes
#   word 0 = MARKER
#   word 1 = RESULT
# and returns RESULT in r0.  The other 14 words are not touched.
#
# Formula (all mod 2^32; the ARM computes the same from the same arguments):
#   RESULT = r1 * r2 + (r3 ^ r4) - (r5 << 3)
#
# Leaf code: only r0-r5, no stack, no references to our own labels, so it
# runs wherever the ARM loads it (vpu.code.position_independent).
# The ARM test reads MARKER from the .equ line below (tools/vpu-bin2h.py).

        .equ    MARKER, 0x56505536      # our choice: 'VPU6'

        .org    0
entry:
        mul     r1, r2                  # r1 = r1 * r2
        eor     r3, r4                  # r3 = r3 ^ r4
        add     r1, r3                  # r1 = r1*r2 + (r3 ^ r4)
        lsl     r5, 3                   # r5 = r5 << 3
        sub     r1, r5                  # r1 = RESULT
        mov     r2, MARKER
        st      r2, (r0)                # word 0
        st      r1, 4(r0)               # word 1
        mov     r0, r1                  # return RESULT
        rts
