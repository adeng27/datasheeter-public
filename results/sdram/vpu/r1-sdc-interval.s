# R1: two reads of one register a set interval apart inside one
# EXECUTE_CODE call, each bracketed by system-timer CLO reads (X-R1-CYC
# showed SD_CYC restarts near 0xABD at every call, so an interval that spans
# two calls measures nothing).  Read only on the sampled address.
#   r0 = result area, bus address (ARM phys | 0x40000000): 6 words
#   r1 = bus address to sample
#   r2 = bus address of the system timer CLO
#   r3 = interval in microseconds (< 2^31)
# Result: CLO, word, CLO, CLO, word, CLO.  The CLO pair around each word
# bounds when it was read.  Returns r0 = 0.  Leaf code: r0-r5 only.

        .equ    MARKER, 0x52314956      # our choice: 'R1IV' (names the image)

        .org    0
        ld      r4, (r2)                # a0
        st      r4, (r0)
        ld      r5, (r1)                # word 0
        st      r5, 4(r0)
        ld      r4, (r2)                # a1
        st      r4, 8(r0)
wait:
        ld      r5, (r2)                # CLO always advances: bounded wait
        sub     r5, r4
        cmp     r5, r3
        blt     wait
        ld      r5, (r2)                # b0
        st      r5, 12(r0)
        ld      r5, (r1)                # word 1
        st      r5, 16(r0)
        ld      r5, (r2)                # b1
        st      r5, 20(r0)
        mov     r0, 0
        rts
