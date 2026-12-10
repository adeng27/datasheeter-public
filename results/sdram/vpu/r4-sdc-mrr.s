# R4: one LPDDR2 mode-register READ through SD_MR, the way start.elf's own
# plain routine 0xCEC016C4 does it (R3-fwscan-20261203-130710.log): wait
# DONE, store the MR number (RW=0, HI_Z=0, WDATA=0), wait DONE, read SD_MR.
# Both waits are bounded by one deadline on the system timer; if DONE never
# shows before the store, nothing is stored.
#   r0 = result area, bus address (ARM phys | 0x40000000): 6 words
#   r1 = bus address of SD_MR
#   r2 = bus address of the system timer CLO
#   r3 = the word to store (the MR number; the ARM caller checks it)
#   r4 = timeout in microseconds for both waits together (< 2^31)
# Result: CLO at start, last SD_MR seen before the store, CLO just after the
# store, last SD_MR seen in the second wait, CLO at DONE, SD_MR read again.
# Returns r0 = 0 done, 1 = DONE never set before the store (no store),
# 2 = DONE not back before the deadline after the store.
# Leaf code: r0-r5 only, pc-relative branches.  DONE is bit 31, so "DONE
# set" is "word < 0" (sdc.mr.done.mask).

        .equ    MARKER, 0x52344D52      # our choice: 'R4MR' (names the image)

        .org    0
        ld      r5, (r2)                # CLO at start
        st      r5, (r0)
        add     r4, r5                  # r4 = deadline
w1:
        ld      r5, (r1)                # SD_MR before the store
        st      r5, 4(r0)
        cmp     r5, 0
        blt     go                      # DONE set: port idle
        ld      r5, (r2)
        sub     r5, r4
        cmp     r5, 0
        blt     w1
        mov     r0, 1                   # never idle: no store issued
        rts
go:
        st      r3, (r1)                # the MR read command
        ld      r5, (r2)
        st      r5, 8(r0)
w2:
        ld      r5, (r1)
        st      r5, 12(r0)
        cmp     r5, 0
        blt     fin
        ld      r5, (r2)
        sub     r5, r4
        cmp     r5, 0
        blt     w2
        mov     r0, 2
        rts
fin:
        ld      r5, (r2)                # CLO at DONE
        st      r5, 16(r0)
        ld      r5, (r1)                # SD_MR once more
        st      r5, 20(r0)
        mov     r0, 0
        rts
