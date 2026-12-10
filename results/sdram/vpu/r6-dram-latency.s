# R6: timed alternating loads, from our VPU code (EXECUTE_CODE).
# Loads and result-area stores only: the one st targets r0, our result area.
#   r0 = result area, bus address (ARM phys | coherent alias)
#   r1 = bus address of the counter (ARM-timer free-running counter)
#   r2 = bus address A (any alias)
#   r3 = bus address B (any alias; B = A gives one repeated line)
#   r4 = number of trials (>= 1)
#   r5 = load pairs per trial (>= 1): each trial loads A, B, A, B, ...
#        (2 * r5 loads)
# Per trial: one warm-up load of A, then counter, the 2 * r5 loads, counter.
# out: result word t = counter after - counter before, trial t.
# VPU interrupts are off for each trial only (di ... ei, about 10 us): the
# first run (R6-20261203-181310.log) had 5 of 3200 L2-hit trials 13-50 us
# long, an interrupt taken inside the timed loads, which also shows that
# interrupts are enabled when EXECUTE_CODE calls us, so ei restores them.
# Every address is built from the previous loaded word (eor x,x = 0, added
# in), as in H14, so no load can start before the one before it returned.
# Returns r0 = 0.

        .equ    MARKER, 0x5236444C      # our choice: 'R6DL' (names the image)

        .org    0
        push    r6-r9, lr
trial:
        di
        ld      r6, (r2)                # warm-up load of A
        eor     r6, r6
        add     r6, r1
        ld      r6, (r6)                # counter before
        mov     r7, r6
        eor     r7, r6                  # 0, after the counter arrived
        mov     r8, r5
pair:
        add     r7, r2
        ld      r7, (r7)                # A
        eor     r7, r7
        add     r7, r3
        ld      r7, (r7)                # B
        eor     r7, r7
        sub     r8, 1
        cmp     r8, 0
        bgt     pair
        add     r7, r1
        ld      r7, (r7)                # counter after
        ei
        sub     r7, r6
        st      r7, (r0)
        add     r0, 4
        sub     r4, 1
        cmp     r4, 0
        bgt     trial
        mov     r0, 0
        pop     r6-r9, pc
