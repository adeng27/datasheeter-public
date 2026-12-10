# R9: register-script program.  Runs an op list from ARM RAM so the 0x7F
# codec core (reachable only by the VPU or DMA, R3/R7) can be driven by the
# ARM.  Called by EXECUTE_CODE (vpu.abi.args):
#   r0 = bus address of the op list     (ARM phys | 0x40000000, R6)
#   r1 = bus address of the result area (ARM phys | 0x40000000, R6)
# and returns r0 = bus address of the op that ended the list (END or an
# unknown opcode), so the ARM sees how far it got.
#
# Op entry, 4 words:  { op, addr, mask, value }
#   op bits 7:0 = opcode, bits 31:8 = count (poll limit, delay length)
# Result entry, 2 words per op: { value, aux }
#   1 READ   value = ld(addr)                               aux = 0
#   2 WRITE  st value -> addr; value = value                aux = 0
#   3 RMW    new = (ld(addr) & ~mask) | value, st new;      value = new, aux = old
#   4 POLL   read addr until (v & mask) == value, at most count reads
#            (count >= 1); value = last word read,          aux = reads,
#            bit 31 of aux set if the limit ended the poll
#   5 DELAY  count empty loop iterations; value = count     aux = 0
#   0 END    (or any other opcode) return
#
# Leaf code: only r0-r5, no stack, branches pc-relative only
# (vpu.code.position_independent).  r0 = op pointer, r1 = result pointer.

        .equ    MARKER, 0x56505539      # our choice: 'VPU9' (not stored; names the image)

        .org    0
next:
        ld      r3, (r0)                # op word
        mov     r4, r3
        and     r4, 0xFF                # r4 = opcode
        lsr     r3, 8                   # r3 = count
        ld      r5, 4(r0)               # r5 = addr
        cmp     r4, 1
        beq     op_read
        cmp     r4, 2
        beq     op_write
        cmp     r4, 3
        beq     op_rmw
        cmp     r4, 4
        beq     op_poll
        cmp     r4, 5
        beq     op_delay
        rts                             # END / unknown: r0 = this op

op_read:
        ld      r4, (r5)
        mov     r2, 0
        b       store

op_write:
        ld      r4, 12(r0)
        st      r4, (r5)
        mov     r2, 0
        b       store

op_rmw:
        ld      r2, (r5)                # old
        ld      r4, 8(r0)               # mask
        bic     r4, r2, r4              # old & ~mask
        ld      r3, 12(r0)
        or      r4, r3                  # new
        st      r4, (r5)
        b       store

op_poll:
        mov     r2, 0                   # reads so far
poll_loop:
        ld      r4, (r0)
        lsr     r4, 8                   # limit
        cmp     r2, r4
        beq     poll_limit
        ld      r4, (r5)                # v
        add     r2, 1
        st      r4, (r1)                # keep the last word read in the slot
        ld      r3, 8(r0)
        and     r3, r4                  # v & mask
        ld      r4, 12(r0)
        cmp     r3, r4
        bne     poll_loop
        ld      r4, (r1)
        b       store
poll_limit:
        ld      r4, (r1)
        or      r2, 0x80000000
        b       store

op_delay:
        mov     r4, r3
delay_loop:
        cmp     r3, 0
        beq     delay_done
        sub     r3, 1
        b       delay_loop
delay_done:
        mov     r2, 0
        b       store

store:
        st      r4, (r1)
        st      r2, 4(r1)
        add     r0, 16
        add     r1, 8
        b       next
