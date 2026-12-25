/* a0=args, a1=verified XIP source, a2=length, a3=entry, a4=sizeof(args).
 * Leaf in XIP: an interrupt or spill during the overlay would use dead RAM. */
    .section .text.zc_enter_ram,"ax",@progbits
    .balign 4
    .globl zc_enter_ram
    .type zc_enter_ram,@function
zc_enter_ram:
    csrci mstatus, 8
    li t0, 0x02004000            /* stop the app's machine timer compare */
    li t1, -1
    sw t1, 0(t0)
    sw t1, 4(t0)
    li t0, 0x02800000            /* hart 0 CLIC: disable and clear each line */
    li t1, CONFIG_IRQ_NUM
1:  sb zero, 0x400(t0)
    sb zero, 0(t0)
    addi t0, t0, 1
    addi t1, t1, -1
    bnez t1, 1b
    li t0, 0x4000c030            /* DMA global enable, channels checked idle */
    sw zero, 0(t0)
    fence iorw, iorw

    li t0, 0x4202f000            /* stackless memmove to transition scratch */
    bleu t0, a0, 3f
    add a0, a0, a4
    add t0, t0, a4
2:  addi a0, a0, -1
    addi t0, t0, -1
    lbu t1, 0(a0)
    sb t1, 0(t0)
    addi a4, a4, -1
    bnez a4, 2b
    j 4f
3:  lbu t1, 0(a0)
    sb t1, 0(t0)
    addi a0, a0, 1
    addi t0, t0, 1
    addi a4, a4, -1
    bnez a4, 3b
4:  li sp, 0x42030000
    li t0, 0x42014000
5:  lbu t1, 0(a1)
    sb t1, 0(t0)
    addi a1, a1, 1
    addi t0, t0, 1
    addi a2, a2, -1
    bnez a2, 5b
    fence rw, rw
    fence.i
    li a0, 0x4202f000
    jr a3
    .size zc_enter_ram, .-zc_enter_ram
