.section .entry,"ax",@progbits
.global worker_entry
worker_entry:
    csrci mstatus, 8
    .option push
    .option norelax
    la gp, __global_pointer$
    .option pop
    la sp, __sp
    la t0, worker_trap
    ori t0, t0, 3
    csrw mtvec, t0
    la t0, worker_vectors
    csrw 0x307, t0
    li t0, 0x6000
    csrs mstatus, t0
    fscsr zero
    la t0, __bss
    la t1, __bss_end
1:  bgeu t0, t1, 2f
    sw zero, 0(t0)
    addi t0, t0, 4
    j 1b
2:  call worker_main
    j worker_reset

.balign 256
.global worker_trap
worker_trap:
    /* Synchronous fault, or an IRQ delivered via common entry. */
    j worker_irq

.balign 64
.global worker_vectors
worker_vectors:
    .rept 80
    .word worker_irq
    .endr
