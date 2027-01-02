    .section .text.start, "ax"
    .globl _start
_start:
    /* Set stack pointer inside 32 KiB shell_bfm RAM (above 0x3000 result word) */
    li      sp, 0x00004000

    /* Register minimal fail-fast trap handler */
    la      t0, _trap_handler
    .option push
    .option arch, +zicsr
    csrw    mtvec, t0
    .option pop

    /* Clear .bss */
    la      t0, __bss_start
    la      t1, __bss_end
1:
    bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b
2:
    call    main

_halt:
    wfi
    j       _halt

    .align 2
_trap_handler:
    li      t0, 0x80000010
    li      t1, 0x3         /* SET_ERR | SET_DONE */
    sw      t1, 0(t0)
3:
    j       3b
