.section .init, "ax"
.global _start
.type _start, @function
.option push
.option norelax
_start:
    # 割り込みを禁止し、Flash の実アドレスで実行を続ける。
    csrci mstatus, 8
    lui t0, %hi(.Linit)
    jr %lo(.Linit)(t0)
.Linit:
    la gp, __global_pointer$
    la sp, _stack_top
    la t0, .Ltrap
    csrw mtvec, t0

    # 初期値のある変数を Flash から SRAM に転送する。
    la t0, _sidata
    la t1, _sdata
    la t2, _edata
.Lcopy:
    bgeu t1, t2, .Lbss
    lw t3, 0(t0)
    sw t3, 0(t1)
    addi t0, t0, 4
    addi t1, t1, 4
    j .Lcopy

    # .bss をゼロで初期化する。
.Lbss:
    la t0, _sbss
    la t1, _ebss
.Lzero:
    bgeu t0, t1, .Lmain
    sw zero, 0(t0)
    addi t0, t0, 4
    j .Lzero
.Lmain:
    tail main

    # 例外発生時はここで停止する。
.balign 64
.Ltrap:
    # PB9 (EN) を Low にしてから TIMER3 の出力を遮断する。
    li t0, 0x40010c10
    li t1, 0x02000000
    sw t1, 0(t0)
    li t0, 0x40000820
    sw zero, 0(t0)
.Lhalt:
    wfi
    j .Lhalt
.size _start, . - _start
.option pop
