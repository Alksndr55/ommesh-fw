/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 QSPI External NOR Flash Driver
 * Hardware QSPI driver for LilyGO T-Echo 2 MB QSPI flash (mapped at 0x01000000):
 *   - Power: P0.12 (already enabled by board_init)
 *   - Pins:  SCK P1.14, CSN P1.15, IO0 P1.12, IO1 P1.13, IO2 P0.07, IO3 P0.05
 *   - FAST_READ / PP @ 8 MHz, 4 KB sector erase, unaligned bounce-buffered DMA
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"
    .include "board_desc_consts.inc"

    .equ NRF_QSPI_BASE,         0x40029000
    .equ QSPI_TASKS_ACT,        0x000
    .equ QSPI_TASKS_RD,         0x004
    .equ QSPI_TASKS_WR,         0x008
    .equ QSPI_TASKS_ER,         0x00C
    .equ QSPI_EVENTS_RDY,       0x100
    .equ QSPI_ENABLE,           0x500
    .equ QSPI_READ_SRC,         0x504
    .equ QSPI_READ_DST,         0x508
    .equ QSPI_READ_CNT,         0x50C
    .equ QSPI_WRITE_DST,        0x510
    .equ QSPI_WRITE_SRC,        0x514
    .equ QSPI_WRITE_CNT,        0x518
    .equ QSPI_ERASE_PTR,        0x51C
    .equ QSPI_ERASE_LEN,        0x520
    .equ QSPI_PSEL_SCK,         0x524
    .equ QSPI_PSEL_CSN,         0x528
    .equ QSPI_PSEL_IO0,         0x530
    .equ QSPI_PSEL_IO1,         0x534
    .equ QSPI_PSEL_IO2,         0x538
    .equ QSPI_PSEL_IO3,         0x53C
    .equ QSPI_XIPOFFSET,        0x540
    .equ QSPI_IFCONFIG0,        0x544
    .equ QSPI_IFCONFIG1,        0x600
    .equ QSPI_IFTIMING,         0x640

    .equ NRF_P0_BASE,           0x50000000
    .equ NRF_P1_BASE,           0x50000300
    .equ GPIO_OUTSET,           0x508
    .equ GPIO_PIN_CNF,          0x700


    .bss
    .align 2
qspi_inited:
    .word 0

    .section .text._qspi_cfg_pin, "ax", %progbits
    .type _qspi_cfg_pin, %function
    .thumb_func
_qspi_cfg_pin:
    /* r0 = gpio_base, r1 = pin_num (0..31) */
    movs    r2, #1
    lsl     r2, r2, r1
    str     r2, [r0, #GPIO_OUTSET]
    movw    r3, #0x0301             /* DIR=Output | DRIVE=H0H1 */
    add     r2, r0, #GPIO_PIN_CNF
    str     r3, [r2, r1, lsl #2]
    bx      lr
    .size _qspi_cfg_pin, . - _qspi_cfg_pin

/* ----------------------------------------------------------------------------
 * u32 hal_qspi_init() -> 1 if T-Echo QSPI ready, 0 otherwise
 * ---------------------------------------------------------------------------- */
    .section .text.hal_qspi_init, "ax", %progbits
    .global hal_qspi_init
    .type hal_qspi_init, %function
    .thumb_func
hal_qspi_init:
    ldr     r0, =qspi_inited
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lqi_ok

    push    {r4-r6, lr}
    ldr     r0, =g_board_desc
    ldr     r0, [r0, #BDESC_HW_CAPS]
    tst     r0, #HW_CAP_QSPI
    beq     .Lqi_fail

    /* Ensure P0.12 (3.3V peripherals) is driven high */
    ldr     r4, =NRF_P0_BASE
    movs    r0, #1
    lsls    r0, r0, #12
    str     r0, [r4, #GPIO_OUTSET]
    movs    r1, #1
    str     r1, [r4, #(GPIO_PIN_CNF + 12 * 4)]

    /* Configure QSPI pins with H0H1 drive */
    ldr     r5, =NRF_P1_BASE
    mov     r0, r5
    movs    r1, #14
    bl      _qspi_cfg_pin           /* SCK P1.14 */
    mov     r0, r5
    movs    r1, #15
    bl      _qspi_cfg_pin           /* CSN P1.15 */
    mov     r0, r5
    movs    r1, #12
    bl      _qspi_cfg_pin           /* IO0 P1.12 */
    mov     r0, r5
    movs    r1, #13
    bl      _qspi_cfg_pin           /* IO1 P1.13 */
    mov     r0, r4
    movs    r1, #7
    bl      _qspi_cfg_pin           /* IO2 P0.07 */
    mov     r0, r4
    movs    r1, #5
    bl      _qspi_cfg_pin           /* IO3 P0.05 */

    ldr     r4, =NRF_QSPI_BASE
    movs    r0, #0
    str     r0, [r4, #QSPI_ENABLE]
    movs    r0, #(32 + 14)
    str     r0, [r4, #QSPI_PSEL_SCK]
    movs    r0, #(32 + 15)
    str     r0, [r4, #QSPI_PSEL_CSN]
    movs    r0, #(32 + 12)
    str     r0, [r4, #QSPI_PSEL_IO0]
    movs    r0, #(32 + 13)
    str     r0, [r4, #QSPI_PSEL_IO1]
    movs    r0, #7
    str     r0, [r4, #QSPI_PSEL_IO2]
    movs    r0, #5
    str     r0, [r4, #QSPI_PSEL_IO3]

    /* IFCONFIG0: 24-bit addr, 256B page, FAST_READ, PP -> 0 */
    movs    r0, #0
    str     r0, [r4, #QSPI_IFCONFIG0]
    /* IFCONFIG1: SCKDELAY=80, Mode0, SCKFREQ=3 (8 MHz) */
    movw    r0, #80
    movt    r0, #0x3000
    str     r0, [r4, #QSPI_IFCONFIG1]
    /* IFTIMING: RXDELAY=2 */
    movw    r0, #0x0200
    str     r0, [r4, #QSPI_IFTIMING]
    /* XIPOFFSET = 0, ENABLE = 1, TASKS_ACTIVATE = 1 */
    movs    r0, #0
    str     r0, [r4, #QSPI_XIPOFFSET]
    movs    r1, #1
    str     r1, [r4, #QSPI_ENABLE]
    str     r0, [r4, #QSPI_EVENTS_RDY]
    str     r1, [r4, #QSPI_TASKS_ACT]

    ldr     r2, =2000000
1:
    ldr     r0, [r4, #QSPI_EVENTS_RDY]
    cmp     r0, #0
    bne     2f
    subs    r2, r2, #1
    bne     1b
    b       .Lqi_fail
2:
    movs    r0, #0
    str     r0, [r4, #QSPI_EVENTS_RDY]
    ldr     r0, =qspi_inited
    movs    r1, #1
    str     r1, [r0]
    movs    r0, #1
    pop     {r4-r6, pc}

.Lqi_fail:
    movs    r0, #0
    pop     {r4-r6, pc}

.Lqi_ok:
    movs    r0, #1
    bx      lr
    .size hal_qspi_init, . - hal_qspi_init


/* ----------------------------------------------------------------------------
 * u32 hal_qspi_read(u32 qspi_off, u8 *dst, u32 len) -> 0=ok, non-zero=err
 * Supports arbitrary offset, destination alignment, and byte length via 64B stack bounce.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_qspi_read, "ax", %progbits
    .global hal_qspi_read
    .type hal_qspi_read, %function
    .thumb_func
hal_qspi_read:
    cmp     r2, #0
    beq     .Lqr_ret0
    push    {r4-r9, lr}
    sub     sp, sp, #68             /* 64B DMA bounce buf [sp..sp+63] + 4B pad (8B aligned) */
    mov     r4, r0                  /* qspi_off */
    mov     r5, r1                  /* dst */
    mov     r6, r2                  /* rem */

    bl      hal_qspi_init
    cmp     r0, #0
    bne     .Lqr_ready

    /* QSPI unavailable: fill dst with 0xFF and report error */
    movs    r0, #0xFF
1:
    strb    r0, [r5], #1
    subs    r6, r6, #1
    bne     1b
    b       .Lqr_fail

.Lqr_ready:
    bic     r7, r4, #3              /* at = qspi_off & ~3 */
    and     r8, r4, #3              /* skip = qspi_off & 3 */
    ldr     r9, =NRF_QSPI_BASE

.Lqr_loop:
    cmp     r6, #0
    beq     .Lqr_done
    add     r0, r6, r8              /* want = min(rem + skip, 64) */
    cmp     r0, #64
    it      hi
    movhi   r0, #64
    adds    r1, r0, #3
    bic     r1, r1, #3              /* aligned_cnt */

    str     r7, [r9, #QSPI_READ_SRC]
    mov     r2, sp
    str     r2, [r9, #QSPI_READ_DST]
    str     r1, [r9, #QSPI_READ_CNT]
    movs    r2, #0
    str     r2, [r9, #QSPI_EVENTS_RDY]
    movs    r2, #1
    str     r2, [r9, #QSPI_TASKS_RD]

    ldr     r3, =1000000
2:
    ldr     r2, [r9, #QSPI_EVENTS_RDY]
    cmp     r2, #0
    bne     3f
    subs    r3, r3, #1
    bne     2b
    b       .Lqr_fail
3:
    dsb
    subs    r2, r0, r8              /* n = want - skip */
    add     r3, sp, r8              /* src = buf + skip */
    mov     r12, r2
4:
    ldrb    r0, [r3], #1
    strb    r0, [r5], #1
    subs    r12, r12, #1
    bne     4b

    subs    r6, r6, r2              /* rem -= n */
    add     r7, r7, r1              /* at += aligned_cnt */
    movs    r8, #0                  /* skip = 0 */
    b       .Lqr_loop

.Lqr_done:
    movs    r0, #0
    b       .Lqr_out
.Lqr_fail:
    movs    r0, #1
.Lqr_out:
    add     sp, sp, #68
    pop     {r4-r9, pc}
.Lqr_ret0:
    movs    r0, #0
    bx      lr
    .size hal_qspi_read, . - hal_qspi_read


/* ----------------------------------------------------------------------------
 * u32 hal_qspi_write(u32 qspi_off, const u8 *src, u32 len) -> 0=ok, non-zero=err
 * Writes 4-byte-aligned qspi_off via 64B stack bounce (0xFF-padded tail).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_qspi_write, "ax", %progbits
    .global hal_qspi_write
    .type hal_qspi_write, %function
    .thumb_func
hal_qspi_write:
    cmp     r2, #0
    beq     .Lqw_ret0
    push    {r4-r8, lr}
    sub     sp, sp, #64             /* 64B DMA bounce buf (8B aligned) */
    mov     r4, r0                  /* qspi_off */
    mov     r5, r1                  /* src */
    mov     r6, r2                  /* rem */

    bl      hal_qspi_init
    cmp     r0, #0
    beq     .Lqw_fail
    ldr     r7, =NRF_QSPI_BASE

.Lqw_loop:
    cmp     r6, #0
    beq     .Lqw_done
    mov     r8, r6
    cmp     r8, #64
    it      hi
    movhi   r8, #64                 /* chunk = min(rem, 64) */
    adds    r1, r8, #3
    bic     r1, r1, #3              /* aligned_cnt */

    /* Pad trailing word with 0xFF, then copy chunk bytes to stack bounce */
    mvn     r0, #0
    subs    r2, r1, #4
    str     r0, [sp, r2]
    movs    r2, #0
1:
    ldrb    r3, [r5, r2]
    strb    r3, [sp, r2]
    adds    r2, r2, #1
    cmp     r2, r8
    blo     1b

    dsb
    str     r4, [r7, #QSPI_WRITE_DST]
    mov     r2, sp
    str     r2, [r7, #QSPI_WRITE_SRC]
    str     r1, [r7, #QSPI_WRITE_CNT]
    movs    r2, #0
    str     r2, [r7, #QSPI_EVENTS_RDY]
    movs    r2, #1
    str     r2, [r7, #QSPI_TASKS_WR]

    ldr     r3, =2000000
2:
    ldr     r2, [r7, #QSPI_EVENTS_RDY]
    cmp     r2, #0
    bne     3f
    subs    r3, r3, #1
    bne     2b
    b       .Lqw_fail
3:
    add     r4, r4, r8
    add     r5, r5, r8
    subs    r6, r6, r8
    b       .Lqw_loop

.Lqw_done:
    movs    r0, #0
    b       .Lqw_out
.Lqw_fail:
    movs    r0, #1
.Lqw_out:
    add     sp, sp, #64
    pop     {r4-r8, pc}
.Lqw_ret0:
    movs    r0, #0
    bx      lr
    .size hal_qspi_write, . - hal_qspi_write


/* ----------------------------------------------------------------------------
 * u32 hal_qspi_erase_sector(u32 qspi_off) -> 0=ok, non-zero=err
 * Erases one 4 KB sector in external QSPI NOR flash.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_qspi_erase_sector, "ax", %progbits
    .global hal_qspi_erase_sector
    .type hal_qspi_erase_sector, %function
    .thumb_func
hal_qspi_erase_sector:
    push    {r4-r6, lr}
    bic     r4, r0, #0xFF
    bic     r4, r4, #0x0F00         /* 4 KB align */
    bl      hal_qspi_init
    cmp     r0, #0
    beq     .Lqe_fail

    ldr     r5, =NRF_QSPI_BASE
    str     r4, [r5, #QSPI_ERASE_PTR]
    movs    r0, #0                  /* 0 = 4 KB sector */
    str     r0, [r5, #QSPI_ERASE_LEN]
    str     r0, [r5, #QSPI_EVENTS_RDY]
    movs    r0, #1
    str     r0, [r5, #QSPI_TASKS_ER]

    ldr     r4, =5000000
1:
    ldr     r0, [r5, #QSPI_EVENTS_RDY]
    cmp     r0, #0
    bne     .Lqe_ok
    subs    r4, r4, #1
    bne     1b

.Lqe_fail:
    movs    r0, #1
    pop     {r4-r6, pc}
.Lqe_ok:
    movs    r0, #0
    pop     {r4-r6, pc}
    .size hal_qspi_erase_sector, . - hal_qspi_erase_sector
