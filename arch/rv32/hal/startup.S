/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 Bare-Metal Startup
 * Sets gp, sp, mtvec, clears .bss, disables watchdogs, initializes SYSTIMER,
 * calls board_init() then app_main().
 * ============================================================================ */

.section .rodata_desc, "a", @progbits
.balign 4
.globl g_esp_app_desc
g_esp_app_desc:
    /* ESP-IDF esp_app_desc_t (256 bytes) required at IROM[0] (0x42000020) */
    .word 0xABCD5432                /* magic_word */
    .word 0                         /* secure_version */
    .word 0, 0                      /* reserv1[2] */
#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
.Lapp_desc_ver:
    .ascii "ommesh-fw "
    .ascii MCFW_VERSION_STR         /* version[32] */
    .space 32 - (. - .Lapp_desc_ver)
    .ascii "ommesh-fw"              /* project_name[32] */
    .space 23
    .ascii "00:00:00"               /* time[16] */
    .space 8
    .ascii "2026-12-05"             /* date[16] */
    .space 6
    .ascii "v5.0-asm"               /* idf_ver[32] */
    .space 24
    .space 32                       /* app_elf_sha256[32] */
    .space 80                       /* min/max efuse + reserv2 */

    .weak c6_ble_mac_isr
    .weak hal_cpu_power_init

.include "board_desc_consts.inc"
.weak g_board_desc

.section .trap, "ax", @progbits
.align 8                                /* 256-byte alignment required for mtvec */
.option push
.option norelax
.option norvc                           /* EVERY vector entry MUST be exactly 4 bytes! */
.globl _trap_vector
.type _trap_vector, @function
_trap_vector:
    j       .Ltrap_exc_halt             /* 0:  synchronous exceptions */
    j       .Ltrap_irq_ble              /* 1:  PLIC IRQ 1 (BT_MAC / BLE) */
    j       .Ltrap_irq_systimer         /* 2:  PLIC IRQ 2 (SYSTIMER_TARGET0) */
    j       .Ltrap_irq_nop              /* 3:  reserved (CLINT MSIP) */
    j       .Ltrap_irq_nop              /* 4:  reserved */
    j       .Ltrap_irq_gpio             /* 5:  PLIC IRQ 5 (GPIO wake: DIO11/BOOT) */
    j       .Ltrap_irq_usb              /* 6:  PLIC IRQ 6 (USB_DEVICE RX wake) */
    j       .Ltrap_irq_nop              /* 7:  reserved (CLINT MTIMECMP) */
    .rept   24
    j       .Ltrap_irq_nop              /* 8..31: unused */
    .endr
.option pop

.Ltrap_exc_halt:
    /* F-STAB-003: record the trap in .noinit RAM and reboot instead of hanging. */
    .option push
    .option norelax
    la      t0, g_fault_marker
    sw      zero, 0(t0)                 /* invalidate any older record */
    csrr    t1, mepc
    sw      t1, 4(t0)
    csrr    t1, mcause
    sw      t1, 8(t0)
    csrr    t1, mtval
    sw      t1, 12(t0)
    fence   w,w
    li      t1, 0x46554C54              /* publish the completed record */
    sw      t1, 0(t0)
    fence   iorw,iorw
    la      t0, hal_reboot
    .option pop
    jr      t0

.Ltrap_irq_nop:
    mret

.Ltrap_irq_ble:
    /* Save all caller-saved registers (RV32I ABI) for IRQ 1 (BLE MAC) */
    addi    sp, sp, -64
    sw      t0, 0(sp)
    sw      t1, 4(sp)
    sw      ra, 8(sp)
    sw      t2, 12(sp)
    sw      t3, 16(sp)
    sw      t4, 20(sp)
    sw      t5, 24(sp)
    sw      t6, 28(sp)
    sw      a0, 32(sp)
    sw      a1, 36(sp)
    sw      a2, 40(sp)
    sw      a3, 44(sp)
    sw      a4, 48(sp)
    sw      a5, 52(sp)
    sw      a6, 56(sp)
    sw      a7, 60(sp)

    la      t0, c6_ble_mac_isr
    beqz    t0, .Ltrap_irq_ret
    jalr    t0

.Ltrap_irq_ret:
    lw      ra, 8(sp)
    lw      t2, 12(sp)
    lw      t3, 16(sp)
    lw      t4, 20(sp)
    lw      t5, 24(sp)
    lw      t6, 28(sp)
    lw      a0, 32(sp)
    lw      a1, 36(sp)
    lw      a2, 40(sp)
    lw      a3, 44(sp)
    lw      a4, 48(sp)
    lw      a5, 52(sp)
    lw      a6, 56(sp)
    lw      a7, 60(sp)
    lw      t0, 0(sp)
    lw      t1, 4(sp)
    addi    sp, sp, 64
    mret

.Ltrap_irq_systimer:
    addi    sp, sp, -16
    sw      t0, 0(sp)
    sw      t1, 4(sp)
    li      t0, 0x6000A000              /* SYSTIMER_BASE */
    li      t1, 1
    sw      t1, 0x6C(t0)                /* INT_CLR = TARGET0 */
    sw      zero, 0x64(t0)              /* INT_ENA = 0 */
    lw      t0, 0(sp)
    lw      t1, 4(sp)
    addi    sp, sp, 16
    mret

.Ltrap_irq_gpio:
    addi    sp, sp, -16
    sw      t0, 0(sp)
    sw      t1, 4(sp)
    sw      t2, 8(sp)
    sw      t3, 12(sp)
    li      t0, 0x60091000              /* GPIO_BASE */
    lw      t2, 0x44(t0)                /* GPIO_STATUS (latch wake pin mask before W1TC) */
    la      t1, g_rv_gpio_wake_mask
    lw      t3, 0(t1)
    or      t3, t3, t2
    sw      t3, 0(t1)
    li      t1, -1
    sw      t1, 0x4C(t0)                /* GPIO_STATUS_W1TC = clear all pending GPIO IRQs */
    la      t1, g_board_desc
    beqz    t1, 2f
    lbu     t2, BDESC_RADIO_DIO_IRQ(t1)
    li      t3, 31
    bgeu    t2, t3, 1f
    slli    t2, t2, 2
    add     t2, t2, t0
    sw      zero, 0x74(t2)              /* GPIO_PIN[dio] disable INT */
1:  lbu     t2, BDESC_BTN_PIN(t1)
    bgeu    t2, t3, 2f
    slli    t2, t2, 2
    add     t2, t2, t0
    sw      zero, 0x74(t2)              /* GPIO_PIN[btn] disable INT */
2:  lw      t3, 12(sp)
    lw      t2, 8(sp)
    lw      t1, 4(sp)
    lw      t0, 0(sp)
    addi    sp, sp, 16
    mret

.Ltrap_irq_usb:
    addi    sp, sp, -16
    sw      t0, 0(sp)
    sw      t1, 4(sp)
    li      t0, 0x6000F000              /* USB_DEVICE_BASE */
    sw      zero, 0x10(t0)              /* INT_ENA = 0 */
    li      t1, (1 << 2)
    sw      t1, 0x14(t0)                /* INT_CLR = SERIAL_OUT_RECV_PKT */
    lw      t0, 0(sp)
    lw      t1, 4(sp)
    addi    sp, sp, 16
    mret
.size _trap_vector, .-_trap_vector

.section .bss.rv_irq, "aw", @nobits
.balign 4
.globl g_rv_gpio_wake_mask
g_rv_gpio_wake_mask:
    .space 4

.section .init, "ax", @progbits
.balign 4
.globl _start
.type _start, @function
_start:
    /* Mask global MIE during boot; enable mie CSR bits for PLIC IRQs 1,2,5,6 + MEIE(11) */
    csrw    mstatus, zero
    li      t0, ((1 << 1) | (1 << 2) | (1 << 5) | (1 << 6) | (1 << 11))
    csrw    mie, t0

    /* Initialize global pointer (norelax prevents relaxing la gp relative to gp) */
.option push
.option norelax
    la      gp, __global_pointer$
.option pop

    /* Set 16-byte aligned stack pointer at top of HP SRAM */
    la      sp, _stack_top
    andi    sp, sp, -16

    /* Install machine trap vector in Vectored mode (bit0 = 1, required by ESP32-C6 PLIC) */
    la      t0, _trap_vector
    ori     t0, t0, 1
    csrw    mtvec, t0

    /* Clear .bss section (_bss_start .. _bss_end) */
    la      t0, _bss_start
    la      t1, _bss_end
.Lbss_zero_loop:
    bgeu    t0, t1, .Lbss_zero_done
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       .Lbss_zero_loop
.Lbss_zero_done:

    /* Disable ESP32-C6 APM access path filters so DMA masters (Wi-Fi MAC, GDMA) can access HP SRAM */
    li      t0, 0x600990C4                  /* HP_APM_FUNC_CTRL */
    sw      zero, 0(t0)
    li      t0, 0x600998C4                  /* LP_APM0_FUNC_CTRL */
    sw      zero, 0(t0)
    li      t0, 0x600B38C4                  /* LP_APM_FUNC_CTRL */
    sw      zero, 0(t0)

    /* Disable all ESP32-C6 watchdogs (LP_WDT, SWD, TIMG0, TIMG1) */
    call    hal_wdt_disable

    /* Start SYSTIMER unit0 (16 MHz monotonic clock) */
    call    hal_systimer_init

    /* Enable WFI CPU clock-gating & configure SYSTIMER/GPIO wakeup IRQs */
    la      t0, hal_cpu_power_init
    beqz    t0, 1f
    jalr    ra, t0, 0
1:

    /* Board-specific peripheral bring-up (GPIO, SPI2, USB Serial/JTAG) */
    call    board_init

    /* Enter MeshCore role application (repeater or companion) */
    call    app_main

    /* Safety halt if app_main ever returns */
.Lhalt_loop:
    wfi
    j       .Lhalt_loop
.size _start, .-_start
