/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 Watchdogs, SYSTIMER & Reboot
 * Peripherals (verified against ESP32-C6 SVD / esp32c6 PAC):
 *   LP_WDT   = 0x600B1C00 (WDTCONFIG0=0x00, WDTWPROTECT=0x18, SWD_CONF=0x1C, SWD_WPROTECT=0x20)
 *   TIMG0    = 0x60008000 (WDTCONFIG0=0x48, WDTWPROTECT=0x64)
 *   TIMG1    = 0x60009000 (WDTCONFIG0=0x48, WDTWPROTECT=0x64)
 *   SYSTIMER = 0x6000A000 (16 MHz; CONF=0x00, UNIT0_OP=0x04, HI=0x40, LO=0x44)
 *   PCR      = 0x60096000 (SYSTIMER_CONF=0x54)
 *   LP_AON   = 0x600B1000 (SYS_CFG=0x34, bit31 = HPSYS_SW_RESET)
 * ============================================================================ */

.include "board_desc_consts.inc"

.equ LP_WDT_BASE,               0x600B1C00
.equ LP_WDT_CONFIG0,            0x00
.equ LP_WDT_WPROTECT,           0x18
.equ LP_WDT_SWD_CONF,           0x1C
.equ LP_WDT_SWD_WPROTECT,       0x20

.equ TIMG0_BASE,                0x60008000
.equ TIMG1_BASE,                0x60009000
.equ TIMG_WDT_CONFIG0,          0x48
.equ TIMG_WDT_CONFIG1,          0x4C
.equ TIMG_WDT_CONFIG2,          0x50
.equ TIMG_WDT_FEED,             0x60
.equ TIMG_WDT_WPROTECT,         0x64

.equ WDT_WKEY,                  0x50D83AA1

.weak g_esp_sim_flash_ptr
.weak g_c6_ble_up
.weak g_c6_wifi_up
.weak g_board_desc
.weak g_rv_gpio_wake_mask

.equ PCR_BASE,                  0x60096000
.equ PCR_TIMG0_WDT_CLK_CONF,    0x20
.equ PCR_SYSTIMER_CONF,         0x54
.equ PCR_INTMTX_CONF,           0x90
.equ PCR_SYSCLK_CONF,           0x110
.equ PCR_CPU_WAITI_CONF,        0x114
.equ PCR_CPU_FREQ_CONF,         0x118
.equ PCR_AHB_FREQ_CONF,         0x11C

.equ SYSTIMER_BASE,             0x6000A000
.equ SYSTIMER_CONF,             0x00
.equ SYSTIMER_UNIT0_OP,         0x04
.equ SYSTIMER_TRGT0_HI,         0x1C
.equ SYSTIMER_TRGT0_LO,         0x20
.equ SYSTIMER_TARGET0_CONF,     0x34
.equ SYSTIMER_UNIT0_HI,         0x40
.equ SYSTIMER_UNIT0_LO,         0x44
.equ SYSTIMER_COMP0_LOAD,       0x50
.equ SYSTIMER_INT_ENA,          0x64
.equ SYSTIMER_INT_CLR,          0x6C

.equ INTMTX_BASE,               0x60010000
.equ INTMTX_GPIO_MAP,           0x78    /* source 30 (GPIO) -> CPU IRQ 5 */
.equ INTMTX_USB_MAP,            0xC0    /* source 48 (USB_DEVICE) -> CPU IRQ 6 */
.equ INTMTX_SYSTIMER_T0_MAP,    0xE4    /* source 57 (SYSTIMER_TARGET0) -> CPU IRQ 2 */

.equ PLIC_MX_BASE,              0x20001000
.equ PLIC_ENABLE,               0x00
.equ PLIC_TYPE,                 0x04
.equ PLIC_PRI2,                 0x18    /* CPU IRQ 2 (SYSTIMER_TARGET0) */
.equ PLIC_PRI5,                 0x24    /* CPU IRQ 5 (GPIO — IRQ 3/4 are reserved!) */
.equ PLIC_PRI6,                 0x28    /* CPU IRQ 6 (USB_DEVICE) */
.equ PLIC_THRESH,               0x90
.equ PLIC_WAKE_MASK,            ((1 << 2) | (1 << 5) | (1 << 6))

.equ GPIO_BASE,                 0x60091000
.equ GPIO_IN,                   0x3C
.equ GPIO_STATUS_W1TC,          0x4C
.equ GPIO_PIN_BASE,             0x74

.equ USB_JTAG_BASE_WDT,         0x6000F000
.equ USB_EP1_CONF_WDT,          0x04
.equ USB_INT_ENA_WDT,           0x10
.equ USB_INT_CLR_WDT,           0x14

.equ LP_AON_BASE,               0x600B1000
.equ LP_AON_SYS_CFG,            0x34

/* ----------------------------------------------------------------------------
 * void hal_wdt_disable()
 *   Disables LP_WDT, LP SWD (super watchdog), TIMG0_WDT, and TIMG1_WDT.
 * ---------------------------------------------------------------------------- */
.section .text.hal_wdt_disable, "ax", @progbits
.balign 4
.globl hal_wdt_disable
.type hal_wdt_disable, @function
hal_wdt_disable:
    li      t1, WDT_WKEY

    /* Disable LP_WDT */
    li      t0, LP_WDT_BASE
    sw      t1, LP_WDT_WPROTECT(t0)
    sw      zero, LP_WDT_CONFIG0(t0)
    sw      zero, LP_WDT_WPROTECT(t0)

    /* Disable Super Watchdog (SWD): set SWD_AUTO_FEED_EN (bit18) | SWD_DISABLE (bit30) */
    sw      t1, LP_WDT_SWD_WPROTECT(t0)
    lw      t2, LP_WDT_SWD_CONF(t0)
    li      t3, ((1 << 18) | (1 << 30))
    or      t2, t2, t3
    sw      t2, LP_WDT_SWD_CONF(t0)
    sw      zero, LP_WDT_SWD_WPROTECT(t0)

    /* Disable TIMG0 WDT */
    li      t0, TIMG0_BASE
    sw      t1, TIMG_WDT_WPROTECT(t0)
    sw      zero, TIMG_WDT_CONFIG0(t0)
    sw      zero, TIMG_WDT_WPROTECT(t0)

    /* Disable TIMG1 WDT */
    li      t0, TIMG1_BASE
    sw      t1, TIMG_WDT_WPROTECT(t0)
    sw      zero, TIMG_WDT_CONFIG0(t0)
    sw      zero, TIMG_WDT_WPROTECT(t0)

    ret
.size hal_wdt_disable, .-hal_wdt_disable

/* ----------------------------------------------------------------------------
 * void hal_wdt_arm_20s(void) / void hal_wdt_feed(void)
 *   Arms ESP32-C6 TIMG0 WDT for 20s system-reset safety net on 40 MHz XTAL
 *   (prescaler = 20000 -> 2 kHz, stage0 = 40000 ticks = 20s).
 *   No-op under QEMU simulation (g_esp_sim_flash_ptr != 0).
 * ---------------------------------------------------------------------------- */
.section .text.hal_wdt_arm_20s, "ax", @progbits
.balign 4
.globl hal_wdt_arm_20s
.type hal_wdt_arm_20s, @function
hal_wdt_arm_20s:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lwa_ret
1:
    /* Select 40 MHz XTAL clock for TIMG0 WDT (CLK_EN=bit22, CLK_SEL=0) */
    li      t0, PCR_BASE
    li      t1, (1 << 22)
    sw      t1, PCR_TIMG0_WDT_CLK_CONF(t0)

    li      t0, TIMG0_BASE
    li      t1, WDT_WKEY
    sw      t1, TIMG_WDT_WPROTECT(t0)
    li      t2, 0x4E200001              /* prescaler=20000 (2 kHz) | DIVCNT_RST */
    sw      t2, TIMG_WDT_CONFIG1(t0)
    li      t2, 40000                   /* 20 seconds at 2 kHz */
    sw      t2, TIMG_WDT_CONFIG2(t0)
    li      t2, 0xE05FA000              /* EN | STG0=sys_reset | CONF_UPDATE_EN | RST_LEN=7 | PROCPU */
    sw      t2, TIMG_WDT_CONFIG0(t0)
    li      t2, 1
    sw      t2, TIMG_WDT_FEED(t0)
    sw      zero, TIMG_WDT_WPROTECT(t0)
.Lwa_ret:
    ret
.size hal_wdt_arm_20s, .-hal_wdt_arm_20s

.section .text.hal_wdt_feed, "ax", @progbits
.balign 4
.globl hal_wdt_feed
.type hal_wdt_feed, @function
hal_wdt_feed:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lwf_ret
1:
    li      t0, TIMG0_BASE
    li      t1, WDT_WKEY
    sw      t1, TIMG_WDT_WPROTECT(t0)
    li      t2, 1
    sw      t2, TIMG_WDT_FEED(t0)
    sw      zero, TIMG_WDT_WPROTECT(t0)
.Lwf_ret:
    ret
.size hal_wdt_feed, .-hal_wdt_feed

.section .text.hal_woke_from_low_batt, "ax", @progbits
.balign 4
.globl hal_woke_from_low_batt
.type hal_woke_from_low_batt, @function
hal_woke_from_low_batt:
    li      a0, 0
    ret
.size hal_woke_from_low_batt, .-hal_woke_from_low_batt

/* ----------------------------------------------------------------------------
 * void hal_systimer_init()
 *   Enables SYSTIMER peripheral clock and unit0 counter (16 MHz).
 * ---------------------------------------------------------------------------- */
.section .text.hal_systimer_init, "ax", @progbits
.balign 4
.globl hal_systimer_init
.type hal_systimer_init, @function
hal_systimer_init:
    /* Enable SYSTIMER APB clock in PCR */
    li      t0, PCR_BASE
    lw      t1, PCR_SYSTIMER_CONF(t0)
    ori     t1, t1, 1                   /* SYSTIMER_CLK_EN */
    andi    t1, t1, ~2                  /* clear SYSTIMER_RST_EN */
    sw      t1, PCR_SYSTIMER_CONF(t0)

    /* Enable UNIT0 work + register clock + SYSTIMER_CLK_FO, clear UNIT0 stall */
    li      t0, SYSTIMER_BASE
    lw      t1, SYSTIMER_CONF(t0)
    li      t2, ((1 << 31) | (1 << 30) | 1)
    or      t1, t1, t2
    li      t2, ~(1 << 28)
    and     t1, t1, t2
    sw      t1, SYSTIMER_CONF(t0)
    ret
.size hal_systimer_init, .-hal_systimer_init

/* ----------------------------------------------------------------------------
 * u32 hal_millis()
 *   Reads 52-bit SYSTIMER unit0 (16 MHz), shifts right by 4 (microseconds),
 *   and divides 64-bit microseconds by 1000 to return milliseconds in a0.
 * ---------------------------------------------------------------------------- */
.section .text.hal_millis, "ax", @progbits
.balign 4
.globl hal_millis
.type hal_millis, @function
hal_millis:
    li      t0, SYSTIMER_BASE
    li      t1, (1 << 30)               /* TIMER_UNIT0_UPDATE */
    sw      t1, SYSTIMER_UNIT0_OP(t0)

    /* Wait until bit 29 (TIMER_UNIT0_VALUE_VALID) is set */
    li      t2, (1 << 29)
.Lms_wait:
    lw      t1, SYSTIMER_UNIT0_OP(t0)
    and     t1, t1, t2
    beqz    t1, .Lms_wait

    lw      a5, SYSTIMER_UNIT0_HI(t0)   /* high 20 bits */
    lw      a4, SYSTIMER_UNIT0_LO(t0)   /* low 32 bits */
    li      t3, 0x000FFFFF
    and     a5, a5, t3

    /* Convert 16 MHz ticks to microseconds: (a5:a4) >>= 4 */
    srli    a4, a4, 4
    slli    t3, a5, 28
    or      a4, a4, t3
    srli    a5, a5, 4

    /* Divide 64-bit microseconds (a5:a4) by 1000 -> milliseconds in a0 */
    li      t0, 1000
    beqz    a5, .Lms_fast32

    li      a0, 0                       /* quotient */
    li      a6, 0                       /* remainder */
    li      t6, 64
.Lms_div64:
    srli    t1, a5, 31
    slli    a6, a6, 1
    or      a6, a6, t1
    srli    t2, a4, 31
    slli    a5, a5, 1
    or      a5, a5, t2
    slli    a4, a4, 1
    slli    a0, a0, 1
    bltu    a6, t0, .Lms_div_next
    sub     a6, a6, t0
    ori     a0, a0, 1
.Lms_div_next:
    addi    t6, t6, -1
    bnez    t6, .Lms_div64
    ret

.Lms_fast32:
    divu    a0, a4, t0
    ret
.size hal_millis, .-hal_millis

/* ----------------------------------------------------------------------------
 * void hal_delay_ms(u32 ms)
 *   Busy-waits using hal_millis() for `a0` milliseconds.
 * ---------------------------------------------------------------------------- */
.section .text.hal_delay_ms, "ax", @progbits
.balign 4
.globl hal_delay_ms
.type hal_delay_ms, @function
hal_delay_ms:
    beqz    a0, .Ldly_done
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)

    mv      s0, a0                      /* duration */
    call    hal_millis
    mv      s1, a0                      /* start */
.Ldly_loop:
    call    hal_millis
    sub     t0, a0, s1
    bltu    t0, s0, .Ldly_loop

    lw      ra, 12(sp)
    lw      s0, 8(sp)
    lw      s1, 4(sp)
    addi    sp, sp, 16
.Ldly_done:
    ret
.size hal_delay_ms, .-hal_delay_ms

/* ----------------------------------------------------------------------------
 * void hal_reboot()
 *   Triggers ESP32-C6 HP system software reset via LP_AON.SYS_CFG[31].
 * ---------------------------------------------------------------------------- */
.section .iram.hal_reboot, "ax", @progbits
.balign 4
.globl hal_reboot
.type hal_reboot, @function
hal_reboot:
    li      t0, LP_AON_BASE
    lw      t1, LP_AON_SYS_CFG(t0)
    li      t2, (1 << 31)
    or      t1, t1, t2
    sw      t1, LP_AON_SYS_CFG(t0)
.Lreb_halt:
    j       .Lreb_halt
.size hal_reboot, .-hal_reboot

/* ----------------------------------------------------------------------------
 * void hal_cpu_power_init(void)
 *   Clears CPU_WAIT_MODE_FORCE_ON & CPU_WAITI_DELAY_NUM so WFI gates CPU clk,
 *   routes INTMTX SYSTIMER_TARGET0 (57) -> PLIC IRQ 2 & GPIO (30) -> PLIC IRQ 3,
 *   configures PLIC priorities=1, level type, threshold=0.
 *   Guarded by g_esp_sim_flash_ptr == 0 (QEMU virt safety).
 * ---------------------------------------------------------------------------- */
.section .text.hal_cpu_power_init, "ax", @progbits
.balign 4
.globl hal_cpu_power_init
.type hal_cpu_power_init, @function
hal_cpu_power_init:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lpi_ret
1:  /* Ensure INTMTX clock is enabled, clear CPU_WAIT_MODE_FORCE_ON & WAIT delay */
    li      t0, PCR_BASE
    li      t1, 1
    sw      t1, PCR_INTMTX_CONF(t0)
    lw      t1, PCR_CPU_WAITI_CONF(t0)
    andi    t1, t1, ~0xF8
    sw      t1, PCR_CPU_WAITI_CONF(t0)

    /* Route INTMTX: SYSTIMER_T0 (57)->IRQ2, GPIO (30)->IRQ5, USB_DEVICE (48)->IRQ6 */
    li      t0, INTMTX_BASE
    li      t1, 2
    sw      t1, INTMTX_SYSTIMER_T0_MAP(t0)
    li      t1, 5
    sw      t1, INTMTX_GPIO_MAP(t0)
    li      t1, 6
    sw      t1, INTMTX_USB_MAP(t0)

    /* Configure PLIC IRQ 2, 5, 6 priorities = 1, level-triggered, threshold = 0 */
    li      t0, PLIC_MX_BASE
    li      t1, 1
    sw      t1, PLIC_PRI2(t0)
    sw      t1, PLIC_PRI5(t0)
    sw      t1, PLIC_PRI6(t0)
    lw      t1, PLIC_TYPE(t0)
    andi    t1, t1, ~PLIC_WAKE_MASK
    sw      t1, PLIC_TYPE(t0)
    sw      zero, PLIC_THRESH(t0)
.Lpi_ret:
    ret
.size hal_cpu_power_init, .-hal_cpu_power_init

/* ----------------------------------------------------------------------------
 * void hal_cpu_set_xtal40(void)
 *   Switches CPU & AHB to XTAL 40 MHz when neither BLE nor Wi-Fi is active.
 * ---------------------------------------------------------------------------- */
.section .text.hal_cpu_set_xtal40, "ax", @progbits
.balign 4
.globl hal_cpu_set_xtal40
.type hal_cpu_set_xtal40, @function
hal_cpu_set_xtal40:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lx40_ret
1:  la      t0, g_c6_ble_up
    beqz    t0, 2f
    lw      t0, 0(t0)
    bnez    t0, .Lx40_ret
2:  la      t0, g_c6_wifi_up
    beqz    t0, 3f
    lw      t0, 0(t0)
    bnez    t0, .Lx40_ret
3:  li      t0, PCR_BASE
    lw      t1, PCR_CPU_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    sw      t1, PCR_CPU_FREQ_CONF(t0)
    lw      t1, PCR_AHB_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    sw      t1, PCR_AHB_FREQ_CONF(t0)
    lw      t1, PCR_SYSCLK_CONF(t0)
    li      t2, ~(3 << 16)
    and     t1, t1, t2
    sw      t1, PCR_SYSCLK_CONF(t0)
.Lx40_ret:
    ret
.size hal_cpu_set_xtal40, .-hal_cpu_set_xtal40

/* ----------------------------------------------------------------------------
 * void hal_cpu_set_xtal20(void)
 *   Switches CPU & AHB to XTAL / 2 = 20 MHz when neither BLE nor Wi-Fi is up.
 * ---------------------------------------------------------------------------- */
.section .text.hal_cpu_set_xtal20, "ax", @progbits
.balign 4
.globl hal_cpu_set_xtal20
.type hal_cpu_set_xtal20, @function
hal_cpu_set_xtal20:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lx20_ret
1:  la      t0, g_c6_ble_up
    beqz    t0, 2f
    lw      t0, 0(t0)
    bnez    t0, .Lx20_ret
2:  la      t0, g_c6_wifi_up
    beqz    t0, 3f
    lw      t0, 0(t0)
    bnez    t0, .Lx20_ret
3:  li      t0, PCR_BASE
    lw      t1, PCR_SYSCLK_CONF(t0)
    li      t2, ~(3 << 16)
    and     t1, t1, t2
    sw      t1, PCR_SYSCLK_CONF(t0)
    lw      t1, PCR_CPU_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    ori     t1, t1, 1                   /* CPU_LS_DIV_NUM = 1 -> 20 MHz */
    sw      t1, PCR_CPU_FREQ_CONF(t0)
    lw      t1, PCR_AHB_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    ori     t1, t1, 1                   /* AHB_LS_DIV_NUM = 1 -> 20 MHz */
    sw      t1, PCR_AHB_FREQ_CONF(t0)
.Lx20_ret:
    ret
.size hal_cpu_set_xtal20, .-hal_cpu_set_xtal20

/* ----------------------------------------------------------------------------
 * void hal_cpu_set_pll160(void)
 *   Restores CPU & AHB to SPLL 160 MHz.
 * ---------------------------------------------------------------------------- */
.section .text.hal_cpu_set_pll160, "ax", @progbits
.balign 4
.globl hal_cpu_set_pll160
.type hal_cpu_set_pll160, @function
hal_cpu_set_pll160:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lp160_ret
1:  li      t0, PCR_BASE
    lw      t1, PCR_CPU_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    sw      t1, PCR_CPU_FREQ_CONF(t0)
    lw      t1, PCR_AHB_FREQ_CONF(t0)
    andi    t1, t1, ~0xFF
    sw      t1, PCR_AHB_FREQ_CONF(t0)
    lw      t1, PCR_SYSCLK_CONF(t0)
    li      t2, ~(3 << 16)
    and     t1, t1, t2
    li      t2, (1 << 16)               /* SOC_CLK_SEL = 1 (SPLL) */
    or      t1, t1, t2
    sw      t1, PCR_SYSCLK_CONF(t0)
.Lp160_ret:
    ret
.size hal_cpu_set_pll160, .-hal_cpu_set_pll160

/* ----------------------------------------------------------------------------
 * u32 hal_idle_sleep_ms(u32 ms) -> u32 slept_ms
 *   Sleeps CPU via WFI up to ms (clamped <= 2000), waking instantaneously on:
 *     - SYSTIMER COMP0 timeout (PLIC IRQ 2)
 *     - LR2021 DIO11 HIGH on GPIO1 or BOOT BTN LOW on GPIO9 (PLIC IRQ 3)
 *     - Native BLE MAC IRQ 1 (when BLE is running)
 *   Guarded by g_esp_sim_flash_ptr == 0 (returns 0 immediately under QEMU).
 * ---------------------------------------------------------------------------- */
.section .text.hal_idle_sleep_ms, "ax", @progbits
.balign 4
.globl hal_idle_yield_ms
.type hal_idle_yield_ms, @function
hal_idle_yield_ms:
.globl hal_idle_sleep_ms
.type hal_idle_sleep_ms, @function
hal_idle_sleep_ms:
    beqz    a0, .Lslp_zero
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lslp_zero
1:  /* Immediate wake checks before arming IRQs: DIO==1, BTN==0, or USB RX avail */
    la      t3, g_board_desc
    li      t4, 0xFF
    li      t5, 0xFF
    beqz    t3, 11f
    lbu     t4, BDESC_RADIO_DIO_IRQ(t3)
    lbu     t5, BDESC_BTN_PIN(t3)
11: li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    li      t6, 31
    bgeu    t4, t6, 12f
    srl     t2, t1, t4
    andi    t2, t2, 1
    bnez    t2, .Lslp_zero
12: bgeu    t5, t6, 13f
    srl     t2, t1, t5
    andi    t2, t2, 1
    beqz    t2, .Lslp_zero
13: li      t0, USB_JTAG_BASE_WDT
    lw      t1, USB_EP1_CONF_WDT(t0)
    andi    t1, t1, (1 << 2)
    bnez    t1, .Lslp_zero

    addi    sp, sp, -48
    sw      ra, 44(sp)
    sw      s0, 40(sp)
    sw      s1, 36(sp)
    sw      s2, 32(sp)
    sw      s3, 28(sp)
    sw      s4, 24(sp)
    mv      s3, t4                      /* s3 = dio_pin */
    mv      s4, t5                      /* s4 = btn_pin */

    li      t0, 2000
    bleu    a0, t0, 2f
    mv      a0, t0
2:  mv      s0, a0                      /* clamped ms */

    call    hal_millis
    mv      s1, a0                      /* t0_ms */

    /* Save mstatus.MIE and briefly mask while arming wake sources */
    csrr    s2, mstatus
    csrci   mstatus, 8

    /* Read 52-bit SYSTIMER UNIT0 (16 MHz) */
    li      t0, SYSTIMER_BASE
    li      t1, (1 << 30)
    sw      t1, SYSTIMER_UNIT0_OP(t0)
    li      t2, (1 << 29)
3:  lw      t1, SYSTIMER_UNIT0_OP(t0)
    and     t1, t1, t2
    beqz    t1, 3b
    lw      t3, SYSTIMER_UNIT0_HI(t0)
    lw      t4, SYSTIMER_UNIT0_LO(t0)
    li      t5, 0x000FFFFF
    and     t3, t3, t5

    /* Disable TARGET0_WORK_EN before reloading TRGT0, then re-enable & arm INT_ENA */
    lw      t2, SYSTIMER_CONF(t0)
    li      t6, ~(1 << 24)
    and     t2, t2, t6
    sw      t2, SYSTIMER_CONF(t0)

    /* Add s0 * 16000 (64-bit) -> TRGT0_HI:TRGT0_LO */
    li      t6, 16000
    mul     t6, s0, t6
    add     t1, t4, t6
    sltu    t2, t1, t4
    add     t3, t3, t2
    and     t3, t3, t5
    sw      t3, SYSTIMER_TRGT0_HI(t0)
    sw      t1, SYSTIMER_TRGT0_LO(t0)
    sw      zero, SYSTIMER_TARGET0_CONF(t0)
    li      t1, 1
    sw      t1, SYSTIMER_COMP0_LOAD(t0)
    lw      t2, SYSTIMER_CONF(t0)
    li      t3, (1 << 24)               /* TARGET0_WORK_EN */
    or      t2, t2, t3
    sw      t2, SYSTIMER_CONF(t0)
    sw      t1, SYSTIMER_INT_CLR(t0)
    sw      t1, SYSTIMER_INT_ENA(t0)

    /* Arm DIO (high level) & BTN (low level) GPIO wakeups from g_board_desc */
    li      t0, GPIO_BASE
    li      t1, -1
    sw      t1, GPIO_STATUS_W1TC(t0)
    li      t6, 31
    bgeu    s3, t6, 21f
    slli    t2, s3, 2
    add     t2, t2, t0
    li      t1, ((5 << 7) | (1 << 13))
    sw      t1, GPIO_PIN_BASE(t2)
21: bgeu    s4, t6, 22f
    slli    t2, s4, 2
    add     t2, t2, t0
    li      t1, ((4 << 7) | (1 << 13))
    sw      t1, GPIO_PIN_BASE(t2)
22:
    /* Arm USB_DEVICE RX wakeup (SERIAL_OUT_RECV_PKT_INT = bit 2) */
    li      t0, USB_JTAG_BASE_WDT
    li      t1, (1 << 2)
    sw      t1, USB_INT_CLR_WDT(t0)
    sw      t1, USB_INT_ENA_WDT(t0)

    /* Final race check: bail before WFI if DIO/BTN/USB just triggered */
    li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    li      t6, 31
    bgeu    s3, t6, 23f
    srl     t2, t1, s3
    andi    t2, t2, 1
    bnez    t2, .Lslp_cleanup
23: bgeu    s4, t6, 24f
    srl     t2, t1, s4
    andi    t2, t2, 1
    beqz    t2, .Lslp_cleanup
24: li      t0, USB_JTAG_BASE_WDT
    lw      t1, USB_EP1_CONF_WDT(t0)
    andi    t1, t1, (1 << 2)
    bnez    t1, .Lslp_cleanup

    /* Enable PLIC bits 2, 5, 6 (RMW!) and sleep in WFI */
    li      t0, PLIC_MX_BASE
    lw      t1, PLIC_ENABLE(t0)
    ori     t1, t1, PLIC_WAKE_MASK
    sw      t1, PLIC_ENABLE(t0)
    fence

    csrsi   mstatus, 8
    wfi

.Lslp_cleanup:
    csrci   mstatus, 8
    /* Disable PLIC bits 2, 5, 6 (RMW!) */
    li      t0, PLIC_MX_BASE
    lw      t1, PLIC_ENABLE(t0)
    andi    t1, t1, ~PLIC_WAKE_MASK
    sw      t1, PLIC_ENABLE(t0)

    /* Clear USB_DEVICE RX IRQ enable */
    li      t0, USB_JTAG_BASE_WDT
    sw      zero, USB_INT_ENA_WDT(t0)
    li      t1, (1 << 2)
    sw      t1, USB_INT_CLR_WDT(t0)

    /* Clear SYSTIMER INT_ENA & INT_CLR */
    li      t0, SYSTIMER_BASE
    sw      zero, SYSTIMER_INT_ENA(t0)
    li      t1, 1
    sw      t1, SYSTIMER_INT_CLR(t0)

    /* Clear GPIO wakeups */
    li      t0, GPIO_BASE
    li      t6, 31
    bgeu    s3, t6, 31f
    slli    t2, s3, 2
    add     t2, t2, t0
    sw      zero, GPIO_PIN_BASE(t2)
31: bgeu    s4, t6, 32f
    slli    t2, s4, 2
    add     t2, t2, t0
    sw      zero, GPIO_PIN_BASE(t2)
32: li      t1, -1
    sw      t1, GPIO_STATUS_W1TC(t0)

    /* Restore original mstatus.MIE state (preserves BLE IRQ 1!) */
    andi    t0, s2, 8
    beqz    t0, 4f
    csrsi   mstatus, 8
4:  call    hal_millis
    sub     a0, a0, s1

    lw      s4, 24(sp)
    lw      s3, 28(sp)
    lw      s2, 32(sp)
    lw      s1, 36(sp)
    lw      s0, 40(sp)
    lw      ra, 44(sp)
    addi    sp, sp, 48
    ret
.Lslp_zero:
    li      a0, 0
    ret
.size hal_idle_sleep_ms, .-hal_idle_sleep_ms

/* ----------------------------------------------------------------------------
 * void hal_power_off(void)
 *   Disables watchdogs, LED, and all wake sources except GPIO9 (BOOT button),
 *   waits for GPIO9 release, enters quiet WFI power-off state, and on the next
 *   GPIO9 press waits for release (avoiding ROM download strapping!) and reboots.
 *   No-op under QEMU simulation (g_esp_sim_flash_ptr != 0).
 * ---------------------------------------------------------------------------- */
.section .text.hal_power_off, "ax", @progbits
.balign 4
.globl hal_power_off
.type hal_power_off, @function
hal_power_off:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lrpo_ret
1:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)

    call    hal_wdt_disable
    li      a0, 0
    call    hal_led_set

    la      t0, g_board_desc
    lbu     s1, BDESC_BTN_PIN(t0)       /* s1 = btn_pin */
    lbu     s2, BDESC_RADIO_DIO_IRQ(t0) /* s2 = dio_pin */

    /* Wait until BTN is released (HIGH), bounded to 5s, + 80ms debounce */
    li      s0, 500
2:  li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s1
    andi    t1, t1, 1
    bnez    t1, 3f
    li      a0, 10
    call    hal_delay_ms
    addi    s0, s0, -1
    bnez    s0, 2b
3:  li      a0, 80
    call    hal_delay_ms

    /* Mask IRQs and disable SYSTIMER, USB, DIO wake sources */
    csrci   mstatus, 8
    li      t0, SYSTIMER_BASE
    sw      zero, SYSTIMER_INT_ENA(t0)
    li      t1, 1
    sw      t1, SYSTIMER_INT_CLR(t0)
    li      t0, USB_JTAG_BASE_WDT
    sw      zero, USB_INT_ENA_WDT(t0)
    li      t1, (1 << 2)
    sw      t1, USB_INT_CLR_WDT(t0)

    /* Disable DIO IRQ once; then re-arm ONLY BTN inside the WFI loop (#03)
     * so a short press or spurious wake never leaves BTN IRQ permanently masked. */
    li      t0, GPIO_BASE
    slli    t2, s2, 2
    add     t2, t2, t0
    sw      zero, GPIO_PIN_BASE(t2)

    /* Sleep in WFI until BTN is pressed LOW (re-arm on every iteration!) */
4:  csrci   mstatus, 8
    la      t0, g_rv_gpio_wake_mask
    beqz    t0, 40f
    sw      zero, 0(t0)
40: li      t0, GPIO_BASE
    li      t1, -1
    sw      t1, GPIO_STATUS_W1TC(t0)
    slli    t2, s1, 2
    add     t2, t2, t0
    li      t1, ((4 << 7) | (1 << 13))  /* low-level IRQ -> PLIC IRQ 5 */
    sw      t1, GPIO_PIN_BASE(t2)
    li      t0, PLIC_MX_BASE
    li      t1, (1 << 5)
    sw      t1, PLIC_ENABLE(t0)
    fence
    /* Pre-WFI race check (with MIE disabled): catch press before entering WFI */
    li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s1
    andi    t1, t1, 1
    beqz    t1, 42f
    csrsi   mstatus, 8
    wfi
    csrci   mstatus, 8
    /* Accept either latched BTN IRQ (short press already released) or live LOW level */
    la      t0, g_rv_gpio_wake_mask
    beqz    t0, 41f
    lw      t1, 0(t0)
    srl     t1, t1, s1
    andi    t1, t1, 1
    bnez    t1, 42f
41: li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s1
    andi    t1, t1, 1
    bnez    t1, 4b
42: li      t0, GPIO_BASE

    /* Disarm BTN IRQ and wait for BTN release BEFORE reboot (avoids download mode!) */
    slli    t2, s1, 2
    add     t2, t2, t0
    sw      zero, GPIO_PIN_BASE(t2)
    li      t1, -1
    sw      t1, GPIO_STATUS_W1TC(t0)
    li      t0, PLIC_MX_BASE
    sw      zero, PLIC_ENABLE(t0)
5:  li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s1
    andi    t1, t1, 1
    beqz    t1, 5b
    li      a0, 50
    call    hal_delay_ms
    call    hal_reboot

    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
.Lrpo_ret:
    ret
.size hal_power_off, .-hal_power_off

/* ----------------------------------------------------------------------------
 * u32 hal_deep_sleep_sec(u32 secs)
 *   Low-power timed sleep on ESP32-C6: disables WDT/LED, sleeps in quiet WFI
 *   for up to `secs` seconds (waking every 1s via hal_idle_sleep_ms or on
 *   GPIO9 BOOT press). Returns 0 on timer expiry, 1 on GPIO9 press / QEMU.
 * ---------------------------------------------------------------------------- */
.section .text.hal_deep_sleep_sec, "ax", @progbits
.balign 4
.globl hal_deep_sleep_sec
.type hal_deep_sleep_sec, @function
hal_deep_sleep_sec:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Lrds_btn
1:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)

    mv      s0, a0                  /* secs */
    bnez    s0, 2f
    li      s0, 1
2:  li      t0, 21600
    bleu    s0, t0, 3f
    mv      s0, t0
3:  call    hal_wdt_disable
    li      a0, 0
    call    hal_led_set

    la      t0, g_board_desc
    lbu     s2, BDESC_BTN_PIN(t0)   /* s2 = btn_pin */

    /* Wait for BTN release (+80ms debounce) */
    li      s1, 500
4:  li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s2
    andi    t1, t1, 1
    bnez    t1, 5f
    li      a0, 10
    call    hal_delay_ms
    addi    s1, s1, -1
    bnez    s1, 4b
5:  li      a0, 80
    call    hal_delay_ms

    /* Loop in 1s low-power WFI steps until `secs` elapsed or BTN pressed */
.Lrds_loop:
    beqz    s0, .Lrds_timer
    la      t0, g_rv_gpio_wake_mask
    beqz    t0, 50f
    sw      zero, 0(t0)
50: li      a0, 1000
    call    hal_idle_sleep_ms
    la      t0, g_rv_gpio_wake_mask
    beqz    t0, 51f
    lw      t1, 0(t0)
    srl     t1, t1, s2
    andi    t1, t1, 1
    bnez    t1, .Lrds_btn_pop
51: li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s2
    andi    t1, t1, 1
    beqz    t1, .Lrds_btn_pop
    addi    s0, s0, -1
    j       .Lrds_loop

.Lrds_timer:
    li      a0, 0
    j       .Lrds_exit

.Lrds_btn_pop:
    /* Wait for BTN release before returning */
6:  li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, s2
    andi    t1, t1, 1
    beqz    t1, 6b
    li      a0, 50
    call    hal_delay_ms
    li      a0, 1
.Lrds_exit:
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

.Lrds_btn:
    li      a0, 1
    ret
.size hal_deep_sleep_sec, .-hal_deep_sleep_sec
