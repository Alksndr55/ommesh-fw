/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 GPIO, IO_MUX & GPSPI2 Master
 * Pinout for Seeed XIAO ESP32-C6 + Waveshare Core2021-HF (Semtech LR2021):
 *   CLK   = GPIO19 (FSPICLK = signal 63)
 *   MISO  = GPIO20 (FSPIQ   = signal 64)
 *   MOSI  = GPIO18 (FSPID   = signal 65)
 *   CS    = GPIO21 (software-driven active-low output)
 *   DIO11 = GPIO1  (input, pull-down)
 *   RST   = GPIO2  (active-low output)
 *   BUSY  = GPIO0  (input)
 *   LED   = GPIO15 (active-low output)
 *   BOOT  = GPIO9  (input, pull-up)
 * Exports:
 *   hal_gpio_spi2_init()
 *   hal_spi_xfer(const u8 *tx, u8 *rx, u32 len)
 *   hal_radio_reset(u32 level)
 *   hal_radio_busy() -> u32
 *   hal_radio_irq() -> u32
 *   hal_radio_fem_mode(u32 mode)
 *   hal_led_set(u32 on)
 * ============================================================================ */

.include "board_desc_consts.inc"

.equ GPIO_BASE,                 0x60091000
.equ GPIO_OUT_W1TS,             0x08
.equ GPIO_OUT_W1TC,             0x0C
.equ GPIO_ENABLE_W1TS,          0x24
.equ GPIO_ENABLE_W1TC,          0x28
.equ GPIO_IN,                   0x3C
.weak g_esp_sim_flash_ptr
.weak g_board_desc
.equ GPIO_FUNC_IN_SEL_BASE,     0x154
.equ GPIO_FUNC_OUT_SEL_BASE,    0x554

.equ IO_MUX_BASE,               0x60090000
.equ IO_MUX_GPIO_OFF,           0x04

.equ PCR_BASE,                  0x60096000
.equ PCR_SPI2_CONF,             0xC0
.equ PCR_SPI2_CLKM_CONF,        0xC4

.equ SPI2_BASE,                 0x60081000
.equ SPI2_CMD,                  0x00
.equ SPI2_CTRL,                 0x08
.equ SPI2_CLOCK,                0x0C
.equ SPI2_USER,                 0x10
.equ SPI2_MS_DLEN,              0x1C
.equ SPI2_MISC,                 0x20
.equ SPI2_W0,                   0x98
.equ SPI2_SLAVE,                0xE0
.equ SPI2_CLK_GATE,             0xE8

/* ESP32-C6 GPIO matrix signal indices (pins read from g_board_desc) */
.equ SIG_FSPICLK,               63
.equ SIG_FSPIQ,                 64
.equ SIG_FSPID,                 65
.equ SIG_GPIO_OUT,              128

/* IO_MUX pad config bits: MCU_SEL=1 (GPIO func), FUN_DRV=2, FUN_IE=1 */
.equ IOMUX_OUT_VAL,             ((1 << 12) | (2 << 10) | (1 << 9))
.equ IOMUX_IN_VAL,              ((1 << 12) | (1 << 9))
.equ IOMUX_IN_PD_VAL,           ((1 << 12) | (1 << 9) | (1 << 7))
.equ IOMUX_IN_PU_VAL,           ((1 << 12) | (1 << 9) | (1 << 8))

/* ----------------------------------------------------------------------------
 * void hal_gpio_spi2_init()
 *   Configures XIAO ESP32-C6 GPIOs, IO_MUX, GPIO matrix, and GPSPI2 @ 8 MHz.
 * ---------------------------------------------------------------------------- */
.section .text.hal_gpio_spi2_init, "ax", @progbits
.balign 4
.globl hal_gpio_spi2_init
.type hal_gpio_spi2_init, @function
hal_gpio_spi2_init:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)

    /* 1. Enable SPI2 APB clock & reset pulse via PCR */
    li      t0, PCR_BASE
    li      t1, 0x03                    /* CLK_EN | RST_EN */
    sw      t1, PCR_SPI2_CONF(t0)
    li      t1, 0x01                    /* CLK_EN, release reset */
    sw      t1, PCR_SPI2_CONF(t0)
    li      t1, (1 << 22)               /* SPI2_CLKM_EN=1, SEL=0 (XTAL 40 MHz) */
    sw      t1, PCR_SPI2_CLKM_CONF(t0)

    la      s0, g_board_desc
    li      s1, 0                       /* accumulated output enable mask */

    /* 2. Configure radio control, SPI, LED, and BTN pins from g_board_desc */
    lbu     a0, BDESC_RADIO_NSS(s0);    li a1, 1; call hal_gpio_cfg_out
    lbu     a0, BDESC_RADIO_RST(s0);    li a1, 1; call hal_gpio_cfg_out
    lbu     a0, BDESC_RADIO_BUSY(s0);   li a1, 0; call hal_gpio_cfg_in
    lbu     a0, BDESC_RADIO_MISO(s0);   li a1, 0; call hal_gpio_cfg_in
    lbu     a0, BDESC_RADIO_DIO_IRQ(s0);li a1, 1; call hal_gpio_cfg_in
    lbu     a0, BDESC_BTN_PIN(s0);      li a1, 3; call hal_gpio_cfg_in
    lbu     a0, BDESC_LED_PIN(s0)
    lw      a1, BDESC_HW_CAPS(s0)
    srli    a1, a1, 11                  /* bit 11 = HW_CAP_LED_ACT_LOW (idle OFF level) */
    andi    a1, a1, 1
    call    hal_gpio_cfg_out

    /* 3. Route SPI2 CLK, MOSI outputs and MISO input via IO_MUX + GPIO matrix */
    li      t0, IO_MUX_BASE + IO_MUX_GPIO_OFF
    li      t1, GPIO_BASE + GPIO_FUNC_OUT_SEL_BASE
    li      t2, IOMUX_OUT_VAL

    lbu     t3, BDESC_RADIO_SCK(s0)
    slli    t4, t3, 2
    add     t5, t0, t4; sw t2, 0(t5)
    add     t5, t1, t4; li t6, SIG_FSPICLK; sw t6, 0(t5)
    li      t5, 1; sll t5, t5, t3; or s1, s1, t5

    lbu     t3, BDESC_RADIO_MOSI(s0)
    slli    t4, t3, 2
    add     t5, t0, t4; sw t2, 0(t5)
    add     t5, t1, t4; li t6, SIG_FSPID; sw t6, 0(t5)
    li      t5, 1; sll t5, t5, t3; or s1, s1, t5

    li      t0, GPIO_BASE
    sw      s1, GPIO_ENABLE_W1TS(t0)

    lbu     t3, BDESC_RADIO_MISO(s0)
    ori     t3, t3, (1 << 7)
    sw      t3, (GPIO_FUNC_IN_SEL_BASE + SIG_FSPIQ * 4)(t0)

    /* 4. Configure GPSPI2 master (Mode 0, 8 MHz = 40 MHz / 5, full duplex) */
    li      t0, SPI2_BASE
    li      t1, 0x03                    /* CLK_EN | MST_CLK_ACTIVE, XTAL source */
    sw      t1, SPI2_CLK_GATE(t0)
    sw      zero, SPI2_SLAVE(t0)        /* Master mode */
    sw      zero, SPI2_CTRL(t0)         /* MSB-first, 1-line SPI */
    li      t1, 0x00004044              /* PRE=0, N=4, H=1, L=4 -> 40/5 = 8 MHz */
    sw      t1, SPI2_CLOCK(t0)
    li      t1, 0x3F                    /* Disable HW CS0..CS5, CPOL=0 */
    sw      t1, SPI2_MISC(t0)
    li      t1, ((1 << 28) | (1 << 27) | (1 << 0)) /* USR_MISO | USR_MOSI | DOUTDIN */
    sw      t1, SPI2_USER(t0)

    /* Synchronize config into SPI clock domain */
    li      t1, (1 << 23)               /* SPI_UPDATE */
    sw      t1, SPI2_CMD(t0)
.Lspi_init_upd:
    lw      t2, SPI2_CMD(t0)
    and     t2, t2, t1
    bnez    t2, .Lspi_init_upd

    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.size hal_gpio_spi2_init, .-hal_gpio_spi2_init

/* ----------------------------------------------------------------------------
 * void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len)
 *   a0 = tx (nullable -> sends 0x00), a1 = rx (nullable), a2 = len
 *   Asserts CS (GPIO21) low, transfers in 64-byte GPSPI2 chunks, releases CS.
 * ---------------------------------------------------------------------------- */
.section .text.hal_spi_xfer, "ax", @progbits
.balign 4
.globl hal_spi_xfer
.type hal_spi_xfer, @function
hal_spi_xfer:
    beqz    a2, .Lxfer_ret

    la      t0, g_board_desc
    lbu     t2, BDESC_RADIO_NSS(t0)
    li      t1, 1
    sll     t1, t1, t2
    li      t0, GPIO_BASE
    sw      t1, GPIO_OUT_W1TC(t0)       /* CS LOW */

    li      t2, SPI2_BASE
.Lxfer_chunk_loop:
    beqz    a2, .Lxfer_done
    mv      t3, a2
    li      t4, 64
    bleu    t3, t4, .Lxfer_len_set
    mv      t3, t4                      /* t3 = chunk (1..64) */
.Lxfer_len_set:

    /* Load up to chunk bytes into SPI2.W0..W15 */
    li      t4, 0                       /* byte offset */
    addi    t5, t2, SPI2_W0
.Lxfer_pack_word:
    bgeu    t4, t3, .Lxfer_start
    li      t6, 0                       /* 32-bit word */
    li      a3, 0                       /* byte lane 0..3 */
.Lxfer_pack_byte:
    add     a4, t4, a3
    bgeu    a4, t3, .Lxfer_store_word
    beqz    a0, .Lxfer_pack_next
    add     a5, a0, a4
    lbu     a5, 0(a5)
    slli    a6, a3, 3
    sll     a5, a5, a6
    or      t6, t6, a5
.Lxfer_pack_next:
    addi    a3, a3, 1
    li      a5, 4
    bltu    a3, a5, .Lxfer_pack_byte
.Lxfer_store_word:
    sw      t6, 0(t5)
    addi    t5, t5, 4
    addi    t4, t4, 4
    j       .Lxfer_pack_word

.Lxfer_start:
    /* Set bit length = chunk * 8 - 1 */
    slli    t4, t3, 3
    addi    t4, t4, -1
    sw      t4, SPI2_MS_DLEN(t2)

    /* UPDATE then USR */
    li      t4, (1 << 23)
    sw      t4, SPI2_CMD(t2)
.Lxfer_wait_upd:
    lw      t5, SPI2_CMD(t2)
    and     t5, t5, t4
    bnez    t5, .Lxfer_wait_upd

    li      t4, (1 << 24)
    sw      t4, SPI2_CMD(t2)
.Lxfer_wait_usr:
    lw      t5, SPI2_CMD(t2)
    and     t5, t5, t4
    bnez    t5, .Lxfer_wait_usr

    /* Unpack rx bytes if rx != NULL */
    beqz    a1, .Lxfer_advance
    li      t4, 0
    addi    t5, t2, SPI2_W0
.Lxfer_unpack_word:
    bgeu    t4, t3, .Lxfer_advance
    lw      t6, 0(t5)
    li      a3, 0
.Lxfer_unpack_byte:
    add     a4, t4, a3
    bgeu    a4, t3, .Lxfer_unpack_next_w
    add     a5, a1, a4
    sb      t6, 0(a5)
    srli    t6, t6, 8
    addi    a3, a3, 1
    li      a5, 4
    bltu    a3, a5, .Lxfer_unpack_byte
.Lxfer_unpack_next_w:
    addi    t5, t5, 4
    addi    t4, t4, 4
    j       .Lxfer_unpack_word

.Lxfer_advance:
    beqz    a0, .Lxfer_adv_rx
    add     a0, a0, t3
.Lxfer_adv_rx:
    beqz    a1, .Lxfer_adv_len
    add     a1, a1, t3
.Lxfer_adv_len:
    sub     a2, a2, t3
    j       .Lxfer_chunk_loop

.Lxfer_done:
    /* FIX #46/#53: explicit SPI completion flush before NSS deassert */
    li      t4, ((1 << 24) | (1 << 23))
.Lxfer_wait_flush:
    lw      t5, SPI2_CMD(t2)
    and     t5, t5, t4
    bnez    t5, .Lxfer_wait_flush
    fence   rw, rw

    sw      t1, GPIO_OUT_W1TS(t0)       /* CS HIGH */
.Lxfer_ret:
    ret
.size hal_spi_xfer, .-hal_spi_xfer

/* ----------------------------------------------------------------------------
 * void hal_radio_reset(u32 level)
 * ---------------------------------------------------------------------------- */
.section .text.hal_radio_reset, "ax", @progbits
.balign 4
.globl hal_radio_reset
.type hal_radio_reset, @function
hal_radio_reset:
    la      t2, g_board_desc
    lbu     t2, BDESC_RADIO_RST(t2)
    li      t1, 1
    sll     t1, t1, t2
    li      t0, GPIO_BASE
    beqz    a0, .Lrst_low
    sw      t1, GPIO_OUT_W1TS(t0)
    ret
.Lrst_low:
    sw      t1, GPIO_OUT_W1TC(t0)
    ret
.size hal_radio_reset, .-hal_radio_reset

/* ----------------------------------------------------------------------------
 * u32 hal_radio_busy() -> 0=ready, 1=busy
 * ---------------------------------------------------------------------------- */
.section .text.hal_radio_busy, "ax", @progbits
.balign 4
.globl hal_radio_busy
.type hal_radio_busy, @function
hal_radio_busy:
    la      t1, g_board_desc
    lbu     t1, BDESC_RADIO_BUSY(t1)
    li      t0, GPIO_BASE
    lw      a0, GPIO_IN(t0)
    srl     a0, a0, t1
    andi    a0, a0, 1
    ret
.size hal_radio_busy, .-hal_radio_busy

/* ----------------------------------------------------------------------------
 * u32 hal_radio_irq() -> 0/1 (DIO IRQ)
 * ---------------------------------------------------------------------------- */
.section .text.hal_radio_irq, "ax", @progbits
.balign 4
.globl hal_radio_irq
.type hal_radio_irq, @function
hal_radio_irq:
    la      t1, g_board_desc
    lbu     t1, BDESC_RADIO_DIO_IRQ(t1)
    li      t0, GPIO_BASE
    lw      a0, GPIO_IN(t0)
    srl     a0, a0, t1
    andi    a0, a0, 1
    ret
.size hal_radio_irq, .-hal_radio_irq

/* ----------------------------------------------------------------------------
 * void hal_radio_fem_mode(u32 mode)
 *   No-op on boards without external FEM.
 * ---------------------------------------------------------------------------- */
.section .text.hal_radio_fem_mode, "ax", @progbits
.balign 4
.globl hal_radio_fem_mode
.type hal_radio_fem_mode, @function
hal_radio_fem_mode:
    ret
.size hal_radio_fem_mode, .-hal_radio_fem_mode

/* ----------------------------------------------------------------------------
 * void hal_led_set(u32 on)
 *   Drives g_board_desc[BDESC_LED_PIN] honoring HW_CAP_LED_ACT_LOW (bit 11).
 * ---------------------------------------------------------------------------- */
.section .text.hal_led_set, "ax", @progbits
.balign 4
.globl hal_led_set
.type hal_led_set, @function
hal_led_set:
    la      t2, g_board_desc
    lbu     t3, BDESC_LED_PIN(t2)
    li      t4, 31
    bgeu    t3, t4, .Lled_ret
    lw      t4, BDESC_HW_CAPS(t2)
    srli    t4, t4, 11                  /* bit 11 = HW_CAP_LED_ACT_LOW */
    snez    a0, a0
    xor     a0, a0, t4
    andi    a0, a0, 1
    li      t0, GPIO_BASE
    li      t1, 1
    sll     t1, t1, t3
    beqz    a0, .Lled_low
    sw      t1, GPIO_OUT_W1TS(t0)
    ret
.Lled_low:
    sw      t1, GPIO_OUT_W1TC(t0)
.Lled_ret:
    ret
.size hal_led_set, .-hal_led_set

/* ----------------------------------------------------------------------------
 * Generic GPIO, Button & Headless Display HAL (P1 uniform contract)
 * ---------------------------------------------------------------------------- */
.section .text.hal_gpio_write, "ax", @progbits
.balign 4
.globl hal_gpio_write
.type hal_gpio_write, @function
hal_gpio_write:
    li      t2, 31
    bgeu    a0, t2, 2f
    li      t0, GPIO_BASE
    li      t1, 1
    sll     t1, t1, a0
    beqz    a1, 1f
    sw      t1, GPIO_OUT_W1TS(t0)
    ret
1:  sw      t1, GPIO_OUT_W1TC(t0)
2:  ret
.size hal_gpio_write, .-hal_gpio_write

.section .text.hal_gpio_read, "ax", @progbits
.balign 4
.globl hal_gpio_read
.type hal_gpio_read, @function
hal_gpio_read:
    li      t2, 31
    bgeu    a0, t2, 1f
    li      t0, GPIO_BASE
    lw      t1, GPIO_IN(t0)
    srl     t1, t1, a0
    andi    a0, t1, 1
    ret
1:  li      a0, 0
    ret
.size hal_gpio_read, .-hal_gpio_read

.section .text.hal_gpio_cfg_out, "ax", @progbits
.balign 4
.globl hal_gpio_cfg_out
.type hal_gpio_cfg_out, @function
hal_gpio_cfg_out:
    li      t2, 31
    bgeu    a0, t2, 2f
    li      t0, GPIO_BASE
    li      t1, 1
    sll     t1, t1, a0
    beqz    a1, 1f
    sw      t1, GPIO_OUT_W1TS(t0)
    j       3f
1:  sw      t1, GPIO_OUT_W1TC(t0)
3:  slli    t3, a0, 2
    li      t4, IO_MUX_BASE + IO_MUX_GPIO_OFF
    add     t4, t4, t3
    li      t2, IOMUX_OUT_VAL
    sw      t2, 0(t4)
    li      t4, GPIO_BASE + GPIO_FUNC_OUT_SEL_BASE
    add     t4, t4, t3
    li      t2, SIG_GPIO_OUT
    sw      t2, 0(t4)
    sw      t1, GPIO_ENABLE_W1TS(t0)
2:  ret
.size hal_gpio_cfg_out, .-hal_gpio_cfg_out

.section .text.hal_gpio_cfg_in, "ax", @progbits
.balign 4
.globl hal_gpio_cfg_in
.type hal_gpio_cfg_in, @function
hal_gpio_cfg_in:
    li      t2, 31
    bgeu    a0, t2, 4f
    li      t2, IOMUX_IN_VAL
    li      t3, 1
    beq     a1, t3, 1f
    li      t3, 3
    beq     a1, t3, 2f
    j       3f
1:  li      t2, IOMUX_IN_PD_VAL
    j       3f
2:  li      t2, IOMUX_IN_PU_VAL
3:  slli    t3, a0, 2
    li      t4, IO_MUX_BASE + IO_MUX_GPIO_OFF
    add     t4, t4, t3
    sw      t2, 0(t4)
    li      t0, GPIO_BASE
    li      t1, 1
    sll     t1, t1, a0
    sw      t1, GPIO_ENABLE_W1TC(t0)
4:  ret
.size hal_gpio_cfg_in, .-hal_gpio_cfg_in

.section .text.hal_btn_read, "ax", @progbits
.balign 4
.globl hal_btn_read
.type hal_btn_read, @function
hal_btn_read:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, 2f
1:  la      t1, g_board_desc
    beqz    t1, 2f
    lbu     t1, BDESC_BTN_PIN(t1)
    li      t2, 31
    bgeu    t1, t2, 2f
    li      t0, GPIO_BASE
    lw      a0, GPIO_IN(t0)
    srl     a0, a0, t1
    andi    a0, a0, 1
    xori    a0, a0, 1
    ret
2:  li      a0, 0
    ret
.size hal_btn_read, .-hal_btn_read

/* Headless display no-op stubs (XIAO ESP32-C6 has no display) */
.section .text.hal_display_stubs, "ax", @progbits
.balign 4
.globl hal_display_init
.type hal_display_init, @function
hal_display_init:
.globl hal_display_blit_1bit
.type hal_display_blit_1bit, @function
hal_display_blit_1bit:
.globl hal_display_off
.type hal_display_off, @function
hal_display_off:
    ret

.balign 4
.globl hal_display_poll
.type hal_display_poll, @function
hal_display_poll:
    li      a0, 0
    ret
.size hal_display_poll, .-hal_display_poll
