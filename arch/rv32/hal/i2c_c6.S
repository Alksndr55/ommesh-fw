/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 Open-Drain Bitbang I2C HAL
 * Reads SDA/SCL GPIO numbers from g_board_desc (BDESC_I2C_SDA / BDESC_I2C_SCL).
 *
 * Exports (unified mc_hal.h contract, 0=ok/ACK, non-zero=err/NACK):
 *   void hal_i2c_init(void)
 *   u32  hal_i2c_probe(u32 addr)
 *   u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len)
 *   u32  hal_i2c_read(u32 addr, u8 *rx, u32 len)
 *   u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl)
 * ============================================================================ */

.include "board_desc_consts.inc"

.weak g_board_desc
.weak g_esp_sim_flash_ptr

.equ RV_IOMUX_BASE,             0x60090000
.equ RV_IOMUX_GPIO_OFF,         0x04
.equ RV_GPIO_BASE,              0x60091000
.equ GPIO_OUT_W1TC,             0x0C
.equ GPIO_ENABLE_W1TS,          0x24
.equ GPIO_ENABLE_W1TC,          0x28
.equ GPIO_IN,                   0x3C
.equ GPIO_PIN_BASE,             0x74
.equ GPIO_FUNC_OUT_BASE,        0x554
.equ SIG_GPIO_OUT,              128
.equ IOMUX_I2C_OD_PU,           ((1 << 12) | (2 << 10) | (1 << 9) | (1 << 8))

/* ----------------------------------------------------------------------------
 * Internal helpers
 *   Register contract for bitbang helpers:
 *     s0 = RV_GPIO_BASE (0x60091000)
 *     s1 = sda_mask (1 << sda_pin)
 *     s2 = scl_mask (1 << scl_pin)
 * ---------------------------------------------------------------------------- */
.section .text._c6_i2c_helpers, "ax", @progbits
.balign 4

/* Load SDA/SCL masks from g_board_desc.
 * Returns: a0 = sda_mask (0 if sim or no bus), a1 = scl_mask, t2 = sda_pin, t3 = scl_pin. */
_c6_i2c_pins:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, .Lpins_chk_bd
    lw      t1, 0(t0)
    bnez    t1, .Lpins_none
.Lpins_chk_bd:
    la      t0, g_board_desc
    beqz    t0, .Lpins_none
    lbu     t2, BDESC_I2C_SDA(t0)
    lbu     t3, BDESC_I2C_SCL(t0)
    li      t1, 31
    bgeu    t2, t1, .Lpins_none
    bgeu    t3, t1, .Lpins_none
    li      t1, 1
    sll     a0, t1, t2
    sll     a1, t1, t3
    ret
.Lpins_none:
    li      a0, 0
    li      a1, 0
    ret

/* ~5 us half-period delay @ 160 MHz (~100 kHz I2C) */
_c6_half:
    li      t0, 240
1:  nop
    addi    t0, t0, -1
    bnez    t0, 1b
    ret

_c6_sda_lo:
    sw      s1, GPIO_OUT_W1TC(s0)
    sw      s1, GPIO_ENABLE_W1TS(s0)
    ret

_c6_sda_hi:
    sw      s1, GPIO_ENABLE_W1TC(s0)
    ret

_c6_scl_lo:
    sw      s2, GPIO_OUT_W1TC(s0)
    sw      s2, GPIO_ENABLE_W1TS(s0)
    ret

_c6_scl_hi:
    sw      s2, GPIO_ENABLE_W1TC(s0)
    li      t0, 5000
1:  lw      t1, GPIO_IN(s0)
    and     t1, t1, s2
    bnez    t1, 2f
    addi    t0, t0, -1
    bnez    t0, 1b
2:  ret

_c6_start:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    _c6_sda_hi
    call    _c6_scl_hi
    call    _c6_half
    call    _c6_sda_lo
    call    _c6_half
    call    _c6_scl_lo
    call    _c6_half
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

_c6_stop:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    _c6_sda_lo
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    call    _c6_sda_hi
    call    _c6_half
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* u32 _c6_tx_byte(u8 b) -> 1=ACK, 0=NACK */
_c6_tx_byte:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s3, 8(sp)
    sw      s4, 4(sp)
    mv      s3, a0
    li      s4, 8
.Ltx_bit:
    andi    t0, s3, 0x80
    beqz    t0, .Ltx_lo
    call    _c6_sda_hi
    j       .Ltx_clk
.Ltx_lo:
    call    _c6_sda_lo
.Ltx_clk:
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    call    _c6_scl_lo
    slli    s3, s3, 1
    addi    s4, s4, -1
    bnez    s4, .Ltx_bit
    /* Sample ACK bit */
    call    _c6_sda_hi
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    lw      t0, GPIO_IN(s0)
    and     t0, t0, s1
    seqz    s3, t0                      /* 1 if SDA==0 (ACK), else 0 */
    call    _c6_scl_lo
    call    _c6_half
    mv      a0, s3
    lw      s4, 4(sp)
    lw      s3, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* u8 _c6_rx_byte(u32 send_ack) -> byte */
_c6_rx_byte:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s3, 8(sp)
    sw      s4, 4(sp)
    sw      s5, 0(sp)
    mv      s3, a0
    li      s4, 0
    li      s5, 8
    call    _c6_sda_hi
.Lrx_bit:
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    lw      t0, GPIO_IN(s0)
    and     t0, t0, s1
    snez    t0, t0
    slli    s4, s4, 1
    or      s4, s4, t0
    call    _c6_scl_lo
    addi    s5, s5, -1
    bnez    s5, .Lrx_bit
    /* Drive ACK or NACK */
    beqz    s3, .Lrx_nack
    call    _c6_sda_lo
    j       .Lrx_ack_clk
.Lrx_nack:
    call    _c6_sda_hi
.Lrx_ack_clk:
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    call    _c6_scl_lo
    call    _c6_sda_hi
    call    _c6_half
    andi    a0, s4, 0xFF
    lw      s5, 0(sp)
    lw      s4, 4(sp)
    lw      s3, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* ----------------------------------------------------------------------------
 * void hal_i2c_init(void)
 *   Configures SDA/SCL pads for open-drain + pull-up and clocks out 9 SCL
 *   pulses if SDA is held LOW by a wedged slave.
 * ---------------------------------------------------------------------------- */
.section .text.hal_i2c_init, "ax", @progbits
.balign 4
.globl hal_i2c_init
.type hal_i2c_init, @function
hal_i2c_init:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)

    call    _c6_i2c_pins
    beqz    a0, .Linit_done
    li      s0, RV_GPIO_BASE
    mv      s1, a0                      /* sda_mask */
    mv      s2, a1                      /* scl_mask */

    /* IO_MUX open-drain + pull-up on SDA (t2) and SCL (t3) */
    li      t0, RV_IOMUX_BASE + RV_IOMUX_GPIO_OFF
    li      t1, IOMUX_I2C_OD_PU
    slli    t4, t2, 2
    add     t5, t0, t4
    sw      t1, 0(t5)
    slli    t4, t3, 2
    add     t5, t0, t4
    sw      t1, 0(t5)

    /* GPIO_FUNC_OUT_SEL = 128 (simple GPIO) */
    li      t0, RV_GPIO_BASE + GPIO_FUNC_OUT_BASE
    li      t1, SIG_GPIO_OUT
    slli    t4, t2, 2
    add     t5, t0, t4
    sw      t1, 0(t5)
    slli    t4, t3, 2
    add     t5, t0, t4
    sw      t1, 0(t5)

    /* GPIO_PINn = 4 (PAD_DRIVER open-drain) */
    li      t0, RV_GPIO_BASE + GPIO_PIN_BASE
    li      t1, 4
    slli    t4, t2, 2
    add     t5, t0, t4
    sw      t1, 0(t5)
    slli    t4, t3, 2
    add     t5, t0, t4
    sw      t1, 0(t5)

    /* Release both lines HIGH (OUT=0, ENABLE=0) */
    or      t0, s1, s2
    sw      t0, GPIO_OUT_W1TC(s0)
    sw      t0, GPIO_ENABLE_W1TC(s0)
    call    _c6_half

    /* Bus recovery: if SDA is LOW, toggle SCL 9 times + STOP */
    lw      t0, GPIO_IN(s0)
    and     t0, t0, s1
    bnez    t0, .Linit_done
    li      s3, 9
.Linit_rec:
    call    _c6_scl_lo
    call    _c6_half
    call    _c6_scl_hi
    call    _c6_half
    addi    s3, s3, -1
    bnez    s3, .Linit_rec
    call    _c6_stop

.Linit_done:
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
.size hal_i2c_init, .-hal_i2c_init

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_probe(u32 addr) -> 0=ACK, 1=NACK
 * ---------------------------------------------------------------------------- */
.section .text.hal_i2c_probe, "ax", @progbits
.balign 4
.globl hal_i2c_probe
.type hal_i2c_probe, @function
hal_i2c_probe:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)

    mv      s3, a0                      /* 7-bit addr */
    call    _c6_i2c_pins
    beqz    a0, .Lpr_nack
    li      s0, RV_GPIO_BASE
    mv      s1, a0
    mv      s2, a1

    call    _c6_start
    slli    a0, s3, 1
    andi    a0, a0, 0xFF
    call    _c6_tx_byte
    seqz    s3, a0                      /* 1(ACK)->0, 0(NACK)->1 */
    call    _c6_stop
    mv      a0, s3
    j       .Lpr_ret
.Lpr_nack:
    li      a0, 1
.Lpr_ret:
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
.size hal_i2c_probe, .-hal_i2c_probe

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write(u32 addr, const u8 *tx, u32 len) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
.section .text.hal_i2c_write, "ax", @progbits
.balign 4
.globl hal_i2c_write
.type hal_i2c_write, @function
hal_i2c_write:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    sw      s4, 8(sp)
    sw      s5, 4(sp)

    mv      s3, a0                      /* addr */
    mv      s4, a1                      /* tx */
    mv      s5, a2                      /* len */
    call    _c6_i2c_pins
    beqz    a0, .Lw_err_nostop
    li      s0, RV_GPIO_BASE
    mv      s1, a0
    mv      s2, a1

    call    _c6_start
    slli    a0, s3, 1
    andi    a0, a0, 0xFF
    call    _c6_tx_byte
    beqz    a0, .Lw_err
.Lw_loop:
    beqz    s5, .Lw_ok
    lbu     a0, 0(s4)
    call    _c6_tx_byte
    beqz    a0, .Lw_err
    addi    s4, s4, 1
    addi    s5, s5, -1
    j       .Lw_loop
.Lw_ok:
    call    _c6_stop
    li      a0, 0
    j       .Lw_ret
.Lw_err:
    call    _c6_stop
.Lw_err_nostop:
    li      a0, 1
.Lw_ret:
    lw      s5, 4(sp)
    lw      s4, 8(sp)
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
.size hal_i2c_write, .-hal_i2c_write

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_read(u32 addr, u8 *rx, u32 len) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
.section .text.hal_i2c_read, "ax", @progbits
.balign 4
.globl hal_i2c_read
.type hal_i2c_read, @function
hal_i2c_read:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    sw      s4, 8(sp)
    sw      s5, 4(sp)

    beqz    a2, .Lr_err_nostop
    mv      s3, a0                      /* addr */
    mv      s4, a1                      /* rx */
    mv      s5, a2                      /* len */
    call    _c6_i2c_pins
    beqz    a0, .Lr_err_nostop
    li      s0, RV_GPIO_BASE
    mv      s1, a0
    mv      s2, a1

    call    _c6_start
    slli    a0, s3, 1
    ori     a0, a0, 1
    andi    a0, a0, 0xFF
    call    _c6_tx_byte
    beqz    a0, .Lr_err
.Lr_loop:
    addi    s5, s5, -1
    snez    a0, s5                      /* ACK if more bytes remain */
    call    _c6_rx_byte
    sb      a0, 0(s4)
    addi    s4, s4, 1
    bnez    s5, .Lr_loop

    call    _c6_stop
    li      a0, 0
    j       .Lr_ret
.Lr_err:
    call    _c6_stop
.Lr_err_nostop:
    li      a0, 1
.Lr_ret:
    lw      s5, 4(sp)
    lw      s4, 8(sp)
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
.size hal_i2c_read, .-hal_i2c_read

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
.section .text.hal_i2c_write_read, "ax", @progbits
.balign 4
.globl hal_i2c_write_read
.type hal_i2c_write_read, @function
hal_i2c_write_read:
    addi    sp, sp, -48
    sw      ra, 44(sp)
    sw      s0, 40(sp)
    sw      s1, 36(sp)
    sw      s2, 32(sp)
    sw      s3, 28(sp)
    sw      s4, 24(sp)
    sw      s5, 20(sp)
    sw      s6, 16(sp)
    sw      s7, 12(sp)

    beqz    a2, .Lwr_err_nostop
    beqz    a4, .Lwr_err_nostop
    mv      s3, a0                      /* addr */
    mv      s4, a1                      /* tx */
    mv      s5, a2                      /* tl */
    mv      s6, a3                      /* rx */
    mv      s7, a4                      /* rl */
    call    _c6_i2c_pins
    beqz    a0, .Lwr_err_nostop
    li      s0, RV_GPIO_BASE
    mv      s1, a0
    mv      s2, a1

    /* Write phase */
    call    _c6_start
    slli    a0, s3, 1
    andi    a0, a0, 0xFF
    call    _c6_tx_byte
    beqz    a0, .Lwr_err
.Lwr_tx:
    lbu     a0, 0(s4)
    call    _c6_tx_byte
    beqz    a0, .Lwr_err
    addi    s4, s4, 1
    addi    s5, s5, -1
    bnez    s5, .Lwr_tx

    /* Repeated START + Read phase */
    call    _c6_start
    slli    a0, s3, 1
    ori     a0, a0, 1
    andi    a0, a0, 0xFF
    call    _c6_tx_byte
    beqz    a0, .Lwr_err
.Lwr_rx:
    addi    s7, s7, -1
    snez    a0, s7                      /* ACK if more bytes remain */
    call    _c6_rx_byte
    sb      a0, 0(s6)
    addi    s6, s6, 1
    bnez    s7, .Lwr_rx

    call    _c6_stop
    li      a0, 0
    j       .Lwr_ret
.Lwr_err:
    call    _c6_stop
.Lwr_err_nostop:
    li      a0, 1
.Lwr_ret:
    lw      s7, 12(sp)
    lw      s6, 16(sp)
    lw      s5, 20(sp)
    lw      s4, 24(sp)
    lw      s3, 28(sp)
    lw      s2, 32(sp)
    lw      s1, 36(sp)
    lw      s0, 40(sp)
    lw      ra, 44(sp)
    addi    sp, sp, 48
    ret
.size hal_i2c_write_read, .-hal_i2c_write_read
