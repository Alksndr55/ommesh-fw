/* ============================================================================
 * MeshCore Pure Assembly (RISC-V RV32IMAC, ESP32-C6 Bare-Metal Wi-Fi HAL)
 * ZERO Espressif .a blobs! Calls ESP32-C6 Mask ROM PHY (0x40001xxx) directly
 * and drives ESP32-C6 WMAC DMA (0x600A4000) in pure assembly (~1.1 KB)!
 *
 * Exports:
 *   hal_wifi_read_mac(u8 *mac6)
 *   hal_wifi_init(const u8 *mac6) -> i32 (0=ok)
 *   hal_wifi_set_channel(u32 ch)
 *   hal_wifi_set_bssid(const u8 *bssid6)
 *   hal_wifi_poll_rx(u8 *frame_out, u32 cap) -> u32 len
 *   hal_wifi_tx_raw(const u8 *frame, u32 len) -> i32 (0=ok)
 *   hal_wifi_deinit(void)
 * ============================================================================ */

/* --- ESP32-C6 Hardware Peripheral Bases --- */
.equ C6_WMAC_BASE,              0x600A4000
.equ C6_WMAC_BSSID0_LO,         0x000
.equ C6_WMAC_BSSID0_HI,         0x004
.equ C6_WMAC_MAC0_LO,           0x05C
.equ C6_WMAC_MAC0_HI,           0x060
.equ C6_WMAC_RX_CTRL,           0x080
.equ C6_WMAC_RX_BASE,           0x084
.equ C6_WMAC_RX_NEXT,           0x088
.equ C6_WMAC_RX_LAST,           0x08C
.equ C6_WMAC_RX_POLICY0,        0x0D8
.equ C6_WMAC_GLOBAL_EN,         0xC00
.equ C6_WMAC_INT_EN,            0xC40
.equ C6_WMAC_INT_ST,            0xC48
.equ C6_WMAC_INT_CLR,           0xC4C
.equ C6_WMAC_TXQ0_EDCA,         0xD68
.equ C6_WMAC_TXQ0_PLCP0,        0xD6C
.equ C6_WMAC_TXQ0_PLCP1,        0x1488
.equ C6_WMAC_TXQ0_PTI,          0x1490
.equ C6_WMAC_TXQ0_HTSIG,        0x1494
.equ C6_WMAC_TXQ0_CTRL2,        0x14BC
.equ C6_WMAC_TXQ0_DUR,          0x14C0

.equ C6_MODEM_SYSCON,           0x600A9800
.equ C6_MSYS_RST_CONF,          0x10
.equ C6_MSYS_CLK_CONF1,         0x14

.equ C6_MODEM_LPCON,            0x600AF000
.equ C6_MLP_I2C_CLK_CONF,       0x10
.equ C6_MLP_CLK_CONF,           0x18

.equ C6_EFUSE_BASE,             0x600B0800
.equ C6_EFUSE_MAC0,             0x44
.equ C6_EFUSE_MAC1,             0x48

/* --- ESP32-C6 Mask ROM PHY Entry Points (esp32c6.rom.phy.ld, 0B Flash!) --- */
.equ ROM_C6_PHY_PARAM_ADDR,     0x40001104
.equ ROM_C6_PHY_GET_ROMFUNCS,   0x40001108
.equ ROM_C6_RC_CAL,             0x40001118
.equ ROM_C6_SET_CHAN_REG,       0x4000113C
.equ ROM_C6_I2C_MASTER_RST,     0x40001140
.equ ROM_C6_FREQ_MOD_RESETN,    0x40001148
.equ ROM_C6_TX_PWCTRL_BG,       0x400011D0
.equ ROM_C6_SET_CCA,            0x40001210
.equ ROM_C6_CHAN_TO_FREQ,       0x40001224
.equ ROM_C6_SET_CH_RFPLL,       0x4000123C
.equ ROM_C6_RFPLL_CAP_CAL,      0x40001244
.equ ROM_C6_SET_CHAN_ANA,       0x40001250
.equ ROM_C6_CHIP_I2C_RD,        0x400012B8
.equ ROM_C6_CHIP_I2C_WR,        0x400012C0
.equ ROM_C6_I2C_SAR2_INIT,      0x400012EC
.equ ROM_C6_PBUS_FORCE_TEST,    0x400012FC
.equ ROM_C6_PBUS_DEBUGMODE,     0x40001320
.equ ROM_C6_PBUS_WORKMODE,      0x40001324
.equ ROM_C6_DISABLE_AGC,        0x40001338
.equ ROM_C6_ENABLE_AGC,         0x4000133C
.equ ROM_C6_ENABLE_CCA,         0x40001344
.equ ROM_C6_WRITE_GAIN_MEM,     0x40001348
.equ ROM_C6_PWDET_REG_INIT,     0x4000135C
.equ ROM_C6_I2CMST_INIT,        0x40001360
.equ ROM_C6_FE_REG_INIT,        0x40001368
.equ ROM_C6_MAC_ENABLE_BB,      0x4000136C
.equ ROM_C6_BB_WDG_CFG,         0x40001370
.equ ROM_C6_FE_TXRX_RESET,      0x40001374
.equ ROM_C6_AGC_REG_INIT,       0x4000137C
.equ ROM_C6_BB_REG_INIT,        0x40001380
.equ ROM_C6_OPEN_I2C_XPD,       0x40001384
.equ ROM_C6_IQ_CORR_EN,         0x400013A4
.equ ROM_C6_WIFI_AGC_SAT,       0x400013A8
.equ ROM_C6_PHY_BBPLL_CAL,      0x400013AC
.equ ROM_C6_PHY_ANT_INIT,       0x400013B0
.equ ROM_C6_PHY_BBFREQ_INIT,    0x400013B4
.equ ROM_C6_PHY_CLOSE_PA,       0x400013C8
.equ ROM_C6_FE_ADC_ON,          0x400013DC
.equ ROM_C6_ETS_DELAY_US,       0x40000018

.equ C6_RX_DESC_CNT,            16
.equ C6_RX_BUF_SIZE,            1728

/* --- Static DMA Descriptor Ring & Buffers in HP SRAM (.bss) --- */
    .section .bss.wifi_c6_dma, "aw", @nobits
    .balign 16
g_c6_rx_desc:
    /* 4 DMA descriptors x 12 bytes:
     *   +0: u32 ctrl (bits 0..11=size, bits 12..23=len, bit 30=eof, bit 31=owner[1=HW])
     *   +4: u32 buf_ptr
     *   +8: u32 next_ptr */
    .space (C6_RX_DESC_CNT * 12)
    .balign 16
g_c6_tx_desc:
    .space 16
    .balign 16
g_c6_rx_bufs:
    .space (C6_RX_DESC_CNT * C6_RX_BUF_SIZE)
    .balign 16
g_c6_tx_buf:
    .space 1600
g_c6_rx_idx:
    .space 4
g_c6_last_bfl:
    .space 4
g_c6_tx_stall:
    .space 4
g_c6_mac:
    .space 8
g_c6_bssid:
    .space 8
g_c6_bssid_set:
    .space 4
    .weak g_c6_ble_up

    .globl g_c6_wifi_up
g_c6_wifi_up:
    .space 4
    .globl g_c6_wifi_ch
g_c6_wifi_ch:
    .space 4
    .globl g_c6_phy_up
g_c6_phy_up:
    .space 4
    .globl g_c6_phy_funcs
g_c6_phy_funcs:
    .space 4
    .balign 16
    .globl g_c6_phy_param
g_c6_phy_param:
    .space 1024

/* ============================================================================
 * void hal_wifi_read_mac(u8 *mac6)
 *   Reads factory 6-byte Wi-Fi MAC from ESP32-C6 eFuse (0x600B0844..48).
 * ============================================================================ */
    .section .text.hal_wifi_read_mac, "ax", @progbits
    .globl hal_wifi_read_mac
    .type hal_wifi_read_mac, @function
hal_wifi_read_mac:
    li      t0, C6_EFUSE_BASE
    lw      t1, C6_EFUSE_MAC0(t0)           /* low 4 bytes (MAC[5..2]) */
    lw      t2, C6_EFUSE_MAC1(t0)           /* high 2 bytes (MAC[1..0]) */
    srli    t3, t2, 8;  sb t3, 0(a0)
    sb      t2, 1(a0)
    srli    t3, t1, 24; sb t3, 2(a0)
    srli    t3, t1, 16; sb t3, 3(a0)
    srli    t3, t1, 8;  sb t3, 4(a0)
    sb      t1, 5(a0)
    ret
    .size hal_wifi_read_mac, .-hal_wifi_read_mac

/* ============================================================================
 * void hal_wifi_set_bssid(const u8 *bssid6)
 *   Programs WMAC BSSID0 filter, or clears BSSID0 when bssid6 == NULL or all-0.
 * ============================================================================ */
    .section .text.hal_wifi_set_bssid, "ax", @progbits
    .globl hal_wifi_set_bssid
    .type hal_wifi_set_bssid, @function
hal_wifi_set_bssid:
    beqz    a0, .Lc6b_clr
    lbu     t1, 0(a0)
    lbu     t2, 1(a0); or t3, t1, t2
    lbu     t2, 2(a0); or t3, t3, t2
    lbu     t2, 3(a0); or t3, t3, t2
    lbu     t2, 4(a0); or t3, t3, t2
    lbu     t2, 5(a0); or t3, t3, t2
    beqz    t3, .Lc6b_clr

    /* Save BSSID for WMAC soft-reset recovery */
    la      t4, g_c6_bssid
    sb      t1, 0(t4)
    lbu     t1, 1(a0); sb t1, 1(t4)
    lbu     t1, 2(a0); sb t1, 2(t4)
    lbu     t1, 3(a0); sb t1, 3(t4)
    lbu     t1, 4(a0); sb t1, 4(t4)
    lbu     t1, 5(a0); sb t1, 5(t4)
    la      t4, g_c6_bssid_set
    li      t1, 1
    sw      t1, 0(t4)
    la      t4, g_c6_wifi_up
    lw      t4, 0(t4)
    beqz    t4, .Lc6b_ret
    li      t0, C6_WMAC_BASE
    lbu     t1, 0(a0)
    lbu     t2, 1(a0); slli t2, t2, 8;  or t1, t1, t2
    lbu     t2, 2(a0); slli t2, t2, 16; or t1, t1, t2
    lbu     t2, 3(a0); slli t2, t2, 24; or t1, t1, t2
    sw      t1, C6_WMAC_BSSID0_LO(t0)
    lbu     t1, 4(a0)
    lbu     t2, 5(a0); slli t2, t2, 8;  or t1, t1, t2
    li      t3, 0x80000000
    or      t1, t1, t3                      /* enable BSSID0 */
    sw      t1, C6_WMAC_BSSID0_HI(t0)
.Lc6b_ret:
    ret
.Lc6b_clr:
    la      t4, g_c6_bssid
    sw      zero, 0(t4)
    sw      zero, 4(t4)
    la      t4, g_c6_bssid_set
    sw      zero, 0(t4)
    la      t4, g_c6_wifi_up
    lw      t4, 0(t4)
    beqz    t4, .Lc6b_ret
    li      t0, C6_WMAC_BASE
    sw      zero, C6_WMAC_BSSID0_LO(t0)
    sw      zero, C6_WMAC_BSSID0_HI(t0)
    ret
    .size hal_wifi_set_bssid, .-hal_wifi_set_bssid

/* ============================================================================
 * Internal WMAC quiesce / resume / TXQ0 abort helpers
 *   Matches Espressif libpp.a hal_mac_deinit / hal_mac_init / lmacDisableTransmit.
 * ============================================================================ */
    .section .text._c6_mac_quiesce, "ax", @progbits
    .type _c6_mac_quiesce, @function
_c6_mac_quiesce:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    li      t0, 0x600A4CA8
    lw      t1, 0(t0)
    li      t2, 0x00FF1000                  /* block all TXQs + RX (hal_mac_deinit) */
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      a0, 20
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600A4CA8
    li      t2, 0x00006000                  /* bit 13=TXing, bit 14=RXing */
    li      t3, 200000
.Lc6mq_wait:
    lw      t1, 0(t0)
    and     t1, t1, t2
    beqz    t1, .Lc6mq_idle
    addi    t3, t3, -1
    bnez    t3, .Lc6mq_wait
.Lc6mq_idle:
    li      a0, 5
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size _c6_mac_quiesce, .-_c6_mac_quiesce

    .section .text._c6_mac_resume, "ax", @progbits
    .type _c6_mac_resume, @function
_c6_mac_resume:
    li      t0, 0x600A4CA8
    lw      t1, 0(t0)
    li      t2, 0xFF00EFFF                  /* release TXQs + RX (hal_mac_init) */
    and     t1, t1, t2
    sw      t1, 0(t0)
    ret
    .size _c6_mac_resume, .-_c6_mac_resume

    .section .text._c6_txq0_abort, "ax", @progbits
    .type _c6_txq0_abort, @function
_c6_txq0_abort:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    /* lmacDisableTransmit(0): hal_mac_tx_set_cca(3) -> 16us -> invalid -> cca(0) -> disable -> clr */
    li      t0, 0x600A4C5C
    lw      t1, 0(t0)
    li      t2, 0xC0000000
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      a0, 16
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP0)
    lw      t1, 0(t0)
    li      t2, 0xBFFFFFFF                  /* hal_mac_set_txq_invalid(0): clear bit 30 */
    and     t1, t1, t2
    sw      t1, 0(t0)
    li      t0, 0x600A4C5C
    lw      t1, 0(t0)
    li      t2, 0x3FFFFFFF                  /* hal_mac_tx_set_cca(0) */
    and     t1, t1, t2
    sw      t1, 0(t0)
    li      t0, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP0)
    lw      t1, 0(t0)
    and     t1, t1, t2                      /* hal_mac_txq_disable(0): clear bits 31:30 */
    sw      t1, 0(t0)
    li      t0, 0x600A4D64
    lw      t1, 0(t0); andi t1, t1, -9; sw t1, 0(t0)       /* clear mplen valid */
    li      t0, 0x600A4CAC
    li      t1, 0x00010001; sw t1, 0(t0)                   /* clear TXQ0 coll & timeout */
    li      t0, 0x600A4CB4
    lw      t1, 0(t0); ori  t1, t1, 1;  sw t1, 0(t0)       /* clear TXQ0 complete */
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size _c6_txq0_abort, .-_c6_txq0_abort

/* ============================================================================
 * void hal_wifi_set_channel(u32 ch)
 *   Tunes 2.4 GHz channel 1..13 via ESP32-C6 Mask ROM RFPLL + BB routines.
 *   Note: Mask ROM set_channel_rfpll_freq takes frequency in MHz (chan_to_freq)!
 * ============================================================================ */
    .section .text.hal_wifi_set_channel, "ax", @progbits
    .globl hal_wifi_set_channel
    .type hal_wifi_set_channel, @function
hal_wifi_set_channel:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)                      /* saved mstatus (when BLE active) */
    sw      s2, 16(sp)                      /* BLE active flag */
    mv      s0, a0
    la      t0, g_c6_wifi_ch
    sw      s0, 0(t0)                       /* ch (1..13) */
    li      t0, 1
    bgeu    s0, t0, .Lc6c_hi
    li      s0, 1
.Lc6c_hi:
    li      t0, 13
    bleu    s0, t0, .Lc6c_ok
    li      s0, 13
.Lc6c_ok:
    /* Update phy_param channel field (+0x11C) */
    la      t0, g_c6_phy_param
    sh      s0, 0x11C(t0)
    sb      zero, 0x11E(t0)
    sb      zero, 0x11F(t0)

    /* Quiesce WMAC (hal_mac_deinit) & pause RX before gating BB/RF! */
    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6c_no_mac
    li      t0, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP0)
    li      t1, 0xC0000000
    li      t2, 200000
.Lc6c_wtx:
    lw      t3, 0(t0)
    and     t3, t3, t1
    beqz    t3, .Lc6c_rxoff
    addi    t2, t2, -1
    bnez    t2, .Lc6c_wtx
.Lc6c_rxoff:
    call    _c6_mac_quiesce
    li      t0, C6_WMAC_BASE
    lw      t1, C6_WMAC_RX_CTRL(t0)
    li      t2, 0x7FFFFFFF
    and     t1, t1, t2
    sw      t1, C6_WMAC_RX_CTRL(t0)
    li      a0, 50
    li      t0, ROM_C6_ETS_DELAY_US
    jalr    t0
.Lc6c_no_mac:
    /* When BLE is active, mask MIE & pause HW RFPLL auto-sequencer during I2C writes */
    li      s2, 0
    li      s1, 0
    la      t0, g_c6_ble_up
    beqz    t0, .Lc6c_no_ble_pre
    lw      s2, 0(t0)
    beqz    s2, .Lc6c_no_ble_pre
    csrrci  s1, mstatus, 8
    li      t0, 0x600A00C0
    lw      t1, 0(t0)
    li      t2, 0x04000000                  /* phy_dis_hw_set_freq_1: pause HW RFPLL seq */
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      a0, 2
    li      t0, ROM_C6_ETS_DELAY_US
    jalr    t0
.Lc6c_no_ble_pre:
    /* disable_agc -> force_txrx_off(1) -> phy_bbpll_cal(1) -> chan_to_freq(ch) -> set_channel_rfpll_freq */
    li      t0, ROM_C6_DISABLE_AGC
    jalr    t0
    li      a0, 1
    call    _c6_force_txrx_off
    li      a0, 1
    li      t0, ROM_C6_PHY_BBPLL_CAL
    jalr    t0
    mv      a0, s0
    li      t0, ROM_C6_CHAN_TO_FREQ
    jalr    t0                              /* a0 = freq_mhz (2412..2472) */
    li      a1, 0
    li      a2, 0
    li      t0, ROM_C6_SET_CH_RFPLL
    jalr    t0
    li      a0, 1
    li      t0, ROM_C6_SET_CHAN_REG
    jalr    t0

    /* Restore TX PA resonant cap bank (0x6B, 1, 2 = 0x51) — ROM_C6_SET_CHAN_REG
     * writes phy_param+0xDC (zero if uncalibrated) into 0x6B:2, detuning TX PA! */
    li      a0, 0x6B
    li      a1, 1
    li      a2, 2
    li      a3, 0x51
    li      t0, ROM_C6_CHIP_I2C_WR
    jalr    t0
    li      t0, 0x600AFC04
    li      t1, 0x0051026B
    sw      t1, 0(t0)

    /* set_rx_comp_new: 0x600A702C[7:0]=0xE9, 0x600A70A0[31:24]=0xE9 */
    li      t0, 0x600A7000
    lw      t1, 0x2C(t0)
    andi    t1, t1, -0x100
    ori     t1, t1, 0xE9
    sw      t1, 0x2C(t0)
    lw      t1, 0xA0(t0)
    li      t2, 0x00FFFFFF
    and     t1, t1, t2
    li      t2, 0xE9000000
    or      t1, t1, t2
    sw      t1, 0xA0(t0)

    li      a0, 0
    li      t0, ROM_C6_PHY_BBPLL_CAL
    jalr    t0
    li      a0, 0
    call    _c6_force_txrx_off
    li      t0, ROM_C6_ENABLE_AGC
    jalr    t0
    /* If BLE is active, re-enable HW RFPLL auto-sequencer (bit 26 = 0) & restore MIE */
    beqz    s2, .Lc6c_no_ble_hwf
    li      t0, 0x600A00C0
    lw      t1, 0(t0)
    li      t2, 0xFBFFFFFF
    and     t1, t1, t2
    sw      t1, 0(t0)
    andi    s1, s1, 8
    csrs    mstatus, s1
.Lc6c_no_ble_hwf:
    li      a0, 500
    li      t0, ROM_C6_ETS_DELAY_US
    jalr    t0

    /* Resume WMAC (hal_mac_init) & RX if WMAC is active */
    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6c_ret
    call    _c6_mac_resume
    li      t0, C6_WMAC_BASE
    lw      t1, C6_WMAC_RX_CTRL(t0)
    li      t2, 0x80000000
    or      t1, t1, t2
    sw      t1, C6_WMAC_RX_CTRL(t0)
.Lc6c_ret:
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size hal_wifi_set_channel, .-hal_wifi_set_channel

/* Internal helper: _c6_force_txrx_off(u32 off) — exact 0x600A0910 RF quiet gate */
    .section .text._c6_force_txrx_off, "ax", @progbits
    .type _c6_force_txrx_off, @function
_c6_force_txrx_off:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    mv      s0, a0
    li      t0, 0x600A0910
    li      t2, 0xFFFFF0FF
    lw      t1, 0(t0)
    and     t1, t1, t2
    beqz    s0, .Lc6f_on
    li      t3, 0x800
    or      t1, t1, t3
    sw      t1, 0(t0)
    li      a0, 1
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600A0910
    li      t2, 0xFFFFF0FF
    lw      t1, 0(t0)
    and     t1, t1, t2
    li      t3, 0xA00
    or      t1, t1, t3
    sw      t1, 0(t0)
    j       .Lc6f_ret
.Lc6f_on:
    ori     t1, t1, 0x200
    sw      t1, 0(t0)
    li      a0, 1
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600A0910
    li      t2, 0xFFFFF0FF
    lw      t1, 0(t0)
    and     t1, t1, t2
    sw      t1, 0(t0)
.Lc6f_ret:
    li      a0, 1
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size _c6_force_txrx_off, .-_c6_force_txrx_off

/* ============================================================================
 * _c6_pbus_force_mode(u32 force)
 *   Exact ram_pbus_force_mode from Espressif C6 libphy.a (also patched into
 *   ROM phy_romfuncs slot 0x68). On exit to workmode (force==0) when Wi-Fi BB
 *   is enabled (0x600A981C[1]==1), strobes 0x600A702C[23] to latch RX gain.
 * ============================================================================ */
    .section .text._c6_pbus_force_mode, "ax", @progbits
    .type _c6_pbus_force_mode, @function
_c6_pbus_force_mode:
    beqz    a0, .Lc6pfm_work
    li      t0, 0x600A090C
    lw      t1, 0(t0)
    li      t2, 0xF7FFFFFF
    and     t1, t1, t2
    sw      t1, 0(t0)
    li      t0, 0x600A0904
    lw      t1, 0(t0)
    ori     t1, t1, 1
    sw      t1, 0(t0)
    ret
.Lc6pfm_work:
    li      t0, 0x600A0904
    lw      t1, 0(t0)
    andi    t1, t1, -2
    sw      t1, 0(t0)
    li      t0, 0x600A090C
    lw      t1, 0(t0)
    li      t2, 0x08000000
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      t0, 0x600A981C
    lw      t1, 0(t0)
    andi    t1, t1, 2
    beqz    t1, .Lc6pfm_ret
    addi    sp, sp, -16
    sw      ra, 12(sp)
    li      a0, 1
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600A702C
    lw      t1, 0(t0)
    li      t2, 0x00FFFFFF
    and     t1, t1, t2
    li      t2, 0x32000000
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      t2, 0x00800000                  /* bit 23 RX-gain-latch strobe high */
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      a0, 2
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600A702C
    lw      t1, 0(t0)
    li      t2, 0xFF7FFFFF                  /* bit 23 strobe low */
    and     t1, t1, t2
    sw      t1, 0(t0)
    lw      ra, 12(sp)
    addi    sp, sp, 16
.Lc6pfm_ret:
    ret
    .size _c6_pbus_force_mode, .-_c6_pbus_force_mode

/* ============================================================================
 * _c6_pbus_clear_reg(void)
 *   Clears all 12 PBUS force_test latches (matching libphy.a pbus_clear_reg).
 *   Caller must ensure BLE is inactive (shared 2.4 GHz FE PBUS).
 * ============================================================================ */
    .section .rodata.c6_pbus_clr_tbl, "a", @progbits
.Lc6_pbus_clr_tbl:
    /* (blk, stage) pairs: first 8 get val=0, last 4 get val=0x100 */
    .byte 4,1, 4,2, 5,1, 5,2, 0,1, 0,2, 1,1, 1,2
    .byte 2,1, 3,1, 2,2, 3,2

    .section .text._c6_pbus_clear_reg, "ax", @progbits
    .type _c6_pbus_clear_reg, @function
_c6_pbus_clear_reg:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    li      t0, ROM_C6_PBUS_DEBUGMODE
    jalr    t0
    la      s0, .Lc6_pbus_clr_tbl
    li      s1, 0
.Lc6pcr_loop:
    lbu     a0, 0(s0)
    lbu     a1, 1(s0)
    li      a2, 0
    li      t0, 8
    bltu    s1, t0, 1f
    li      a2, 0x100
1:  li      t0, ROM_C6_PBUS_FORCE_TEST
    jalr    t0
    addi    s0, s0, 2
    addi    s1, s1, 1
    li      t0, 12
    bltu    s1, t0, .Lc6pcr_loop
    li      t0, ROM_C6_PBUS_WORKMODE
    jalr    t0
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size _c6_pbus_clear_reg, .-_c6_pbus_clear_reg

/* ============================================================================
 * _c6_wifi_bb_init(void)
 *   Re-initializes all Wi-Fi Baseband (0x600A7xxx/0x600A8004) registers after
 *   cold init or RST_WIFIBB (0x600A9810 bit 8), including bb_wdg_cfg and
 *   rx_11b_opt(1). Preserves shared BLE BB bits (0x600A7CD0, 0x600A7C00[9],
 *   0x600A981C[11]) so it is safe to call even when BLE is active!
 * ============================================================================ */
    .section .text._c6_wifi_bb_init, "ax", @progbits
    .type _c6_wifi_bb_init, @function
_c6_wifi_bb_init:
    addi    sp, sp, -16
    sw      ra, 12(sp)

    li      t0, ROM_C6_IQ_CORR_EN;     jalr t0
    li      t0, ROM_C6_BB_REG_INIT;    jalr t0

    /* bb_reg_init_new (exact register updates from libphy.a phy_reg.o) */
    li      t0, 0x600A7400
    lw      t1, 0x000(t0); li t2, 0x00006000; or  t1, t1, t2; sw t1, 0x000(t0)
    lw      t1, 0x028(t0); li t2, 0xFFFFC0FF; and t1, t1, t2; li t2, 0x1500; or t1, t1, t2; sw t1, 0x028(t0)
    lw      t1, 0x448(t0); li t2, 0xFF000000; and t1, t1, t2; li t2, 0x000433AF; or t1, t1, t2; sw t1, 0x448(t0)
    lw      t1, 0x448(t0); li t2, 0xE0FFFFFF; and t1, t1, t2; li t2, 0x17000000; or t1, t1, t2; sw t1, 0x448(t0)
    lw      t1, 0x408(t0); li t2, 0xFFFFC07F; and t1, t1, t2; li t2, 0x00003000; or t1, t1, t2; sw t1, 0x408(t0)
    lw      t1, 0x4DC(t0); li t2, 0xFFFFC07F; and t1, t1, t2; ori t1, t1, 0x100; sw t1, 0x4DC(t0)
    lw      t1, 0x4E4(t0); li t2, 0xFFBFFFFF; and t1, t1, t2; sw t1, 0x4E4(t0)
    li      t0, 0x600A7800
    lw      t1, 0x430(t0); li t2, 0xFFF00FFF; and t1, t1, t2; sw t1, 0x430(t0)
    lw      t1, 0x10C(t0); li t2, 0xFFFFF7FF; and t1, t1, t2; sw t1, 0x10C(t0)
    lw      t1, 0x4A8(t0); li t2, 0x00100000; or  t1, t1, t2; sw t1, 0x4A8(t0)
    lw      t1, 0x180(t0); li t2, 0xFDFFFFFF; and t1, t1, t2; sw t1, 0x180(t0)
    lw      t1, 0x090(t0); li t2, 0xFDFFFFFF; and t1, t1, t2; li t2, 0x01000000; or t1, t1, t2; sw t1, 0x090(t0)
    lw      t1, 0x228(t0); li t2, 0xFFBFFFFF; and t1, t1, t2; sw t1, 0x228(t0)
    li      t0, 0x600A7400
    lw      t1, 0x024(t0); li t2, 0xE01FFFFF; and t1, t1, t2; li t2, 0x01000000; or t1, t1, t2; sw t1, 0x024(t0)
    li      t0, 0x600A7C00
    lw      t1, 0x0D0(t0); li t2, 0x000F000F; or  t1, t1, t2; sw t1, 0x0D0(t0)
    lw      t1, 0x000(t0); ori t1, t1, 0x200; sw t1, 0x000(t0)
    li      t0, 0x600A981C
    lw      t1, 0(t0); li t2, 0x00000800; or t1, t1, t2; sw t1, 0(t0)
    li      t0, 0x600A7438
    lw      t1, 0(t0); andi t1, t1, -0x1C1; sw t1, 0(t0)

    /* Wi-Fi BB hardware watchdog (bb_wdg_cfg) + 11b RX optimization (rx_11b_opt(1)) */
    li      t0, ROM_C6_BB_WDG_CFG;     jalr t0
    li      t0, 0x600A7000
    lw      t1, 0x044(t0); li t2, 0x003F0000; or  t1, t1, t2
    li      t2, 0xFFFFC0FF; and t1, t1, t2; li t2, 0x00002100; or t1, t1, t2; sw t1, 0x044(t0)
    lw      t1, 0x124(t0); li t2, 0xFFFF03F0; and t1, t1, t2
    li      t2, 0x00008403; or  t1, t1, t2; sw t1, 0x124(t0)
    lw      t1, 0x104(t0); li t2, 0xFFFFFE00; and t1, t1, t2; ori t1, t1, 0x1E2; sw t1, 0x104(t0)
    li      t0, 0x600A8004
    lw      t1, 0(t0); li t2, 0xFFFF0FFF; and t1, t1, t2; li t2, 0x00009000; or t1, t1, t2; sw t1, 0(t0)

    li      a0, 0x4F
    li      a1, 0x47
    li      t0, ROM_C6_AGC_REG_INIT;   jalr t0
    li      a0, 0x00081825
    li      t0, ROM_C6_WIFI_AGC_SAT;   jalr t0
    li      a0, 1
    li      t0, ROM_C6_MAC_ENABLE_BB;  jalr t0
    li      t0, ROM_C6_PHY_BBFREQ_INIT; jalr t0

    /* tx_paon_set_new (BB part) + noise_floor_auto_set_new */
    li      t0, 0x600A7C00
    lw      t1, 0(t0); li t2, 0xFFE007FF; and t1, t1, t2; li t2, 0x0000A000; or t1, t1, t2; sw t1, 0(t0)
    li      t1, 0x0140C81E; sw t1, 0x6C(t0)
    lw      t1, 0x30(t0); andi t1, t1, -0x400; ori t1, t1, 0x1E; sw t1, 0x30(t0)
    li      t0, 0x600A7018
    lw      t1, 0(t0); li t2, 0x10800000; or t1, t1, t2; sw t1, 0(t0)

    /* C6 Wi-Fi BB AGC & CCA operating thresholds */
    li      t0, 0x600A7000
    li      t1, 0x32004FE9; sw t1, 0x02C(t0)
    li      t1, 0x01E1E3E3; sw t1, 0x04C(t0)
    li      t1, 0x42407E7B; sw t1, 0x050(t0)
    li      t1, 0xF5780800; sw t1, 0x05C(t0)
    li      t1, 0x00081825; sw t1, 0x064(t0)
    li      t1, 0x00002A27; sw t1, 0x06C(t0)
    li      t1, 0x0082024C; sw t1, 0x078(t0)
    li      t1, 0xDAB8B13B; sw t1, 0x094(t0)
    li      t1, 0x00081825; sw t1, 0x114(t0)
    li      t1, 0xD20639FE; sw t1, 0x128(t0)
    li      t1, 0xDC9D84CA; sw t1, 0x138(t0)
    li      t1, 0x053BF9FC; sw t1, 0x13C(t0)
    li      t1, 0x06120008; sw t1, 0x1D4(t0)
    li      t0, 0x600A785C; li t1, 0x00007D00; sw t1, 0(t0)
    li      t0, 0x600A7A18; li t1, 0x09AC3350; sw t1, 0(t0)

    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size _c6_wifi_bb_init, .-_c6_wifi_bb_init

.include "rodata/c6_phy_gain.inc"

/* --- Compact ESP32-C6 Analog I2C Init Table (block, host_id, reg, val) --- */
    .section .rodata.c6_phy_i2c_tbl, "a", @progbits
    .balign 4
.Lc6_i2c_tbl:
    /* BIAS (0x6A, host 1) */
    .byte 0x6A, 1, 0x00, 0xCF,  0x6A, 1, 0x01, 0x7C,  0x6A, 1, 0x02, 0x1A,  0x6A, 1, 0x03, 0x07
    /* BBPLL (0x66, host 0) */
    .byte 0x66, 0, 0x04, 0x6B
    /* RFPLL / TXCAP (0x6B, host 1) */
    .byte 0x6B, 1, 0x01, 0x02,  0x6B, 1, 0x02, 0x51,  0x6B, 1, 0x03, 0x3B,  0x6B, 1, 0x04, 0xA4
    .byte 0x6B, 1, 0x05, 0x02,  0x6B, 1, 0x06, 0x88,  0x6B, 1, 0x07, 0xB8,  0x6B, 1, 0x08, 0x81
    .byte 0x6B, 1, 0x0A, 0xA8,  0x6B, 1, 0x0B, 0x39,  0x6B, 1, 0x0C, 0x80,  0x6B, 1, 0x0D, 0x26
    .byte 0x6B, 1, 0x0E, 0x1F,  0x6B, 1, 0x0F, 0x82
    /* RFPLL2 (0x62, host 1) — includes charge pump, TX divider & VCO bias */
    .byte 0x62, 1, 0x00, 0x68,  0x62, 1, 0x01, 0xAC,  0x62, 1, 0x02, 0x8C,  0x62, 1, 0x03, 0x61
    .byte 0x62, 1, 0x04, 0x28,  0x62, 1, 0x05, 0xAC,  0x62, 1, 0x06, 0x0C,  0x62, 1, 0x07, 0x03
    .byte 0x62, 1, 0x08, 0x80,  0x62, 1, 0x09, 0xF0,  0x62, 1, 0x0A, 0xA0,  0x62, 1, 0x0B, 0x44
    .byte 0x62, 1, 0x0C, 0x00,  0x62, 1, 0x0E, 0x12,  0x62, 1, 0x0F, 0x72,  0x62, 1, 0x10, 0x07
    .byte 0x62, 1, 0x12, 0x60
    /* RFTX / PA Analog Front-End (0x63, host 1) — critical for TX PA power-up! */
    .byte 0x63, 1, 0x03, 0x09,  0x63, 1, 0x04, 0x08,  0x63, 1, 0x05, 0x88,  0x63, 1, 0x06, 0x04
    /* RFRX / TX LPF filter_dcap (0x67, host 1) */
    .byte 0x67, 1, 0x02, 0x26,  0x67, 1, 0x03, 0xF4,  0x67, 1, 0x04, 0x1B,  0x67, 1, 0x05, 0x1B
    .byte 0x67, 1, 0x06, 0x09,  0x67, 1, 0x07, 0x09,  0x67, 1, 0x0C, 0x1B,  0x67, 1, 0x0D, 0x1B
    .byte 0x67, 1, 0x0E, 0x09,  0x67, 1, 0x0F, 0x09,  0x67, 1, 0x14, 0x0B,  0x67, 1, 0x15, 0x0B
    .byte 0x67, 1, 0x16, 0x05,  0x67, 1, 0x17, 0x05,  0x67, 1, 0x18, 0x0B,  0x67, 1, 0x19, 0x0B
    .byte 0x67, 1, 0x1A, 0x1E,  0x67, 1, 0x1B, 0x1E
    .byte 0x67, 1, 0x1C, 0x0D,  0x67, 1, 0x1D, 0x0D,  0x67, 1, 0x1E, 0x4D,  0x67, 1, 0x1F, 0x0D
    .byte 0, 0, 0, 0

.Lc6_i2c_read_mask_tbl:
    .half 0x0100, 0x0020, 0x0010, 0x0000, 0x0000, 0x0080, 0x0004, 0x0000
    .half 0x0200, 0x0040, 0x0008, 0x0000, 0x0400
.Lc6_i2c_mst0_mask_tbl:
    .half 0x0400, 0x0080, 0x0040, 0x0000, 0x0000, 0x0200, 0x0010, 0x0000
    .half 0x0800, 0x0100, 0x0020, 0x0000, 0x1000

.Lc6_param_defaults:
    /* Minimal phy_param defaults (XTAL=40MHz, gain curve, default tx power 0x50..0x28) */
    .byte 0x25,0x00,0xBF,0x20,0x25,0x00,0x54,0x00, 0x00,0x00,0x01,0x01,0x00,0x00,0x6A,0x01
    .byte 0x00,0x00,0x16,0x17,0x01,0x40,0x02,0x00, 0x21,0x00,0x32,0x04,0x4E,0x07,0x00,0x00
    .byte 0x00,0x00,0x00,0x00,0x30,0x01,0x00,0x00, 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00
    .byte 0x00,0x07,0x08,0x0C,0x0D,0x14,0x15,0x19, 0x1A,0x1C,0x1D,0x1D,0x1E,0x25,0x26,0x2A
    .byte 0x2B,0x32,0x33,0x37,0x38,0x3A,0x3B,0x3B, 0x25,0x00,0x6B,0x00,0x00,0x00,0x00,0x00
    .byte 0x01,0x00,0x50,0x50,0x50,0x50,0x50,0x4C, 0x4C,0x4C,0x4C,0x48,0x28,0x28,0x28,0x28
    .byte 0x4C,0x4C,0x4C,0x4C,0x00,0x00,0x28,0xFF, 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF

/* ============================================================================
 * void hal_c6_phy_init(void)
 *   Shared idempotent ESP32-C6 2.4 GHz PHY + PMU + I2C + PBUS + Gain RAM init.
 *   Used by both Wi-Fi (hal_wifi_init) and BLE (ble_c6_bb.inc) so they share
 *   the 2.4 GHz RF front-end without clobbering each other.
 * ============================================================================ */
    .section .text.hal_c6_phy_init, "ax", @progbits
    .globl hal_c6_phy_init
    .type hal_c6_phy_init, @function
hal_c6_phy_init:
    la      t0, g_c6_phy_up
    lw      t1, 0(t0)
    beqz    t1, .Lc6p_do
    ret
.Lc6p_do:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)

    /* 1. Enable PMU ICG non-gating maps (RMW to preserve BT bits) + MODEM_LPCON clocks */
    li      t0, C6_MODEM_SYSCON
    lw      t1, 0x0C(t0)
    li      t2, 0x66664600
    or      t1, t1, t2
    sw      t1, 0x0C(t0)                    /* MODEM_SYSCON_CLK_CONF_POWER_ST */
    li      t0, C6_MODEM_LPCON
    lw      t1, 0x20(t0)
    li      t2, 0x66660000
    or      t1, t1, t2
    sw      t1, 0x20(t0)                    /* MODEM_LPCON_CLK_CONF_POWER_ST */
    lw      t1, C6_MLP_CLK_CONF(t0)
    ori     t1, t1, 0x07                    /* wifipwr(0) | coex(1) | i2c_mst(2) */
    sw      t1, C6_MLP_CLK_CONF(t0)
    lw      t1, C6_MLP_I2C_CLK_CONF(t0)
    ori     t1, t1, 0x01                    /* clk_i2c_mst_sel_160m */
    sw      t1, C6_MLP_I2C_CLK_CONF(t0)
    lw      t1, 0x1C(t0)
    ori     t1, t1, 0x3FF                   /* MODEM_LPCON_CLK_CONF_FORCE_ON */
    sw      t1, 0x1C(t0)

    /* 2. Enable MODEM_SYSCON Wi-Fi MAC/APB/FE/BB clocks (0x00FFFFFF incl. FE 160M/80M/APB)
     *    and clear phy_wifi_enable_set (0x600A981C[1]=0) during cold RF/I2C/PBUS init. */
    li      t0, C6_MODEM_SYSCON
    lw      t1, 0x04(t0)
    ori     t1, t1, 3                       /* modem_apb */
    sw      t1, 0x04(t0)
    lw      t1, C6_MSYS_CLK_CONF1(t0)
    li      t2, 0x00FFFFFF
    or      t1, t1, t2
    sw      t1, C6_MSYS_CLK_CONF1(t0)
    lw      t1, 0x18(t0)
    or      t1, t1, t2                      /* clk_conf1_force_on */
    sw      t1, 0x18(t0)
    lw      t1, 0x1C(t0)
    andi    t1, t1, -3                      /* phy_wifi_enable_set(0) during cold init */
    sw      t1, 0x1C(t0)

    /* Cold-reset FE | WIFIMAC | WIFIBB (0x4500) when BLE is inactive (never touch BT bits 15..18) */
    la      t2, g_c6_ble_up
    beqz    t2, .Lc6p_cold_rst
    lw      t2, 0(t2)
    bnez    t2, .Lc6p_skip_rst
.Lc6p_cold_rst:
    lw      t1, C6_MSYS_RST_CONF(t0)
    li      t2, 0x00004500                  /* RST_FE(14) | RST_WIFIMAC(10) | RST_WIFIBB(8) */
    or      t1, t1, t2
    sw      t1, C6_MSYS_RST_CONF(t0)
    fence   iorw, iorw
    not     t2, t2
    and     t1, t1, t2
    sw      t1, C6_MSYS_RST_CONF(t0)
    fence   iorw, iorw
.Lc6p_skip_rst:

    /* 3. Zero full 1024-byte g_c6_phy_param, populate defaults + register with Mask ROM PHY */
    la      t0, g_c6_phy_param
    li      t2, 0
    li      t3, 1024
.Lc6i_zero_par:
    add     t4, t0, t2
    sw      zero, 0(t4)
    addi    t2, t2, 4
    bltu    t2, t3, .Lc6i_zero_par
    la      t1, .Lc6_param_defaults
    li      t2, 0
    li      t3, 112
.Lc6i_cp_par:
    add     t4, t1, t2; lbu t5, 0(t4)
    add     t4, t0, t2; sb  t5, 0(t4)
    addi    t2, t2, 1
    bltu    t2, t3, .Lc6i_cp_par
    li      t1, 0x4F47
    sh      t1, 0x120(t0)
    li      t1, 1
    sb      t1, 0x19E(t0)
    li      t1, 0x72
    sb      t1, 0x196(t0)

    mv      a0, t0
    li      t0, ROM_C6_PHY_PARAM_ADDR
    jalr    t0
    li      t0, ROM_C6_PHY_GET_ROMFUNCS
    jalr    t0
    la      t1, g_c6_phy_funcs
    sw      a0, 0(t1)
    /* Patch NULL slots in ROM phy_romfuncs table (44 words: 0x4087F954..0x4087FA00) +
     * install C6 I2C, RFPLL SDM & ram_pbus_force_mode hooks. NEVER exceed 44 words:
     * +0xB0 is g_phyFuns, +0xB4 is *rom_spiflash_legacy_data, +0xD0 is *rom_spiflash_legacy_funcs. */
    beqz    a0, .Lc6i_nofn
    la      t1, .Lc6_rfpll_calc_sdm;  sw t1, 0x30(a0)
    la      t1, .Lc6_i2c_read_mask;   sw t1, 0x3C(a0)
    la      t1, .Lc6_i2c_mst0_mask;   sw t1, 0x40(a0)
    la      t1, .Lc6_i2c_hostid;      sw t1, 0x44(a0)
    la      t1, .Lc6_i2c_rd_org;      sw t1, 0x48(a0)
    la      t1, _c6_pbus_force_mode;  sw t1, 0x68(a0)
    la      t1, .Lc6i_nop
    li      t2, 0
    li      t3, 44
.Lc6i_patch:
    slli    t4, t2, 2
    add     t4, a0, t4
    lw      t5, 0(t4)
    bnez    t5, 1f
    sw      t1, 0(t4)
1:  addi    t2, t2, 1
    bltu    t2, t3, .Lc6i_patch
    j       .Lc6i_nofn
.Lc6_i2c_read_mask:
    addi    a0, a0, -0x61
    andi    a0, a0, 0xFF
    li      t0, 12
    bltu    t0, a0, 1f
    la      t1, .Lc6_i2c_read_mask_tbl
    slli    a0, a0, 1
    add     a0, a0, t1
    lhu     a0, 0(a0)
    ret
1:  li      a0, 0
    ret
.Lc6_i2c_mst0_mask:
    addi    a0, a0, -0x61
    andi    a0, a0, 0xFF
    li      t0, 12
    bltu    t0, a0, 1f
    la      t1, .Lc6_i2c_mst0_mask_tbl
    slli    a0, a0, 1
    add     a0, a0, t1
    lhu     a0, 0(a0)
    ret
1:  li      a0, 0
    ret
.Lc6_i2c_hostid:
    addi    a0, a0, -0x62
    andi    t0, a0, 0xFF
    li      t1, 9
    li      a0, 0
    bltu    t1, t0, 1f
    li      a0, 1
    sll     a0, a0, t0
    andi    a0, a0, 0x223
    snez    a0, a0
1:  li      t0, 0x600AF820
    lw      t1, 0(t0)
    li      t2, 0xFFFFE00F
    and     t1, t1, t2
    li      t2, 0x00001F00
    or      t1, t1, t2
    sw      t1, 0(t0)
    ret
.Lc6_i2c_rd_org:
    li      t0, 0x600AF81C
    not     a1, a1
    sw      a1, 0(t0)
    li      t0, 0x600AF800
    slli    a2, a2, 2
    add     a2, a2, t0
    slli    a3, a3, 8
    or      a3, a3, a0
    li      t1, 0x04000000
    or      a3, a3, t1
    sw      a3, 0(a2)
    li      t3, 100000
1:  lw      t1, 0(a2)
    slli    t2, t1, 6
    bgez    t2, 2f
    addi    t3, t3, -1
    bnez    t3, 1b
2:  lw      a0, 0(a2)
    srli    a0, a0, 16
    andi    a0, a0, 0xFF
    ret
.Lc6_rfpll_calc_sdm:
    /* void (u32 freq_mhz, u32 xtal_id, u32 offset, u8 *sdm_out) — 40 MHz XTAL bit-exact SDM */
    li      t1, 60
    divu    t2, a0, t1                      /* q = freq / 60 */
    remu    t3, a0, t1                      /* r = freq % 60 */
    addi    t2, t2, -32                     /* sdm3 = q - 32 */
    slli    t3, t3, 19
    divu    t3, t3, t1                      /* frac19 = (r << 19) / 60 */
    andi    t4, t3, 7
    sb      t4, 0(a3)                       /* sdm[0] */
    srli    t4, t3, 3
    sb      t4, 1(a3)                       /* sdm[1] */
    srli    t4, t3, 11
    sb      t4, 2(a3)                       /* sdm[2] */
    sb      t2, 3(a3)                       /* sdm[3] */
    sb      zero, 4(a3)                     /* sdm[4] = 0 for 2.4 GHz (avoid uninitialized stack byte!) */
    ret
.Lc6i_nop:
    li      a0, 0
    ret
.Lc6i_nofn:
    /* 4. Full PMU analog power rails (open_i2c_xpd_new(1) incl. bit27/26 handshake) +
     *    i2c_clk_sel(8) + force_txrx_off(1) + freq_module_resetn + phy_dis_hw_set_freq_1 +
     *    i2c_master_reset + bounded wait_i2c_sdm_stable + pbus_clear_reg + fe_txrx_reset */
    li      t0, 0x600B0000
    lw      t1, 0x154(t0); li t2, 0x0FFFFFFF; and t1, t1, t2; sw t1, 0x154(t0)
    lw      t1, 0x0CC(t0); li t2, 0xEFFFFFFF; and t1, t1, t2; sw t1, 0x0CC(t0)
    li      a0, 100
    li      t3, ROM_C6_ETS_DELAY_US
    jalr    t3
    li      t0, 0x600B0000
    lw      t1, 0x154(t0); li t2, 0xF0000000; or  t1, t1, t2; sw t1, 0x154(t0)
    lw      t1, 0x0CC(t0); li t2, 0x10000000; or  t1, t1, t2; sw t1, 0x0CC(t0)
    lw      t1, 0x154(t0)
    li      t2, 0x08000000
    and     t3, t1, t2
    bnez    t3, .Lc6p_b27_set
    or      t1, t1, t2                      /* set bit 27 */
    sw      t1, 0x154(t0)
    li      t2, 0xFBFFFFFF                  /* clear bit 26 */
    and     t1, t1, t2
    sw      t1, 0x154(t0)
    li      t2, 0x04000000                  /* set bit 26 */
    or      t1, t1, t2
    sw      t1, 0x154(t0)
    j       .Lc6p_xpd_done
.Lc6p_b27_set:
    li      t2, 0x04000000
    and     t3, t1, t2
    bnez    t3, .Lc6p_xpd_done
    or      t1, t1, t2
    sw      t1, 0x154(t0)
.Lc6p_xpd_done:
    /* i2c_clk_sel(8) -> 0x600AF824/828/82C: (8<<4)&0x7C0 | (8>>1)&0x3F = 0x84 */
    li      t0, 0x600AF824
    li      t2, -0x800
    lw      t1, 0(t0); and t1, t1, t2; ori t1, t1, 0x84; sw t1, 0(t0)
    lw      t1, 4(t0); and t1, t1, t2; ori t1, t1, 0x84; sw t1, 4(t0)
    lw      t1, 8(t0); and t1, t1, t2; ori t1, t1, 0x84; sw t1, 8(t0)

    li      a0, 1
    call    _c6_force_txrx_off
    li      t0, ROM_C6_FREQ_MOD_RESETN; jalr t0
    /* phy_dis_hw_set_freq_1 (0x600A00C0 |= 0x04000000, 2 us) */
    li      t0, 0x600A00C0
    lw      t1, 0(t0)
    li      t2, 0x04000000
    or      t1, t1, t2
    sw      t1, 0(t0)
    li      a0, 2
    li      t0, ROM_C6_ETS_DELAY_US;    jalr t0
    li      t0, ROM_C6_I2C_MASTER_RST;  jalr t0

    /* Bounded wait_i2c_sdm_stable: poll chip_i2c_readReg(0x63, 1, 0) == 0x5B (max 10 ms) */
    li      s0, 200
.Lc6p_sdm_wait:
    li      a0, 0x63
    li      a1, 1
    li      a2, 0
    li      t0, ROM_C6_CHIP_I2C_RD
    jalr    t0
    li      t1, 0x5B
    beq     a0, t1, .Lc6p_sdm_ok
    li      a0, 50
    li      t0, ROM_C6_ETS_DELAY_US
    jalr    t0
    addi    s0, s0, -1
    bnez    s0, .Lc6p_sdm_wait
.Lc6p_sdm_ok:
    call    _c6_pbus_clear_reg
    li      t0, ROM_C6_FE_TXRX_RESET;   jalr t0

    li      a0, 1
    li      t0, ROM_C6_PHY_BBPLL_CAL;  jalr t0
    li      t0, ROM_C6_I2CMST_INIT;    jalr t0
    li      t0, ROM_C6_PWDET_REG_INIT; jalr t0
    li      t0, ROM_C6_FE_REG_INIT;    jalr t0

    /* reg_set_new FE portion (BB reg 0x600A7428 is set inside _c6_wifi_bb_init) */
    li      t0, 0x600A08F8
    lw      t1, 0(t0); andi t1, t1, -0x100; ori t1, t1, 4; sw t1, 0(t0)
    li      t0, 0x600A0000
    lw      t1, 0x44C(t0); li t2, 0x08000000; or  t1, t1, t2; sw t1, 0x44C(t0)
    lw      t1, 0x46C(t0); li t2, 0xDFFFFFFF; and t1, t1, t2; sw t1, 0x46C(t0)
    lw      t1, 0x450(t0); li t2, 0x80008000; or  t1, t1, t2; sw t1, 0x450(t0)

    li      t0, ROM_C6_TX_PWCTRL_BG;   jalr t0

    /* 5. Program BIAS/BBPLL/RFPLL/LPF analog I2C blocks via Mask ROM rom_chip_i2c_writeReg */
    la      s1, .Lc6_i2c_tbl
.Lc6i_i2c:
    lbu     a0, 0(s1)
    beqz    a0, .Lc6i_i2c_done
    lbu     a1, 1(s1)
    lbu     a2, 2(s1)
    lbu     a3, 3(s1)
    li      t0, ROM_C6_CHIP_I2C_WR
    jalr    t0
    addi    s1, s1, 4
    j       .Lc6i_i2c
.Lc6i_i2c_done:
    li      a0, 0x578
    li      t0, ROM_C6_I2C_SAR2_INIT;  jalr t0

    /* 6. Shared FE filter/antenna/ADC/PA timing + full Wi-Fi BB init (_c6_wifi_bb_init) */
    li      t0, 0x600A0900
    lw      t1, 0(t0); li t2, 0x02000000; or t1, t1, t2
    li      t2, 0xFE3FFFFF; and t1, t1, t2; sw t1, 0(t0)
    li      t0, ROM_C6_PHY_ANT_INIT;   jalr t0
    li      t0, ROM_C6_FE_ADC_ON;      jalr t0
    li      t0, 0x600A08F8
    lw      t1, 0(t0); li t2, 0xFFFF00FF; and t1, t1, t2; li t2, 0x00005000; or t1, t1, t2; sw t1, 0(t0)
    lw      t1, 4(t0); li t2, 0x000000FF; and t1, t1, t2; li t2, 0x0A0EC800; or t1, t1, t2; sw t1, 4(t0)
    call    _c6_wifi_bb_init

    /* Load 30-word Hardware I2C Master Command Memory (0x600AFC00..0x600AFC74) */
    la      t0, g_c6_i2c_cmd_mem
    li      t1, 0x600AFC00
    li      t2, 30
.Lc6i_icm:
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    addi    t2, t2, -1
    bnez    t2, .Lc6i_icm

    /* Program ESP32-C6 PBUS RF state machine range regs (0x600A08E0..0x8F4) & 60-word PBUS RAM */
    la      t0, g_c6_phy_pbus_rng
    li      t1, 0x600A08E0
    li      t2, 6
.Lc6i_prng:
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    addi    t2, t2, -1
    bnez    t2, .Lc6i_prng

    /* Program PBUS RAM (0x200..0x23B) & full 200-entry RX AGC + BLE RX + TX PA gain RAM
     * (0x00..0x4F Wi-Fi RX, 0x50..0x97 BLE RX, 0xA0..0xCF TX PA) while in PBUS debugmode
     * with RX/TX clocks enabled (matching wr_rx_gain_mem / write_gain_mem_new)! */
    li      a0, 1; call _c6_pbus_force_mode
    li      a0, 1; li t0, 0x40001394; jalr t0  /* set_rxclk_en(1) */
    li      a0, 1; li t0, 0x40001390; jalr t0  /* set_txclk_en(1) */

    la      t0, g_c6_phy_pbus_tbl
    li      t1, 0x600A08C8
    li      t2, 0xFFE007FF
    li      t3, 0x001FF800
    li      t4, 0x200
    li      t5, 60
.Lc6i_pmem:
    lw      t6, 0(t0)
    sw      t6, 4(t1)                       /* 0x600A08CC = pbus word */
    lw      a0, 0(t1)                       /* 0x600A08C8 */
    and     a0, a0, t2
    slli    a1, t4, 11
    and     a1, a1, t3
    or      a0, a0, a1
    sw      a0, 0(t1)                       /* strobe PBUS RAM write */
    addi    t0, t0, 4
    addi    t4, t4, 1
    addi    t5, t5, -1
    bnez    t5, .Lc6i_pmem

    la      s1, g_c6_phy_gain_tbl
.Lc6i_rxg:
    lw      a3, 0(s1)
    bltz    a3, .Lc6i_rxg_done
    lw      a0, 4(s1)
    lw      a1, 8(s1)
    lw      a2, 12(s1)
    call    _c6_write_gain_mem_new
    addi    s1, s1, 16
    j       .Lc6i_rxg
.Lc6i_rxg_done:
    li      a0, 0; li t0, 0x40001394; jalr t0  /* set_rxclk_en(0) */
    li      a0, 0; li t0, 0x40001390; jalr t0  /* set_txclk_en(0) */
    li      a0, 0; call _c6_pbus_force_mode

    /* Calibrate per-chip RX DC Offset BEFORE final FE operating regs & WMAC init */
    call    _c6_cal_rxdco

    /* Apply C6 FE TX PA/DAC operating thresholds (BB operating regs set in _c6_wifi_bb_init) */
    li      t0, 0x600A0000
    li      t1, 0x00C00000; sw t1, 0x014(t0)
    li      t1, 0xF9BDE1FF; sw t1, 0x450(t0)
    li      t0, 0x600A0800
    li      t1, 0x00290501; sw t1, 0x010(t0)
    li      t1, 0x00FF0F64; sw t1, 0x01C(t0)
    li      t1, 0x08F208F6; sw t1, 0x024(t0)
    li      t1, 0x08EE08EE; sw t1, 0x028(t0)
    li      t1, 0x211C0000; sw t1, 0x034(t0)
    li      t1, 0x001312A0; sw t1, 0x114(t0)
    li      t1, 0x000000FC; sw t1, 0x118(t0)
    li      t1, 0x0439F306; sw t1, 0x11C(t0)
    li      t1, 0x01E57E00; sw t1, 0x120(t0)
    li      t1, 0x40000000; sw t1, 0x138(t0)
    li      t1, 0x000974F0; sw t1, 0x158(t0)

    li      a0, 0
    li      t0, ROM_C6_PHY_BBPLL_CAL;  jalr t0
    li      a0, 0
    call    _c6_force_txrx_off
    /* Enable Wi-Fi BB (phy_wifi_enable_set(1)) BEFORE PBUS_WORKMODE so slot 0x68
     * (_c6_pbus_force_mode(0)) executes the 0x600A702C[23] RX-gain-latch strobe! */
    li      t0, 0x600A981C
    lw      t1, 0(t0); ori t1, t1, 2; sw t1, 0(t0)
    li      t0, ROM_C6_PBUS_WORKMODE;  jalr t0
    li      t0, ROM_C6_ENABLE_AGC;     jalr t0
    li      t0, ROM_C6_ENABLE_CCA;     jalr t0
    /* Restore default CCA threshold -65 dBm (0xBF) in case modem wasn't power-cycled */
    li      a0, 0
    li      a1, 0
    li      t0, ROM_C6_SET_CCA;        jalr t0

    /* ram_stop_tx_tone: disable TX tone generator & switch TX DAC mux back to BB (0x600A0414 |= 3) */
    li      t0, 0x600A0400
    li      t2, 0xFFFBFFFF
    lw      t1, 0x20(t0); and t1, t1, t2; sw t1, 0x20(t0)
    lw      t1, 0x24(t0); and t1, t1, t2; sw t1, 0x24(t0)
    lw      t1, 0x14(t0); ori t1, t1, 3;  sw t1, 0x14(t0)

    /* Ensure ESP32-C6 APM filters are disabled so Wi-Fi & BLE DMA can access HP SRAM */
    li      t0, 0x600990C4; sw zero, 0(t0)  /* HP_APM_FUNC_CTRL */
    li      t0, 0x600998C4; sw zero, 0(t0)  /* LP_APM0_FUNC_CTRL */
    li      t0, 0x600B38C4; sw zero, 0(t0)  /* LP_APM_FUNC_CTRL */

    la      t0, g_c6_phy_up
    li      t1, 1
    sw      t1, 0(t0)

    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size hal_c6_phy_init, .-hal_c6_phy_init

    .section .text.hal_wifi_init, "ax", @progbits
    .globl hal_wifi_init
    .type hal_wifi_init, @function
hal_wifi_init:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    mv      s0, a0                          /* mac6 */

    /* Remember whether shared PHY was already up (e.g. BLE-ON re-init after deinit) */
    la      t0, g_c6_phy_up
    lw      s1, 0(t0)
    call    hal_c6_phy_init
    beqz    s1, .Lc6wi_wmac

    /* Shared PHY stayed up (BLE active): reset ONLY Wi-Fi BB (RST_WIFIBB bit 8),
     * re-init Wi-Fi BB regs atomically w.r.t. BLE ISR, re-enable phy_wifi_enable_set(1),
     * AGC/CCA, and strobe 0x600A702C[23] RX-gain latch! */
    li      s2, 0
    la      t0, g_c6_ble_up
    beqz    t0, .Lc6wi_bb_rst
    lw      t0, 0(t0)
    beqz    t0, .Lc6wi_bb_rst
    csrrci  s2, mstatus, 8
.Lc6wi_bb_rst:
    li      t0, (C6_MODEM_SYSCON + C6_MSYS_RST_CONF)
    lw      t1, 0(t0)
    ori     t1, t1, 0x100                   /* bit 8 = RST_WIFIBB ONLY */
    sw      t1, 0(t0)
    fence   iorw, iorw
    andi    t1, t1, -0x101
    sw      t1, 0(t0)
    fence   iorw, iorw
    call    _c6_wifi_bb_init
    li      t0, 0x600A981C
    lw      t1, 0(t0); ori t1, t1, 2; sw t1, 0(t0)
    beqz    s2, .Lc6wi_bb_done
    andi    s2, s2, 8
    csrs    mstatus, s2
.Lc6wi_bb_done:
    li      t0, ROM_C6_ENABLE_AGC;     jalr t0
    li      t0, ROM_C6_ENABLE_CCA;     jalr t0
    li      a0, 0; li a1, 0
    li      t0, ROM_C6_SET_CCA;        jalr t0
    li      t0, 0x600A0414; lw t1, 0(t0); ori t1, t1, 3; sw t1, 0(t0)
    li      a0, 0; call _c6_pbus_force_mode

.Lc6wi_wmac:
    /* 7. Wake ESP32-C6 WMAC & program full hal_init/mac_txrx_init/hal_he_init */
    mv      a0, s0
    call    hal_wifi_wmac_init

    /* Default channel 1 */
    li      a0, 1
    call    hal_wifi_set_channel

    li      a0, 0
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size hal_wifi_init, .-hal_wifi_init

/* ============================================================================
 * _c6_iq_est(void) -> a0 = I_DC (signed), a1 = Q_DC (signed)
 *   Triggers ESP32-C6 FE IQ/DC accumulator (0x600A0470..A0, 32 blocks).
 * ============================================================================ */
    .section .text._c6_cal_rxdco, "ax", @progbits
    .type _c6_iq_est, @function
_c6_iq_est:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    li      t0, 0x600A0470
    lw      t1, 0(t0); li t2, 0xF3FFFFFF; and t1, t1, t2; li t2, 0x04000000; or t1, t1, t2; sw t1, 0(t0)
    lw      t1, 4(t0); li t2, 0xFFE7FFFF; and t1, t1, t2; li t2, 0x00100000; or t1, t1, t2
    li      t2, 0xFFFE0003; and t1, t1, t2; ori t1, t1, (31 << 2); sw t1, 4(t0)
    ori     t1, t1, 1; sw t1, 4(t0)
    li      a0, 20; li t2, ROM_C6_ETS_DELAY_US; jalr t2
    li      t0, 0x600A0470
    lw      t1, 4(t0); ori t1, t1, 2; sw t1, 4(t0)
    li      t2, 100000
1:  lw      t1, 0x30(t0)
    slli    t3, t1, 15
    bltz    t3, 2f
    addi    t2, t2, -1
    bnez    t2, 1b
2:  lw      a0, 0x18(t0)
    lw      a1, 0x1C(t0)
    lw      t1, 4(t0); andi t1, t1, -4; sw t1, 4(t0)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* _c6_pbus_wr(a0=block, a1=stage, a2=val): calls Mask ROM rom_pbus_force_test (0x400012FC) */
    .type _c6_pbus_wr, @function
_c6_pbus_wr:
    li      t0, 0x400012FC
    jr      t0

/* _c6_apply_pbus_dco(a0=i1, a1=q1, a2=i2, a3=q2)
 *   Programs stage-1 & stage-2 RX DCO DACs directly via PBUS force_test (in debugmode). */
    .type _c6_apply_pbus_dco, @function
_c6_apply_pbus_dco:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    andi    s0, a0, 0x1FF
    andi    s1, a1, 0x1FF
    andi    s2, a2, 0x1FF
    andi    s3, a3, 0x1FF
    li      a0, 2; li a1, 1; mv a2, s0; call _c6_pbus_wr
    li      a0, 3; li a1, 1; mv a2, s1; call _c6_pbus_wr
    li      a0, 2; li a1, 2; mv a2, s2; call _c6_pbus_wr
    li      a0, 3; li a1, 2; mv a2, s3; call _c6_pbus_wr
    li      a0, 200; li t0, ROM_C6_ETS_DELAY_US; jalr t0
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* _c6_write_gain_mem_new(a0=w0, a1=w1, a2=w2, a3=idx): write Gain RAM (addr = 0x100 + idx)
 *   MUST clear bit 20 (0xFFE00000) because PBUS RAM writes (0x200..0x23B) leave bit 20 = 1! */
    .type _c6_write_gain_mem_new, @function
_c6_write_gain_mem_new:
    li      t0, 0x600A08C8
    sw      a0, 4(t0)                       /* 0x600A08CC */
    sw      a1, 8(t0)                       /* 0x600A08D0 */
    sw      a2, 12(t0)                      /* 0x600A08D4 */
    lw      t1, 0(t0)
    li      t2, 0xFFE00000
    and     t1, t1, t2
    slli    t3, a3, 11
    li      t2, 0x00080000
    add     t3, t3, t2
    or      t1, t1, t3
    sw      t1, 0(t0)                       /* 0x600A08C8 */
    ret

/* _c6_cal_rxdco(void):
 *   Enters PBUS debug mode (matching set_rx_gain_cal_dc_new), calibrates
 *   stage-1 (i1,q1) and stage-2 (i2,q2) RX DC offset DACs via HW IQ/DC
 *   estimator (0x600A0470..A0), and writes all 80 Wi-Fi RX gain RAM entries. */
    .type _c6_cal_rxdco, @function
_c6_cal_rxdco:
    addi    sp, sp, -48
    sw      ra, 44(sp)
    sw      s0, 40(sp)                      /* i1 */
    sw      s1, 36(sp)                      /* q1 */
    sw      s2, 32(sp)                      /* i2 */
    sw      s3, 28(sp)                      /* q2 */
    sw      s4, 24(sp)                      /* step */
    sw      s5, 20(sp)                      /* pol_i (1=pos slope, 0=neg) */
    sw      s6, 16(sp)                      /* pol_q (1=pos slope, 0=neg) */
    sw      s7, 12(sp)                      /* I_lo */
    sw      s8, 8(sp)                       /* Q_lo */
    sw      s9, 4(sp)

    /* Enter PBUS debug mode (ram_pbus_force_mode(1)) + enable RX/TX clocks */
    li      t0, ROM_C6_DISABLE_AGC; jalr t0
    li      t0, 0x600A090C; lw t1, 0(t0); li t2, 0xF7FFFFFF; and t1, t1, t2; sw t1, 0(t0)
    li      t0, 0x600A0904; lw t1, 0(t0); ori t1, t1, 1; sw t1, 0(t0)
    li      t0, 0x40001310; jalr t0         /* rom_pbus_xpd_tx_off */
    li      t0, 0x40001308; jalr t0         /* rom_pbus_xpd_rx_off */
    /* ram_pbus_xpd_rx_on(0) */
    li      a0, 4; li a1, 1; li a2, 0;     call _c6_pbus_wr
    li      a0, 4; li a1, 2; li a2, 1;     call _c6_pbus_wr
    li      a0, 5; li a1, 1; li a2, 0;     call _c6_pbus_wr
    li      a0, 0; li a1, 1; li a2, 0x40;  call _c6_pbus_wr
    li      a0, 0; li a1, 2; li a2, 0xBF;  call _c6_pbus_wr
    li      a0, 1; li a1, 1; li a2, 0x189; call _c6_pbus_wr
    li      a0, 1; li a1, 2; li a2, 0;     call _c6_pbus_wr
    li      a0, 1; li t0, 0x40001394; jalr t0  /* set_rxclk_en(1) */
    li      a0, 1; li t0, 0x40001390; jalr t0  /* set_txclk_en(1) */
    /* rx_pbus_reset(0): toggle PBUS(1,1) 0 -> 0x1C9 -> 0x189 */
    li      a0, 1; li a1, 1; li a2, 0;     call _c6_pbus_wr
    li      a0, 1; li a1, 1; li a2, 0x1C9; call _c6_pbus_wr
    li      a0, 1; li a1, 1; li a2, 0x189; call _c6_pbus_wr
    /* Set moderate RX BB gain via PBUS(1,2) = 0x10 (so stage 1 is visible without saturating) */
    li      a0, 1; li a1, 2; li a2, 0x10;  call _c6_pbus_wr

    /* Probe slope polarity of stage 1: (0x060 vs 0x1A0) */
    li      a0, 0x060; li a1, 0x060; li a2, 0x100; li a3, 0x100
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    mv      s7, a0                          /* I_lo */
    mv      s8, a1                          /* Q_lo */
    li      a0, 0x1A0; li a1, 0x1A0; li a2, 0x100; li a3, 0x100
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    slt     s5, s7, a0                      /* 1 if I_hi > I_lo (positive slope) */
    slt     s6, s8, a1                      /* 1 if Q_hi > Q_lo (positive slope) */

    /* Binary search stage 1 (i1, q1) */
    li      s0, 0x100
    li      s1, 0x100
    li      s2, 0x100
    li      s3, 0x100
    li      s4, 0x80
.Lcal_s1:
    mv      a0, s0; mv a1, s1; mv a2, s2; mv a3, s3
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    slti    t0, a0, 0
    xor     t0, t0, s5
    bnez    t0, 1f
    add     s0, s0, s4
    j       2f
1:  sub     s0, s0, s4
2:  slti    t0, a1, 0
    xor     t0, t0, s6
    bnez    t0, 3f
    add     s1, s1, s4
    j       4f
3:  sub     s1, s1, s4
4:  srli    s4, s4, 1
    bnez    s4, .Lcal_s1

    /* Raise RX BB gain for stage 2 fine calibration: PBUS(1,2) = 0x1C0 */
    li      a0, 1; li a1, 2; li a2, 0x1C0; call _c6_pbus_wr
    mv      a0, s0; mv a1, s1; li a2, 0x060; li a3, 0x060
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    mv      s7, a0
    mv      s8, a1
    mv      a0, s0; mv a1, s1; li a2, 0x1A0; li a3, 0x1A0
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    slt     s5, s7, a0
    slt     s6, s8, a1

    /* Binary search stage 2 (i2, q2) */
    li      s4, 0x80
.Lcal_s2:
    mv      a0, s0; mv a1, s1; mv a2, s2; mv a3, s3
    call    _c6_apply_pbus_dco
    call    _c6_iq_est
    slti    t0, a0, 0
    xor     t0, t0, s5
    bnez    t0, 1f
    add     s2, s2, s4
    j       2f
1:  sub     s2, s2, s4
2:  slti    t0, a1, 0
    xor     t0, t0, s6
    bnez    t0, 3f
    add     s3, s3, s4
    j       4f
3:  sub     s3, s3, s4
4:  srli    s4, s4, 1
    bnez    s4, .Lcal_s2

    /* Clamp calibrated DCO DAC values to 9-bit range (0..0x1FF) */
    li      t0, 0x1FF
    and     s0, s0, t0; and s1, s1, t0; and s2, s2, t0; and s3, s3, t0

    /* Write calibrated (s0,s1,s2,s3) into all 80 Wi-Fi RX gain entries (0x00..0x4F)
     * while in PBUS debugmode with RX/TX clocks enabled (matching wr_rx_gain_mem!) */
    li      s4, 0
.Lcal_wr:
    la      t0, g_c6_phy_gain_tbl
    slli    t1, s4, 4
    add     t0, t0, t1
    lw      t5, 8(t0)                       /* orig_w1 */
    lw      t6, 12(t0)                      /* orig_w2 */
    li      t3, 0x1EE6
    slli    t4, s1, 13; or t3, t3, t4
    slli    t4, s3, 22; or t3, t3, t4
    slli    t4, s0, 31; or t3, t3, t4       /* w0 */
    li      t4, 0xFFFE0000
    and     t5, t5, t4
    srli    t4, s0, 1;  or t5, t5, t4
    slli    t4, s2, 8;  or t5, t5, t4       /* w1 */
    mv      a0, t3; mv a1, t5; mv a2, t6; mv a3, s4
    call    _c6_write_gain_mem_new
    addi    s4, s4, 1
    li      t0, 0x50
    bltu    s4, t0, .Lcal_wr

    /* Exit PBUS debugmode (matching wr_rx_gain_mem + ram_pbus_force_mode(0)) */
    li      a0, 0; li t0, 0x40001394; jalr t0  /* set_rxclk_en(0) */
    li      a0, 0; li t0, 0x40001390; jalr t0  /* set_txclk_en(0) */
    li      a0, 1; li a1, 2; li a2, 0; call _c6_pbus_wr
    li      t0, 0x600A0904; lw t1, 0(t0); andi t1, t1, -2; sw t1, 0(t0)
    li      t0, 0x600A090C; lw t1, 0(t0); li t2, 0x08000000; or t1, t1, t2; sw t1, 0(t0)
    li      t0, ROM_C6_PBUS_WORKMODE; jalr t0
    li      t0, ROM_C6_ENABLE_AGC;    jalr t0

    lw      s9, 4(sp)
    lw      s8, 8(sp)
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
    .size _c6_cal_rxdco, .-_c6_cal_rxdco

/* ============================================================================
 * void hal_wifi_wmac_init(const u8 *mac6)
 *   Full ESP32-C6 WMAC init matching hal_init + mac_txrx_init + hal_he_init
 *   + mac_last_rxbuf_init + hal_sniffer_enable + hal_mac_rx_enable.
 * ============================================================================ */
    .section .text.hal_wifi_wmac_init, "ax", @progbits
    .globl hal_wifi_wmac_init
    .type hal_wifi_wmac_init, @function
hal_wifi_wmac_init:
    /* Ensure ESP32-C6 APM filters are disabled so WMAC DMA can read/write HP SRAM */
    li      t0, 0x600990C4; sw zero, 0(t0)  /* HP_APM_FUNC_CTRL */
    li      t0, 0x600998C4; sw zero, 0(t0)  /* LP_APM0_FUNC_CTRL */
    li      t0, 0x600B38C4; sw zero, 0(t0)  /* LP_APM_FUNC_CTRL */

    /* Soft-reset WIFI_MAC peripheral (MODEM_SYSCON_RST_CONF 0x600A9810 bit 10 = RST_WIFIMAC) */
    li      t0, (C6_MODEM_SYSCON + C6_MSYS_RST_CONF)
    lw      t1, 0(t0)
    ori     t1, t1, 0x400
    sw      t1, 0(t0)
    fence   iorw, iorw
    andi    t1, t1, -0x401
    sw      t1, 0(t0)
    fence   iorw, iorw

    /* Wake WMAC clock/power domain (hal_init: 0x600A4DDC |= 2, wait bit 0) */
    li      t0, 0x600A4DDC
    lw      t1, 0(t0)
    ori     t1, t1, 2
    sw      t1, 0(t0)
    li      t2, 100000
.Lc6i_wake:
    lw      t1, 0(t0)
    andi    t1, t1, 1
    bnez    t1, .Lc6i_awake
    addi    t2, t2, -1
    bnez    t2, .Lc6i_wake
.Lc6i_awake:
    li      t0, (C6_WMAC_BASE + C6_WMAC_INT_EN)
    sw      zero, 0(t0)
    li      t0, (C6_WMAC_BASE + C6_WMAC_INT_CLR)
    li      t1, -1
    sw      t1, 0(t0)

    /* Program WMAC MAC0 address (0x600A405C/+0x60) and save for WMAC soft-reset recovery */
    la      t4, g_c6_mac
    lbu     t1, 0(a0); sb t1, 0(t4)
    lbu     t1, 1(a0); sb t1, 1(t4)
    lbu     t1, 2(a0); sb t1, 2(t4)
    lbu     t1, 3(a0); sb t1, 3(t4)
    lbu     t1, 4(a0); sb t1, 4(t4)
    lbu     t1, 5(a0); sb t1, 5(t4)
    li      t0, C6_WMAC_BASE
    lbu     t1, 0(a0)
    lbu     t2, 1(a0); slli t2, t2, 8;  or t1, t1, t2
    lbu     t2, 2(a0); slli t2, t2, 16; or t1, t1, t2
    lbu     t2, 3(a0); slli t2, t2, 24; or t1, t1, t2
    sw      t1, C6_WMAC_MAC0_LO(t0)
    lbu     t1, 4(a0)
    lbu     t2, 5(a0); slli t2, t2, 8;  or t1, t1, t2
    li      t3, 0x00010000                  /* enable MAC0 */
    or      t1, t1, t3
    sw      t1, C6_WMAC_MAC0_HI(t0)

    /* Initialize 8-slot circular RX DMA descriptor ring (C6 14-bit fields: owner | (size<<14) | size!) */
    la      t1, g_c6_rx_desc
    la      t2, g_c6_rx_bufs
    li      t3, 0
    li      t4, (0x80000000 | (C6_RX_BUF_SIZE << 14) | C6_RX_BUF_SIZE)
.Lc6i_ring:
    sw      t4, 0(t1)
    sw      t2, 4(t1)
    addi    t5, t3, 1
    li      t6, C6_RX_DESC_CNT
    bltu    t5, t6, .Lc6i_nx
    la      t5, g_c6_rx_desc                /* wrap to desc[0] */
    j       .Lc6i_st
.Lc6i_nx:
    addi    t5, t1, 12
.Lc6i_st:
    sw      t5, 8(t1)
    addi    t1, t1, 12
    li      t6, C6_RX_BUF_SIZE
    add     t2, t2, t6
    addi    t3, t3, 1
    li      t6, C6_RX_DESC_CNT
    bltu    t3, t6, .Lc6i_ring

    la      t1, g_c6_rx_idx
    sw      zero, 0(t1)
    la      t1, g_c6_last_bfl
    sw      zero, 0(t1)
    la      t1, g_c6_tx_stall
    sw      zero, 0(t1)

    /* C6 mac_txrx_init + hal_init (exact sequence from hal_mac.o) */
    li      t3, 0x600A4C8C
    lw      t1, 0(t3); li t2, 0x9081B200; or t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4C98
    lw      t1, 0(t3); andi t1, t1, -9; sw t1, 0(t3)
    /* Promiscuous RX filter bits [31:16] on 0x0F8/0x0FC/0x104 (hal_sniffer_rx_set_promis) */
    li      t2, 0x0000FFFF
    li      t3, 0xFFFF0000
    lw      t1, 0x0F8(t0); and t1, t1, t2; or t1, t1, t3; sw t1, 0x0F8(t0)
    lw      t1, 0x0FC(t0); and t1, t1, t2; or t1, t1, t3; sw t1, 0x0FC(t0)
    lw      t1, 0x100(t0); and t1, t1, t2; sw t1, 0x100(t0)
    lw      t1, 0x104(t0); and t1, t1, t2; or t1, t1, t3; sw t1, 0x104(t0)
    lw      t1, 0x110(t0); ori t1, t1, 0x11; sw t1, 0x110(t0)
    lw      t1, 0x114(t0); li t2, 0xF00FFFFF; and t1, t1, t2; li t2, 0x81B00000; or t1, t1, t2; sw t1, 0x114(t0)
    li      t3, 0x600A4C9C; lw t1, 0(t3); ori t1, t1, 3; sw t1, 0(t3)
    /* hal_he_set_mac_delay (default 0) */
    li      t3, 0x600A4C58
    lw      t1, 0(t3); li t2, 0x80000000; and t1, t1, t2; li t2, 0x0BD19D47; or t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4C54
    lw      t1, 0(t3); li t2, 0x800003FF; and t1, t1, t2; li t2, 0x29E94000; or t1, t1, t2; sw t1, 0(t3)
    /* hal_he_set_bbrxhung_time(0) + bits 31:30 */
    li      t3, 0x600A4C1C
    lw      t1, 0(t3); li t2, 0xFFFFF000; and t1, t1, t2; li t2, 0xC0000011; or t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4C20; lw t1, 0(t3); li t2, 0xFFFFF000; and t1, t1, t2; ori t1, t1, 240; sw t1, 0(t3)
    li      t3, 0x600A4C24; lw t1, 0(t3); li t2, 0xFFFFF000; and t1, t1, t2; ori t1, t1, 240; sw t1, 0(t3)
    li      t3, 0x600A4CA4; lw t1, 0(t3); andi t1, t1, -241; ori t1, t1, 64; sw t1, 0(t3)
    /* mac_txrx_init: 0x600A4C60 |= 0xFFFF0000, 0x600A4308 |= 2, disable RX during setup */
    li      t3, 0x600A4C60; lw t1, 0(t3); li t2, 0xFFFF0000; or t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4308; lw t1, 0(t3); ori t1, t1, 2; sw t1, 0(t3)
    lw      t1, C6_WMAC_RX_CTRL(t0); li t2, 0x7FFFFFFF; and t1, t1, t2; sw t1, C6_WMAC_RX_CTRL(t0)

    /* Configure RX policies (0x600A40D8..E4) matching real hal_init + STA/Scan:
     * IF0 (0x600A40D8): 0x0001C650 -> ABORT_GROUP=0 (pass bcast/ARP!) | PASS_BEACON(bit4)
     *   | RECV_MGMT/DATA_NOT_CHECK_BSSID(bit6,10) | AUTOACK enabled for our MAC0! */
    li      t1, 0x0001C650
    sw      t1, 0x0D8(t0)
    li      t1, 0x0003C385
    sw      t1, 0x0DC(t0)
    sw      t1, 0x0E0(t0)
    sw      t1, 0x0E4(t0)

    /* mac_rxbuf_init: 0x600A407C &= ~0xFF, RX_BASE = g_c6_rx_desc */
    lw      t1, 0x7C(t0); andi t1, t1, -0x100; sw t1, 0x7C(t0)
    la      t1, g_c6_rx_desc
    sw      t1, C6_WMAC_RX_BASE(t0)

    /* hal_he_init core + tail regs (exact sequence from hal_mac_ctl.o) */
    li      t3, 0x600A4C80
    lw      t1, 0(t3); li t2, 0x3FFFF007; and t1, t1, t2; li t2, 0xBE0; or t1, t1, t2; sw t1, 0(t3)
    lw      t1, 0x10C(t0); li t2, 0xFFF3FFFF; and t1, t1, t2; li t2, 0x00080000; or t1, t1, t2; sw t1, 0x10C(t0)
    lw      t1, 0x048(t0); andi t1, t1, -0xFD; ori t1, t1, 0xF0; sw t1, 0x048(t0)
    li      t3, 0x600A4C2C; lw t1, 0(t3); li t2, 0xFFFFEFFF; and t1, t1, t2; sw t1, 0(t3)
    /* Zero HE table 0x600A55F0..0x600A57CC */
    li      t3, 0x600A55F0
    li      t4, 0x600A57D0
.Lc6i_he0:
    sw      zero, 0(t3)
    addi    t3, t3, 4
    bltu    t3, t4, .Lc6i_he0
    li      t3, 0x600A4C98; lw t1, 0(t3); ori t1, t1, 4; sw t1, 0(t3)
    li      t3, 0x600A4CBC; lw t1, 0(t3); li t2, 0x80000000; or t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4C88; lw t1, 0(t3); ori t1, t1, 3; sw t1, 0(t3)
    lw      t1, 0x2D4(t0); li t2, 0x3FFFFFFF; and t1, t1, t2; li t2, 0x40000000; or t1, t1, t2; sw t1, 0x2D4(t0)
    li      t3, 0x600A4400; lw t1, 0(t3); li t2, 0xFFFFFC0F; and t1, t1, t2
    li      t2, 0x00020350; or t1, t1, t2; sw t1, 0(t3) /* hal_set_tx_min_pwr(-11) + bit17 */
    lw      t1, 0x020(t0); li t2, 0xFFFEFEFF; and t1, t1, t2; sw t1, 0x020(t0)

    /* Disable mac_last_rxbuf emergency filter (0x600A411C=0, 0x600A4098 bit27=0) */
    sw      zero, 0x11C(t0)
    lw      t1, 0x098(t0); li t2, 0xF7FF0000; and t1, t1, t2; ori t1, t1, 0x101; sw t1, 0x098(t0)

    /* hal_mac_init + hal_crypto_disable (0x600A4800..14 = 0 so pure-RV32 CCMP decrypts unicast!) */
    li      t3, 0x600A4C00; lw t1, 0(t3); andi t1, t1, -0xF1; sw t1, 0(t3)
    li      t3, 0x600A4CA8; lw t1, 0(t3); li t2, 0xFF00EFFF; and t1, t1, t2; sw t1, 0(t3)
    li      t3, 0x600A4800
    sw      zero, 0(t3); sw zero, 4(t3); sw zero, 8(t3); sw zero, 12(t3); sw zero, 16(t3); sw zero, 20(t3)
    /* hal_mac_disable_low_rate */
    li      t3, 0x600A4440
    li      t1, 0x00090A0B; sw t1, 0x00(t3); sw t1, 0x0C(t3)
    li      t1, 0x00050100; sw t1, 0x04(t3); sw t1, 0x10(t3)
    /* hal_attenna_init: TXQ0..7 CTRL2 (0x600A54BC - 0x74*i) bit 5 = 1, bits 4:0 = 0 + 0x600A42CC */
    li      t3, 0x600A54BC
    li      t4, 8
.Lc6i_ant:
    lw      t1, 0(t3); andi t1, t1, -32; ori t1, t1, 0x20; sw t1, 0(t3)
    addi    t3, t3, -0x74
    addi    t4, t4, -1
    bnez    t4, .Lc6i_ant
    li      t3, 0x600A42CC; lw t1, 0(t3); andi t1, t1, -8; ori t1, t1, 0x20; sw t1, 0(t3)
    /* hal_coex_pti_init + rx_active/ack PTI + default PTI + hal_mac_tx_set_cca(0) */
    li      t3, 0x600A4DD8; lw t1, 0(t3); andi t1, t1, -16; ori t1, t1, 0x24; sw t1, 0(t3)
    li      t3, 0x600A42FC; lw t1, 0(t3); andi t1, t1, -256; ori t1, t1, 0x44; sw t1, 0(t3)
    li      t3, 0x600A4C5C; lw t1, 0(t3); li t2, 0x3FFFFFFF; and t1, t1, t2; sw t1, 0(t3)
    /* RX buffer config + RX DMA enable (bit 31 = RX_ENABLE; NO bit 27 hw_beacon_reload!) */
    lw      t1, 0x98(t0); li t2, 0xFFFF0000; and t1, t1, t2; ori t1, t1, 0x101; sw t1, 0x98(t0)
    li      t3, (C6_WMAC_BASE + C6_WMAC_INT_EN);  li t1, 0x19A879E0; sw t1, 0(t3)
    li      t3, (C6_WMAC_BASE + C6_WMAC_INT_CLR); li t1, -1;         sw t1, 0(t3)
    lw      t1, C6_WMAC_RX_CTRL(t0)
    li      t2, 0x80000000                  /* bit 31 = RX_ENABLE */
    or      t1, t1, t2
    sw      t1, C6_WMAC_RX_CTRL(t0)
    ori     t1, t1, 1                       /* pulse RX_DSCR_RELOAD once */
    sw      t1, C6_WMAC_RX_CTRL(t0)

    la      t1, g_c6_wifi_up
    li      t2, 1
    sw      t2, 0(t1)
    ret
    .size hal_wifi_wmac_init, .-hal_wifi_wmac_init

/* ============================================================================
 * u32 hal_wifi_poll_rx(u8 *frame_out, u32 cap)
 *   Checks next RX DMA descriptor; if HW cleared owner bit (bit 31 == 0),
 *   copies 802.11 frame (skipping 28B RX metadata header) into frame_out,
 *   returns descriptor to HW, and returns frame length.
 * ============================================================================ */
    .section .text.hal_wifi_poll_rx, "ax", @progbits
    .globl hal_wifi_poll_rx
    .type hal_wifi_poll_rx, @function
hal_wifi_poll_rx:
    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6r_none

    la      t0, g_c6_rx_idx
    lw      t1, 0(t0)                       /* idx 0..7 */
    li      a5, C6_RX_DESC_CNT
.Lc6r_scan:
    li      t2, 12
    mul     t2, t1, t2
    la      t3, g_c6_rx_desc
    add     t3, t3, t2                      /* desc ptr */
    fence   iorw, iorw
    lw      t4, 0(t3)                       /* ctrl word */
    /* IMPORTANT: ESP32-C6 WMAC RX DMA sets bit 30 (EOF) while keeping bit 31 set;
     * MUST test EOF (bit 30) BEFORE bit 31! */
    li      t5, (1 << 30)                   /* bit 30 (EOF) == 1 -> frame ready! */
    and     t5, t4, t5
    bnez    t5, .Lc6r_hit
    bltz    t4, .Lc6r_hw                    /* bit 31 (owner) == 1 -> still owned by HW */
    /* owner==0 && EOF==0: multi-descriptor fragment / error -> recycle immediately! */
    li      t5, (0x80000000 | (C6_RX_BUF_SIZE << 14) | C6_RX_BUF_SIZE)
    sw      t5, 0(t3)
    fence   iorw, iorw
.Lc6r_hw:
    addi    t1, t1, 1
    andi    t1, t1, (C6_RX_DESC_CNT - 1)
    addi    a5, a5, -1
    bnez    a5, .Lc6r_scan

    /* Check if WMAC RX DMA stalled (WDEVRX_BUF_FULLCNT delta OR RX_NEXT == 0) -> recover ring! */
    li      t2, 0x600A4360
    lw      t3, 0(t2)
    la      t4, g_c6_last_bfl
    lw      t5, 0(t4)
    bne     t3, t5, .Lc6r_bfl_upd
    li      t2, C6_WMAC_BASE
    lw      t3, C6_WMAC_RX_NEXT(t2)
    bnez    t3, .Lc6r_none
    j       .Lc6r_rec_ring
.Lc6r_bfl_upd:
    sw      t3, 0(t4)
.Lc6r_rec_ring:
    /* Pause RX_ENABLE before rewriting descriptors & RX_BASE, then reload & wait bit 0 clear */
    li      t2, C6_WMAC_BASE
    lw      t3, C6_WMAC_RX_CTRL(t2)
    li      t4, 0x7FFFFFFF
    and     t3, t3, t4
    sw      t3, C6_WMAC_RX_CTRL(t2)
    fence   iorw, iorw
    la      t2, g_c6_rx_desc
    li      t3, C6_RX_DESC_CNT
    li      t4, (0x80000000 | (C6_RX_BUF_SIZE << 14) | C6_RX_BUF_SIZE)
.Lc6r_rec_all:
    sw      t4, 0(t2)
    addi    t2, t2, 12
    addi    t3, t3, -1
    bnez    t3, .Lc6r_rec_all
    fence   iorw, iorw
    sw      zero, 0(t0)
    li      t2, C6_WMAC_BASE
    la      t3, g_c6_rx_desc
    sw      t3, C6_WMAC_RX_BASE(t2)
    li      t3, 0x80000001
    sw      t3, C6_WMAC_RX_CTRL(t2)
    li      t4, 4096
.Lc6r_rec_wt:
    lw      t3, C6_WMAC_RX_CTRL(t2)
    andi    t3, t3, 1
    beqz    t3, .Lc6r_none
    addi    t4, t4, -1
    bnez    t4, .Lc6r_rec_wt
    j       .Lc6r_none

.Lc6r_hit:
    lw      t6, 4(t3)                       /* buf_ptr (92B Wi-Fi 6 HW metadata + 802.11 MPDU) */
    lbu     t5, 84(t6)                      /* rx_buf[0x54]: MPDU len lo (includes 4B FCS) */
    lbu     t4, 85(t6)                      /* rx_buf[0x55]: bits 5:0 = MPDU len hi */
    andi    t4, t4, 0x3F
    slli    t4, t4, 8
    or      t5, t5, t4
    li      t4, 16
    bltu    t5, t4, .Lc6r_recycle
    addi    t5, t5, -4                      /* strip 4-byte FCS */
    bleu    t5, a1, .Lc6r_cl
    mv      t5, a1
.Lc6r_cl:
    addi    t6, t6, 92                      /* skip 92-byte (0x5C) ESP32-C6 RX HW metadata */
    li      a2, 0
.Lc6r_cp:
    bgeu    a2, t5, .Lc6r_done_cp
    add     a3, t6, a2; lbu a4, 0(a3)
    add     a3, a0, a2; sb  a4, 0(a3)
    addi    a2, a2, 1
    j       .Lc6r_cp
.Lc6r_done_cp:
    /* Recycle descriptor back to circular HW ring + clear any pending WMAC watchdog/IRQ flags */
    li      t4, (0x80000000 | (C6_RX_BUF_SIZE << 14) | C6_RX_BUF_SIZE)
    sw      t4, 0(t3)
    fence   iorw, iorw
    li      t4, (C6_WMAC_BASE + C6_WMAC_INT_CLR)
    li      a2, -1
    sw      a2, 0(t4)
    addi    t1, t1, 1
    andi    t1, t1, (C6_RX_DESC_CNT - 1)
    sw      t1, 0(t0)
    mv      a0, t5
    ret

.Lc6r_recycle:
    li      t4, (0x80000000 | (C6_RX_BUF_SIZE << 14) | C6_RX_BUF_SIZE)
    sw      t4, 0(t3)
    fence   iorw, iorw
    addi    t1, t1, 1
    andi    t1, t1, (C6_RX_DESC_CNT - 1)
    sw      t1, 0(t0)
.Lc6r_none:
    /* Clear WMAC watchdog bit (0x800) if latched while RX ring is idle */
    li      t2, (C6_WMAC_BASE + C6_WMAC_INT_CLR)
    li      t3, 0x00000800
    sw      t3, 0(t2)
    li      a0, 0
    ret
    .size hal_wifi_poll_rx, .-hal_wifi_poll_rx

/* ============================================================================
 * i32 hal_wifi_tx_raw(const u8 *frame, u32 len)
 *   Copies raw 802.11 frame to DMA TX buffer, programs TXQ0 EDCA/CTRL2/HTSIG/
 *   PLCP1/PTI/DUR/PLCP0, and triggers TXQ0 enable (bits 31:30 of 0x600A4D6C).
 * ============================================================================ */
    .section .text.hal_wifi_tx_raw, "ax", @progbits
    .globl hal_wifi_tx_raw
    .type hal_wifi_tx_raw, @function
hal_wifi_tx_raw:
    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6t_err
    li      t0, 1556
    bgtu    a1, t0, .Lc6t_err

    /* Wait briefly (~3 ms) for previous TXQ0 frame so Wi-Fi never blocks LoRa RX/TX.
     * On persistent TXQ0/BB stall (3 consecutive busy timeouts), disarm TXQ0 and run a
     * full PHY/channel/WMAC recovery instead of calling bare FE_TXRX_RESET. */
    li      t5, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP0)
    li      t4, 0xC0000000
    li      t3, 80000
.Lc6t_wait:
    lw      t2, 0(t5)
    and     t2, t2, t4
    beqz    t2, .Lc6t_idle
    addi    t3, t3, -1
    bnez    t3, .Lc6t_wait
    la      t0, g_c6_tx_stall
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    li      t2, 2
    bltu    t1, t2, .Lc6t_err
    sw      zero, 0(t0)
    /* Persistent TXQ0/BB freeze recovery via shared hal_wifi_recover */
    addi    sp, sp, -16
    sw      ra, 12(sp); sw a0, 8(sp); sw a1, 4(sp)
    call    hal_wifi_recover
    lw      a1, 4(sp); lw a0, 8(sp); lw ra, 12(sp)
    addi    sp, sp, 16
    j       .Lc6t_copy
.Lc6t_idle:
    la      t0, g_c6_tx_stall
    sw      zero, 0(t0)

.Lc6t_copy:
    /* ESP32-C6 Wi-Fi 6 TX DMA buffer requires an 8-byte TX entry header before the 802.11 MPDU:
     *   word0 = (mpdu_len & 0x3FFF) | (1 << 24) [single=1], word1 = 0 [htc=0],
     *   followed by 802.11 frame at +8 and 4 zero FCS bytes at +8+len. */
    la      t1, g_c6_tx_buf
    addi    t5, a1, 4                       /* t5 = mpdu_len = len + 4 */
    li      t4, 0x01000000                  /* bit 24 = single MPDU */
    or      t3, t5, t4
    sw      t3, 0(t1)
    sw      zero, 4(t1)
    addi    t1, t1, 8
    li      t2, 0
.Lc6t_cp:
    bgeu    t2, a1, .Lc6t_fcs
    add     t3, a0, t2; lbu t4, 0(t3)
    add     t3, t1, t2; sb  t4, 0(t3)
    addi    t2, t2, 1
    j       .Lc6t_cp

.Lc6t_fcs:
    /* Zero 4-byte FCS space appended by WMAC hardware */
    add     t3, t1, a1
    sb      zero, 0(t3); sb zero, 1(t3); sb zero, 2(t3); sb zero, 3(t3)

    /* TX DMA descriptor (C6 14-bit fields: total_len = mpdu_len + 8 = len + 12) */
    la      t0, g_c6_tx_desc
    la      t1, g_c6_tx_buf
    addi    t2, t5, 8                       /* t2 = len + 12 (8B entry hdr + frame + 4B FCS) */
    slli    t3, t2, 14
    or      t3, t3, t2
    li      t4, 0xC0000000
    or      t3, t3, t4
    sw      t3, 0(t0)
    sw      t1, 4(t0)
    sw      zero, 8(t0)
    fence   iorw, iorw

    /* Clear previous TXQ0 state & program EDCA/TXPWR/CTRL2/PLCP1/PTI/DUR (verified from hal_mac_tx.o) */
    li      t6, 0x600A4CAC; li t3, 0x00010001; sw t3, 0(t6)
    li      t6, 0x600A4CB4; lw t3, 0(t6); ori t3, t3, 1; sw t3, 0(t6)
    li      t6, 0x600A4D64; lw t3, 0(t6); andi t3, t3, -9; sw t3, 0(t6)
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_EDCA)
    li      t3, 0x8200FFFF; sw t3, 0(t6)            /* PTI=8, AIFS=2, CW=15, TIMEOUT=0xFFF */
    li      t6, 0x600A54AC
    li      t3, 0x14141414; sw t3, 0(t6)            /* TXQ0_TXPWR: +20 dBm (0x14, signed 6-bit dBm!) */
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_CTRL2)
    li      t3, 0x00400024; sw t3, 0(t6)            /* mac_tx_set_len(1<<22 | 4) | ant bit5 */
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_HTSIG)
    sw      zero, 0(t6)
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP1)
    li      t3, 0x0FFF; and t3, t5, t3; sw t3, 0(t6) /* legacy 1 Mbps DSSS, mpdu_len = len+4 */
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_PTI)
    li      t3, 0x00888880; sw t3, 0(t6)
    /* DUR from frame[2..3] (default 0x013A if 0) */
    lbu     t3, 2(a0); lbu t4, 3(a0); slli t4, t4, 8; or t3, t3, t4
    bnez    t3, .Lc6t_dur
    li      t3, 0x013A
.Lc6t_dur:
    slli    t4, t3, 16; or t3, t3, t4
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_DUR)
    sw      t3, 0(t6)

    /* PLCP0 (0x600A4D6C): desc[19:0] | 0x00600000 (mac_tx_set_plcp0) | (0x01000000 if unicast -> expect ACK) | enable(31:30) */
    li      t3, 0x000FFFFF
    and     t3, t0, t3
    li      t4, 0x02600000
    lbu     t2, 4(a0)
    andi    t2, t2, 1
    bnez    t2, .Lc6t_mcast
    li      t4, 0x01600000
.Lc6t_mcast:
    or      t3, t3, t4
    li      t6, (C6_WMAC_BASE + C6_WMAC_TXQ0_PLCP0)
    sw      t3, 0(t6)
    fence   iorw, iorw
    /* Arm TXQ0 natively (no CCA disable hack!) */
    li      t4, 0xC0000000
    or      t3, t3, t4
    sw      t3, 0(t6)
    fence   iorw, iorw
    li      a0, 0
    ret
.Lc6t_err:
    li      a0, -1
    ret
    .size hal_wifi_tx_raw, .-hal_wifi_tx_raw

/* ============================================================================
 * void hal_wifi_recover(void)
 *   Full Wi-Fi BB + (BLE-off FE/PBUS) + WMAC recovery without dropping STA
 *   association or IP:
 *   1. TXQ0 abort + WMAC quiesce + disable AGC & phy_wifi_enable_set(0).
 *   2. When BLE off: force_txrx_off(1) + pbus_clear_reg + fe_txrx_reset.
 *   3. Pulse RST_WIFIBB (bit 8, BLE-safe!) + _c6_wifi_bb_init + phy_wifi_enable_set(1).
 *   4. Re-init WMAC + restore BSSID + retune channel + restore AGC/CCA/DAC/RX-latch.
 * ============================================================================ */
    .section .text.hal_wifi_recover, "ax", @progbits
    .globl hal_wifi_recover
    .type hal_wifi_recover, @function
hal_wifi_recover:
    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6rec_ret
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)                      /* BLE active flag */
    sw      s1, 20(sp)                      /* saved mstatus */

    call    _c6_txq0_abort
    call    _c6_mac_quiesce
    li      t0, 0x600A981C
    lw      t1, 0(t0); andi t1, t1, -3; sw t1, 0(t0)
    li      t0, ROM_C6_DISABLE_AGC;    jalr t0

    li      s0, 0
    li      s1, 0
    la      t0, g_c6_ble_up
    beqz    t0, .Lc6rec_ble_off
    lw      s0, 0(t0)
    bnez    s0, .Lc6rec_ble_on
.Lc6rec_ble_off:
    li      a0, 1
    call    _c6_force_txrx_off
    call    _c6_pbus_clear_reg
    li      t0, ROM_C6_FE_TXRX_RESET;  jalr t0
    j       .Lc6rec_bb
.Lc6rec_ble_on:
    csrrci  s1, mstatus, 8
.Lc6rec_bb:
    /* Pulse RST_WIFIBB (0x600A9810 bit 8 ONLY — safe when BLE is ON) */
    li      t0, (C6_MODEM_SYSCON + C6_MSYS_RST_CONF)
    lw      t1, 0(t0)
    ori     t1, t1, 0x100
    sw      t1, 0(t0)
    fence   iorw, iorw
    andi    t1, t1, -0x101
    sw      t1, 0(t0)
    fence   iorw, iorw
    call    _c6_wifi_bb_init
    li      t0, 0x600A981C
    lw      t1, 0(t0); ori t1, t1, 2; sw t1, 0(t0)
    bnez    s0, .Lc6rec_ble_unmask
    li      a0, 0
    call    _c6_force_txrx_off
    j       .Lc6rec_wmac
.Lc6rec_ble_unmask:
    andi    s1, s1, 8
    csrs    mstatus, s1
.Lc6rec_wmac:
    la      a0, g_c6_mac
    call    hal_wifi_wmac_init
    la      t0, g_c6_bssid_set
    lw      t0, 0(t0)
    beqz    t0, 1f
    la      a0, g_c6_bssid
    call    hal_wifi_set_bssid
1:  la      t0, g_c6_wifi_ch
    lw      a0, 0(t0)
    bnez    a0, 2f
    li      a0, 1
2:  call    hal_wifi_set_channel
    bnez    s0, .Lc6rec_pbus_ble
    li      t0, ROM_C6_PBUS_WORKMODE;  jalr t0
    j       .Lc6rec_fin
.Lc6rec_pbus_ble:
    li      a0, 0
    call    _c6_pbus_force_mode
.Lc6rec_fin:
    li      t0, ROM_C6_ENABLE_AGC;     jalr t0
    li      t0, ROM_C6_ENABLE_CCA;     jalr t0
    li      a0, 0; li a1, 0; li t0, ROM_C6_SET_CCA; jalr t0
    li      t0, 0x600A0414; lw t1, 0(t0); ori t1, t1, 3; sw t1, 0(t0)
    la      t0, g_c6_tx_stall
    sw      zero, 0(t0)

    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
.Lc6rec_ret:
    ret
    .size hal_wifi_recover, .-hal_wifi_recover

/* ============================================================================
 * void hal_wifi_deinit(void)
 *   Cleanly quiesces TXQ0 & WMAC, zeroes WMAC coex PTI so BLE is never starved,
 *   clears BSSID/interrupts/phy_wifi_enable_set(0), and when BLE is inactive runs
 *   full phy_close_rf_ shutdown so a subsequent hal_wifi_init() does a clean cold
 *   bringup. Safe to call repeatedly (idempotent).
 * ============================================================================ */
    .section .text.hal_wifi_deinit, "ax", @progbits
    .globl hal_wifi_deinit
    .type hal_wifi_deinit, @function
hal_wifi_deinit:
    addi    sp, sp, -16
    sw      ra, 12(sp)

    la      t0, g_c6_wifi_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6d_chk_phy

    call    _c6_txq0_abort
    call    _c6_mac_quiesce
    li      t0, C6_WMAC_BASE
    lw      t1, C6_WMAC_RX_CTRL(t0)
    li      t2, 0x7FFFFFFF                  /* hal_mac_rx_disable: clear bit 31 */
    and     t1, t1, t2
    sw      t1, C6_WMAC_RX_CTRL(t0)
    li      t3, 0x600A4308                  /* WMAC RX DMA stop/flush */
    lw      t1, 0(t3); ori t1, t1, 1; sw t1, 0(t3)
    /* Zero WMAC coex PTI so idle Wi-Fi cannot starve BLE slots */
    li      t3, 0x600A4DD8
    lw      t1, 0(t3); andi t1, t1, -16; sw t1, 0(t3)
    li      t3, 0x600A42FC
    lw      t1, 0(t3); andi t1, t1, -256; sw t1, 0(t3)
    /* Mask & clear WMAC IRQs + clear BSSID0 */
    li      t3, (C6_WMAC_BASE + C6_WMAC_INT_EN);  sw zero, 0(t3)
    li      t3, (C6_WMAC_BASE + C6_WMAC_INT_CLR); li t1, -1; sw t1, 0(t3)
    sw      zero, C6_WMAC_BSSID0_LO(t0)
    sw      zero, C6_WMAC_BSSID0_HI(t0)
    la      t1, g_c6_bssid_set; sw zero, 0(t1)
    la      t1, g_c6_tx_stall;  sw zero, 0(t1)
    /* phy_wifi_enable_set(0) */
    li      t3, 0x600A981C
    lw      t1, 0(t3); andi t1, t1, -3; sw t1, 0(t3)

.Lc6d_chk_phy:
    /* Do not close shared 2.4 GHz RF/PA if BLE is still active or PHY already down! */
    la      t0, g_c6_ble_up
    beqz    t0, .Lc6d_chk_up
    lw      t0, 0(t0)
    bnez    t0, .Lc6d_skip_pa
.Lc6d_chk_up:
    la      t0, g_c6_phy_up
    lw      t0, 0(t0)
    beqz    t0, .Lc6d_skip_pa
    /* Full phy_close_rf_ sequence (libphy.a) */
    li      t0, 0x600A00C0
    lw      t1, 0(t0); li t2, 0x04000000; or t1, t1, t2; sw t1, 0(t0)
    li      a0, 2; li t0, ROM_C6_ETS_DELAY_US; jalr t0
    li      a0, 1; call _c6_force_txrx_off
    li      t0, ROM_C6_DISABLE_AGC;    jalr t0
    li      t0, ROM_C6_PHY_CLOSE_PA;   jalr t0
    li      a0, 0x67; li a1, 1; li a2, 2; li a3, 6
    li      t0, ROM_C6_CHIP_I2C_WR;    jalr t0
    li      t0, 0x600B0154
    lw      t1, 0(t0); li t2, 0x0FFFFFFF; and t1, t1, t2; sw t1, 0(t0)
    li      a0, 1; li t0, ROM_C6_PHY_BBPLL_CAL; jalr t0
    la      t0, g_c6_phy_up
    sw      zero, 0(t0)
.Lc6d_skip_pa:
    la      t0, g_c6_wifi_up
    sw      zero, 0(t0)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_wifi_deinit, .-hal_wifi_deinit

    .section .text.hal_wifi_diag, "ax", @progbits
    .globl hal_wifi_diag
    .type hal_wifi_diag, @function
hal_wifi_diag:
    /* a0 = u32 out[6]: [0]=TXQ0_PLCP0, [1]=TXQ0_ERR_STAT, [2]=TX_COMPLETE,
     * [3]=RX_BUF_FULLCNT, [4]=RX_NEXT, [5]=RX_LAST */
    li      t0, 0x600A4D6C
    lw      t1, 0(t0)
    sw      t1, 0(a0)
    li      t0, 0x600A54E8
    lw      t1, 0(t0)
    sw      t1, 4(a0)
    li      t0, 0x600A4CB8
    lw      t1, 0(t0)
    sw      t1, 8(a0)
    li      t0, 0x600A4360
    lw      t1, 0(t0)
    sw      t1, 12(a0)
    li      t0, C6_WMAC_BASE
    lw      t1, 0x88(t0)
    sw      t1, 16(a0)
    lw      t1, 0x8C(t0)
    sw      t1, 20(a0)
    ret
    .size hal_wifi_diag, .-hal_wifi_diag
