/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 Hardware RNG, SPI NOR Flash HAL
 * (IRAM ROM Trampoline + QEMU Sim), Partition Discovery & Dual-Slot otadata
 *
 * Peripherals & ROM API (verified against esp32c6 PAC & esp-rom-sys-0.1.5):
 *   LP_PERI                     = 0x600B2800 (+0x00 CLK_EN, +0x08 RNG_DATA)
 *   esp_rom_spiflash_erase_sector = 0x40000144 (u32 sector_num) -> i32 (0=ok)
 *   esp_rom_spiflash_write        = 0x4000014C (u32 dst, const u32 *src, u32 len) -> i32
 *   esp_rom_spiflash_read         = 0x40000150 (u32 src, u32 *dst, u32 len) -> i32
 *   esp_rom_spiflash_unlock       = 0x40000154 (void) -> i32
 *
 * Exports:
 *   hal_rng_fill(u8 *buf, u32 len)
 *   hal_read_batt_mv(void) -> u32
 *   hal_flash_read(u32 addr, u8 *dst, u32 len) -> u32 (0=ok)
 *   hal_flash_write(u32 addr, const u8 *src, u32 len) -> u32 (0=ok)
 *   hal_flash_erase_sector(u32 addr) -> u32 (0=ok)
 *   hal_esp_ota_crc32(u32 seq) -> u32
 *   hal_esp_ota_init(void) -> u32 booted_slot
 *   hal_esp_ota_select_slot(u32 slot, u32 state) -> u32 (1=ok, 0=err)
 *   hal_esp_ota_boot_trial(void) -> u32 (0=normal, 1=trial, 2=rolled_back)
 *   hal_esp_ota_confirm(void) -> u32 (1=ok, 0=err)
 *   Globals: g_esp_sim_flash_ptr, g_esp_sim_flash_size, g_esp_mc_base,
 *            g_esp_comp_base, g_esp_comp_size, g_esp_ota_reboot_req,
 *            g_esp_flash_ops, g_esp_ota_vt
 * ============================================================================ */

.include "meshcore_consts.inc"

.equ LP_PERI_BASE,              0x600B2800
.equ LP_PERI_CLK_EN,            0x00
.equ LP_PERI_RNG_DATA,          0x08
.equ LP_PERI_RNG_CK_EN_BIT,     (1 << 24)

.equ PCR_BASE_RF,               0x60096000
.equ PCR_SARADC_CONF,           0x80
.equ PCR_TSENS_CLK_CONF,        0x88
.equ APB_SARADC_BASE_RF,        0x6000E000
.equ APB_SARADC_TSENS_CTRL,     0x58
.equ APB_SARADC_TSENS_CTRL2,    0x5C
.equ EFUSE_C6_BLK2_W4,          0x600B086C  /* EFUSE(0x600B0800) + 0x5C + 0x10 */
.equ MODEM_LPCON_BASE_RF,       0x600AF000
.equ MODEM_LPCON_I2C_CLK_RF,    0x10        /* bit0: clk_i2c_mst_sel_160m */
.equ MODEM_LPCON_CLK_CONF_RF,   0x18        /* bit2: clk_i2c_mst_en */
.equ MODEM_LPCON_CLK_FO_RF,     0x1C        /* bit2: clk_i2c_mst_fo */
.equ ANA_CONFIG_REG_RF,         0x600AF81C  /* bit18: ANA_I2C_SAR_FORCE_PD */
.equ ANA_CONFIG2_REG_RF,        0x600AF820  /* bit16: ANA_I2C_SAR_FORCE_PU */
.equ ROM_CHIP_I2C_READREG_RF,   0x400012B8
.equ ROM_CHIP_I2C_WRITEREG_RF,  0x400012C0

.equ ROM_SPIFLASH_ERASE_SECTOR, 0x40000144
.equ ROM_SPIFLASH_WRITE,        0x4000014C
.equ ROM_SPIFLASH_READ,         0x40000150
.equ ROM_SPIFLASH_UNLOCK,       0x40000154

/* Default XIAO ESP32-C6 4 MB partition layout (partitions.csv) */
.equ DEF_OTADATA_BASE,          0x00E000
.equ DEF_OTA0_BASE,             0x010000
.equ DEF_OTA0_SIZE,             0x1C0000
.equ DEF_OTA1_BASE,             0x1D0000
.equ DEF_OTA1_SIZE,             0x1C0000
.equ DEF_MC_BASE,               0x390000
.equ DEF_COMP_BASE,             0x3A0000
.equ DEF_COMP_SIZE,             0x060000

.equ ESP_OTA_STATE_NEW,         0
.equ ESP_OTA_STATE_PENDING,     1
.equ ESP_OTA_STATE_VALID,       2

/* ============================================================================
 * .bss & .rodata State
 * ============================================================================ */
.section .bss.esp_flash, "aw", @nobits
.balign 4
.globl g_esp_sim_flash_ptr
g_esp_sim_flash_ptr:        .word 0
.globl g_esp_sim_flash_size
g_esp_sim_flash_size:       .word 0
g_esp_flash_unlocked:       .word 0

.globl g_esp_otadata_base
g_esp_otadata_base:         .word 0
.globl g_esp_run_base
g_esp_run_base:             .word 0
.globl g_esp_run_size
g_esp_run_size:             .word 0
.globl g_esp_tgt_base
g_esp_tgt_base:             .word 0
.globl g_esp_tgt_size
g_esp_tgt_size:             .word 0
.globl g_esp_mc_base
g_esp_mc_base:              .word 0
.globl g_esp_comp_base
g_esp_comp_base:            .word 0
.globl g_esp_comp_size
g_esp_comp_size:            .word 0
.globl g_esp_booted_slot
g_esp_booted_slot:          .word 0
g_esp_active_seq:           .word 0
g_esp_active_dslot:         .word 0
g_esp_active_state:         .word 0
g_esp_ota_write_locked:     .word 0
.globl g_esp_ota_reboot_req
g_esp_ota_reboot_req:       .word 0

.section .rodata.esp_flash, "a", @progbits
.balign 4
.globl g_esp_flash_ops
g_esp_flash_ops:
    .word esp_fops_read
    .word esp_fops_write
    .word esp_fops_erase
    .word 0

.balign 4
.globl g_esp_ota_vt
g_esp_ota_vt:
    .word esp_vt_capacity
    .word esp_vt_erase
    .word esp_vt_write
    .word esp_vt_read
    .word esp_vt_activate
    .word esp_vt_run_cap
    .word esp_vt_read_run
    .word 0                         /* format_type = 0 (ESP32) */
    .word OTA_ESP_CHIP_ESP32C6      /* chip_id = 0x000D */
    .word 0                         /* load_addr = 0 */
    .word .Lesp_lbl_ver             /* fw_ver */

#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
.Lesp_lbl_ver:
    .ascii "ommesh-fw "
    .ascii MCFW_VERSION_STR
.Lesp_lbl_ver_end:
    .byte 0
.equ ESP_LBL_VER_LEN, (.Lesp_lbl_ver_end - .Lesp_lbl_ver)

/* ============================================================================
 * Hardware RNG & Battery Stub
 * ============================================================================ */
.section .text.hal_rng_fill, "ax", @progbits
.balign 4
.globl hal_rng_fill
.type hal_rng_fill, @function
hal_rng_fill:
    beqz    a0, .Lrng_ret
    beqz    a1, .Lrng_ret

    /* In QEMU simulation mode (g_esp_sim_flash_ptr != 0), fill deterministic non-zero PRNG */
    la      t0, g_esp_sim_flash_ptr
    lw      t0, 0(t0)
    beqz    t0, .Lrng_hw
    li      t4, 0x9E3779B9
.Lrng_sim_loop:
    beqz    a1, .Lrng_ret
    slli    t3, t4, 13
    xor     t4, t4, t3
    srli    t3, t4, 17
    xor     t4, t4, t3
    slli    t3, t4, 5
    xor     t4, t4, t3
    sb      t4, 0(a0)
    addi    a0, a0, 1
    addi    a1, a1, -1
    j       .Lrng_sim_loop

.Lrng_hw:
    li      t0, LP_PERI_BASE
    lw      t1, LP_PERI_CLK_EN(t0)
    li      t2, LP_PERI_RNG_CK_EN_BIT
    or      t1, t1, t2
    sw      t1, LP_PERI_CLK_EN(t0)

.Lrng_word_loop:
    beqz    a1, .Lrng_ret
    li      t3, 32
.Lrng_spin:
    addi    t3, t3, -1
    bnez    t3, .Lrng_spin

    lw      t4, LP_PERI_RNG_DATA(t0)
    li      t5, 4
.Lrng_byte_loop:
    beqz    a1, .Lrng_ret
    sb      t4, 0(a0)
    srli    t4, t4, 8
    addi    a0, a0, 1
    addi    a1, a1, -1
    addi    t5, t5, -1
    bnez    t5, .Lrng_byte_loop
    j       .Lrng_word_loop

.Lrng_ret:
    ret
.size hal_rng_fill, .-hal_rng_fill

.section .text.hal_read_batt_mv, "ax", @progbits
.balign 4
.globl hal_read_batt_mv
.type hal_read_batt_mv, @function
hal_read_batt_mv:
    li      a0, 0
    ret
.size hal_read_batt_mv, .-hal_read_batt_mv

.section .text.hal_batt_ema_reset, "ax", @progbits
.balign 4
.globl hal_batt_ema_reset
.type hal_batt_ema_reset, @function
hal_batt_ema_reset:
    ret
.size hal_batt_ema_reset, .-hal_batt_ema_reset

.section .text.hal_is_sim, "ax", @progbits
.balign 4
.globl hal_is_sim
.type hal_is_sim, @function
hal_is_sim:
    la      t0, g_esp_sim_flash_ptr
    lw      a0, 0(t0)
    snez    a0, a0
    ret
.size hal_is_sim, .-hal_is_sim

/* ----------------------------------------------------------------------------
 * i32 hal_read_temp_dC(void)
 * Reads ESP32-C6 internal die temperature sensor (APB_SARADC TSENS + eFuse
 * BLOCK2 TEMP_CALIB). Returns signed 0.1 degC, or MC_TEMP_INVALID (-32768)
 * under QEMU simulation or out-of-range error.
 * ---------------------------------------------------------------------------- */
.section .text.hal_read_temp_dC, "ax", @progbits
.balign 4
.globl hal_read_temp_dC
.type hal_read_temp_dC, @function
hal_read_temp_dC:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)

    la      t0, g_esp_sim_flash_ptr
    lw      t0, 0(t0)
    bnez    t0, .Lc6t_inv

    /* 0. Enable analog SARADC I2C rail & ensure I2C_SARADC_TSENS_DAC = 0xF
     *    (ESP-IDF temperature_sensor_attributes[2]: offset = 0, range -10..80 C) */
    li      t0, MODEM_LPCON_BASE_RF
    lw      t1, MODEM_LPCON_CLK_CONF_RF(t0)
    ori     t1, t1, 0x04                /* clk_i2c_mst_en */
    sw      t1, MODEM_LPCON_CLK_CONF_RF(t0)
    lw      t1, MODEM_LPCON_CLK_FO_RF(t0)
    ori     t1, t1, 0x04                /* clk_i2c_mst_fo */
    sw      t1, MODEM_LPCON_CLK_FO_RF(t0)
    lw      t1, MODEM_LPCON_I2C_CLK_RF(t0)
    ori     t1, t1, 0x01                /* clk_i2c_mst_sel_160m */
    sw      t1, MODEM_LPCON_I2C_CLK_RF(t0)

    li      t0, ANA_CONFIG_REG_RF
    lw      t1, 0(t0)
    li      t2, ~(1 << 18)              /* clear ANA_I2C_SAR_FORCE_PD */
    and     t1, t1, t2
    sw      t1, 0(t0)
    li      t0, ANA_CONFIG2_REG_RF
    lw      t1, 0(t0)
    li      t2, (1 << 16)               /* set ANA_I2C_SAR_FORCE_PU */
    or      t1, t1, t2
    sw      t1, 0(t0)

    csrrci  s0, mstatus, 8              /* mask MIE during analog I2C access */
    li      a0, 0x69                    /* I2C_SAR_ADC */
    li      a1, 0                       /* I2C_SAR_ADC_HOSTID */
    li      a2, 6                       /* I2C_SARADC_TSENS_DAC reg */
    li      t0, ROM_CHIP_I2C_READREG_RF
    jalr    ra, t0, 0
    andi    t1, a0, 0x0F
    li      t2, 0x0F
    beq     t1, t2, .Lc6t_dac_ok
    ori     a3, a0, 0x0F                /* bits[3:0] = 0xF (offset = 0) */
    li      a0, 0x69
    li      a1, 0
    li      a2, 6
    li      t0, ROM_CHIP_I2C_WRITEREG_RF
    jalr    ra, t0, 0
.Lc6t_dac_ok:
    andi    s0, s0, 8
    csrs    mstatus, s0

    /* 1. Enable SARADC APB clock and TSENS XTAL clock in PCR */
    li      s0, PCR_BASE_RF
    lw      t0, PCR_SARADC_CONF(s0)
    ori     t0, t0, 0x05                /* SARADC_CLK_EN(0) | SARADC_REG_CLK_EN(2) */
    andi    t0, t0, ~0x0A               /* clear RST_EN(1) | REG_RST_EN(3) */
    sw      t0, PCR_SARADC_CONF(s0)

    lw      t0, PCR_TSENS_CLK_CONF(s0)
    li      t1, 0x00500000              /* TSENS_CLK_SEL(20)=XTAL | TSENS_CLK_EN(22)=1 */
    or      t0, t0, t1
    li      t1, ~0x00800000             /* clear TSENS_RST_EN(23) */
    and     t0, t0, t1
    sw      t0, PCR_TSENS_CLK_CONF(s0)

    /* 2. Select XTAL clock and power up TSENS in APB_SARADC */
    li      s0, APB_SARADC_BASE_RF
    lw      t0, APB_SARADC_TSENS_CTRL2(s0)
    li      t1, (1 << 15)               /* CLK_SEL = 1 (XTAL) */
    or      t0, t0, t1
    sw      t0, APB_SARADC_TSENS_CTRL2(s0)

    lw      t0, APB_SARADC_TSENS_CTRL(s0)
    li      t1, (1 << 22)               /* PU = 1 */
    or      t0, t0, t1
    sw      t0, APB_SARADC_TSENS_CTRL(s0)

    /* Wait >= 300 us for sigma-delta ADC to settle */
    li      a0, 1
    call    hal_delay_ms

    /* 3. Read 8-bit raw output and power down TSENS */
    lw      t0, APB_SARADC_TSENS_CTRL(s0)
    andi    s1, t0, 0xFF                /* s1 = raw (0..255) */
    li      t1, ~(1 << 22)              /* PU = 0 */
    and     t0, t0, t1
    sw      t0, APB_SARADC_TSENS_CTRL(s0)

    /* 4. Read factory eFuse TEMP_CALIB (BLK2 word 4 bits[8:0], sign-magnitude 0.1 C) */
    li      t0, EFUSE_C6_BLK2_W4
    lw      t0, 0(t0)
    andi    t1, t0, 0xFF                /* magnitude (0.1 degC) */
    andi    t2, t0, 0x100               /* bit 8 = sign (1 = negative) */
    beqz    t2, 1f
    neg     t1, t1
1:
    /* 5. Convert (TSENS_DAC = 0xF -> offset = 0, range -10..80 C):
     *    T(0.1 C) = round(4.386 * raw - 205.2) - delta_dC
     *             = ((4386 * raw + 300) / 1000) - 205 - delta_dC */
    li      t0, 4386
    mul     a0, s1, t0
    addi    a0, a0, 300
    li      t0, 1000
    divu    a0, a0, t0
    addi    a0, a0, -205
    sub     a0, a0, t1

    li      t0, -550
    blt     a0, t0, .Lc6t_inv
    li      t0, 1500
    bgt     a0, t0, .Lc6t_inv
    j       .Lc6t_ret

.Lc6t_inv:
    li      a0, MC_TEMP_INVALID
.Lc6t_ret:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.size hal_read_temp_dC, .-hal_read_temp_dC

/* ============================================================================
 * HP SRAM (.iram) Trampolines to ESP32-C6 ROM spiflash Functions
 * Executed entirely from HP SRAM with machine interrupts masked so SPI1 never
 * collides with XIP instruction fetches.
 * ============================================================================ */
.section .iram.spiflash, "ax", @progbits
.balign 4
/* _iram_rom_read(u32 aligned_addr, u32 *ram_dst, u32 aligned_len) -> i32 */
_iram_rom_read:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    csrrci  s0, mstatus, 8
    li      t0, ROM_SPIFLASH_READ
    jalr    ra, t0, 0
    andi    s0, s0, 8
    csrs    mstatus, s0
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* _iram_rom_unlock_and_erase(u32 sector_num, u32 *unlocked_ptr) -> i32 */
_iram_rom_unlock_and_erase:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    sw      s2, 0(sp)
    mv      s1, a0
    mv      s2, a1
    csrrci  s0, mstatus, 8
    lw      t1, 0(s2)
    bnez    t1, 1f
    li      t0, ROM_SPIFLASH_UNLOCK
    jalr    ra, t0, 0
    li      t1, 1
    sw      t1, 0(s2)
1:
    mv      a0, s1
    li      t0, ROM_SPIFLASH_ERASE_SECTOR
    jalr    ra, t0, 0
    andi    s0, s0, 8
    csrs    mstatus, s0
    lw      s2, 0(sp)
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* _iram_rom_unlock_and_write(u32 aligned_addr, const u32 *ram_src, u32 aligned_len, u32 *unlocked_ptr) -> i32 */
_iram_rom_unlock_and_write:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    sw      s4, 8(sp)
    mv      s1, a0
    mv      s2, a1
    mv      s3, a2
    mv      s4, a3
    csrrci  s0, mstatus, 8
    lw      t1, 0(s4)
    bnez    t1, 1f
    li      t0, ROM_SPIFLASH_UNLOCK
    jalr    ra, t0, 0
    li      t1, 1
    sw      t1, 0(s4)
1:
    mv      a0, s1
    mv      a1, s2
    mv      a2, s3
    li      t0, ROM_SPIFLASH_WRITE
    jalr    ra, t0, 0
    andi    s0, s0, 8
    csrs    mstatus, s0
    lw      s4, 8(sp)
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * Public SPI NOR Flash Primitives (0 = OK, non-zero = error)
 * Supports arbitrary unaligned addresses/buffers via 64B stack bounce buffer,
 * and seamlessly routes to g_esp_sim_flash_ptr when running in QEMU.
 * ============================================================================ */
.section .text.esp_flash_hal, "ax", @progbits
.balign 4
.globl hal_flash_read
.type hal_flash_read, @function
hal_flash_read:
    beqz    a2, .Lfr_ok0
    la      t0, g_esp_sim_flash_ptr
    lw      t1, 0(t0)
    beqz    t1, .Lfr_rom

    /* Simulated flash read */
    la      t2, g_esp_sim_flash_size
    lw      t2, 0(t2)
    add     t3, a0, a2
    bltu    t3, a0, .Lfr_err0
    bltu    t2, t3, .Lfr_err0
    add     t1, t1, a0
.Lfr_sim_cp:
    lbu     t4, 0(t1)
    sb      t4, 0(a1)
    addi    t1, t1, 1
    addi    a1, a1, 1
    addi    a2, a2, -1
    bnez    a2, .Lfr_sim_cp
.Lfr_ok0:
    li      a0, 0
    ret
.Lfr_err0:
    li      a0, 1
    ret

.Lfr_rom:
    /* Stage via 64B word-aligned RAM stack buffer (sp+0..63) */
    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)
    sw      s3, 76(sp)
    sw      s4, 72(sp)
    mv      s0, a0                  /* addr */
    mv      s1, a1                  /* dst */
    mv      s2, a2                  /* rem */

.Lfr_chunk:
    beqz    s2, .Lfr_rom_ok
    andi    s3, s0, 3               /* head_off = addr & 3 */
    andi    t0, s0, -4              /* aligned_addr */
    li      s4, 56
    bltu    s2, s4, 1f
    j       2f
1:  mv      s4, s2                  /* take = min(rem, 56) */
2:
    add     t1, s3, s4
    addi    t1, t1, 3
    andi    a2, t1, -4              /* aligned_len */
    mv      a0, t0
    mv      a1, sp
    call    _iram_rom_read
    bnez    a0, .Lfr_rom_err

    add     t0, sp, s3
    mv      t1, s4
.Lfr_bcp:
    lbu     t2, 0(t0)
    sb      t2, 0(s1)
    addi    t0, t0, 1
    addi    s1, s1, 1
    addi    t1, t1, -1
    bnez    t1, .Lfr_bcp

    add     s0, s0, s4
    sub     s2, s2, s4
    j       .Lfr_chunk

.Lfr_rom_ok:
    li      a0, 0
    j       .Lfr_rom_out
.Lfr_rom_err:
    li      a0, 1
.Lfr_rom_out:
    lw      s4, 72(sp)
    lw      s3, 76(sp)
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.size hal_flash_read, .-hal_flash_read

/* ----------------------------------------------------------------------------
 * u32 hal_flash_write(u32 addr, const u8 *src, u32 len) -> 0=ok
 * ---------------------------------------------------------------------------- */
.balign 4
.globl hal_flash_write
.type hal_flash_write, @function
hal_flash_write:
    beqz    a2, .Lfw_ok0
    la      t0, g_esp_sim_flash_ptr
    lw      t1, 0(t0)
    beqz    t1, .Lfw_rom

    /* Simulated NOR flash write (0-bits clear, 1-bits leave untouched: dst &= src) */
    la      t2, g_esp_sim_flash_size
    lw      t2, 0(t2)
    add     t3, a0, a2
    bltu    t3, a0, .Lfw_err0
    bltu    t2, t3, .Lfw_err0
    add     t1, t1, a0
.Lfw_sim_cp:
    lbu     t4, 0(t1)
    lbu     t5, 0(a1)
    and     t4, t4, t5
    sb      t4, 0(t1)
    addi    t1, t1, 1
    addi    a1, a1, 1
    addi    a2, a2, -1
    bnez    a2, .Lfw_sim_cp
.Lfw_ok0:
    li      a0, 0
    ret
.Lfw_err0:
    li      a0, 1
    ret

.Lfw_rom:
    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)
    sw      s3, 76(sp)
    sw      s4, 72(sp)
    mv      s0, a0                  /* addr */
    mv      s1, a1                  /* src */
    mv      s2, a2                  /* rem */

.Lfw_chunk:
    beqz    s2, .Lfw_rom_ok
    /* Pre-fill sp+0..63 with 0xFF so partial leading/trailing bytes preserve NOR bits */
    mv      t0, sp
    li      t1, 16
    li      t2, -1
.Lfw_ff:
    sw      t2, 0(t0)
    addi    t0, t0, 4
    addi    t1, t1, -1
    bnez    t1, .Lfw_ff

    andi    s3, s0, 3               /* head_off */
    li      s4, 56
    bltu    s2, s4, 1f
    j       2f
1:  mv      s4, s2                  /* take = min(rem, 56) */
2:
    add     t0, sp, s3
    mv      t1, s4
.Lfw_bcp:
    lbu     t2, 0(s1)
    sb      t2, 0(t0)
    addi    s1, s1, 1
    addi    t0, t0, 1
    addi    t1, t1, -1
    bnez    t1, .Lfw_bcp

    andi    a0, s0, -4              /* aligned_addr */
    mv      a1, sp                  /* ram_src */
    add     t1, s3, s4
    addi    t1, t1, 3
    andi    a2, t1, -4              /* aligned_len */
    la      a3, g_esp_flash_unlocked
    call    _iram_rom_unlock_and_write
    bnez    a0, .Lfw_rom_err

    add     s0, s0, s4
    sub     s2, s2, s4
    j       .Lfw_chunk

.Lfw_rom_ok:
    li      a0, 0
    j       .Lfw_rom_out
.Lfw_rom_err:
    li      a0, 1
.Lfw_rom_out:
    lw      s4, 72(sp)
    lw      s3, 76(sp)
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.size hal_flash_write, .-hal_flash_write

/* ----------------------------------------------------------------------------
 * u32 hal_flash_erase_sector(u32 addr) -> 0=ok
 * ---------------------------------------------------------------------------- */
.balign 4
.globl hal_flash_erase_sector
.type hal_flash_erase_sector, @function
hal_flash_erase_sector:
    srli    t0, a0, 12
    slli    a0, t0, 12              /* sector-align addr */
    la      t1, g_esp_sim_flash_ptr
    lw      t1, 0(t1)
    beqz    t1, .Lfe_rom

    la      t2, g_esp_sim_flash_size
    lw      t2, 0(t2)
    li      t3, 4096
    add     t4, a0, t3
    bltu    t4, a0, .Lfe_err
    bltu    t2, t4, .Lfe_err
    add     t1, t1, a0
    li      t5, -1
.Lfe_sim:
    sw      t5, 0(t1)
    addi    t1, t1, 4
    addi    t3, t3, -4
    bnez    t3, .Lfe_sim
    li      a0, 0
    ret
.Lfe_err:
    li      a0, 1
    ret

.Lfe_rom:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    mv      a0, t0                  /* sector_num = addr >> 12 */
    la      a1, g_esp_flash_unlocked
    call    _iram_rom_unlock_and_erase
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.size hal_flash_erase_sector, .-hal_flash_erase_sector

/* FlashOps wrappers (ctx=a0 ignored; canonical 0=ok, non-zero=err) */
esp_fops_read:
    mv      a0, a1
    mv      a1, a2
    mv      a2, a3
    j       hal_flash_read
esp_fops_write:
    mv      a0, a1
    mv      a1, a2
    mv      a2, a3
    j       hal_flash_write
esp_fops_erase:
    /* a0=ctx (ignored), a1=addr, a2=len -> 0=ok, non-zero=err */
    beqz    a2, .Lrvfoe_ok0
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    mv      s0, a1
    add     s1, a1, a2
.Lrvfoe_loop:
    bgeu    s0, s1, .Lrvfoe_ok
    mv      a0, s0
    call    hal_flash_erase_sector
    bnez    a0, .Lrvfoe_done
    li      t0, 4096
    add     s0, s0, t0
    j       .Lrvfoe_loop
.Lrvfoe_ok:
    li      a0, 0
.Lrvfoe_done:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.Lrvfoe_ok0:
    li      a0, 0
    ret

/* ============================================================================
 * ESP-IDF otadata CRC-32 (init = 0x00000000, poly = 0xEDB88320, xor = ~0)
 * ============================================================================ */
.balign 4
.globl hal_esp_ota_crc32
.type hal_esp_ota_crc32, @function
hal_esp_ota_crc32:
    li      t0, 0                   /* crc = 0x00000000 (ESP-IDF rom crc32_le(0, &seq, 4)) */
    li      t1, 0xEDB88320
    li      t2, 4
.Lecrc_byte:
    andi    t3, a0, 0xFF
    xor     t0, t0, t3
    srli    a0, a0, 8
    li      t4, 8
.Lecrc_bit:
    andi    t5, t0, 1
    srli    t0, t0, 1
    beqz    t5, 1f
    xor     t0, t0, t1
1:  addi    t4, t4, -1
    bnez    t4, .Lecrc_bit
    addi    t2, t2, -1
    bnez    t2, .Lecrc_byte
    not     a0, t0
    ret
.size hal_esp_ota_crc32, .-hal_esp_ota_crc32

/* Internal: u32 _esp_parse_entry(const u8 *buf32) -> valid seq (>0) or 0 */
_esp_parse_entry:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    lw      s0, 0(a0)               /* ota_seq */
    beqz    s0, .Lepe_bad
    li      t0, -1
    beq     s0, t0, .Lepe_bad
    lw      t1, 24(a0)              /* ota_state */
    beq     t1, t0, .Lepe_crc       /* Undefined (0xFFFFFFFF) is bootable */
    li      t2, 2
    bltu    t2, t1, .Lepe_bad       /* Only 0=New, 1=PendingVerify, 2=Valid are bootable */
.Lepe_crc:
    lw      s1, 28(a0)              /* expected crc */
    mv      a0, s0
    call    hal_esp_ota_crc32
    bne     a0, s1, .Lepe_bad
    mv      a0, s0
    j       .Lepe_out
.Lepe_bad:
    li      a0, 0
.Lepe_out:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* ============================================================================
 * u32 hal_esp_ota_init(void) -> booted_slot (0 or 1)
 *   Discovers partitions at 0x8000 (or XIAO-C6 defaults) & parses otadata.
 * ============================================================================ */
.balign 4
.globl hal_esp_ota_init
.type hal_esp_ota_init, @function
hal_esp_ota_init:
    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)
    sw      s3, 76(sp)
    sw      s4, 72(sp)
    sw      s5, 68(sp)

    /* Set board defaults first */
    li      t0, DEF_OTADATA_BASE
    la      t1, g_esp_otadata_base
    sw      t0, 0(t1)
    li      s0, DEF_OTA0_BASE
    li      s1, DEF_OTA0_SIZE
    li      s2, DEF_OTA1_BASE
    li      s3, DEF_OTA1_SIZE
    li      t0, DEF_MC_BASE
    la      t1, g_esp_mc_base
    sw      t0, 0(t1)
    li      t0, DEF_COMP_BASE
    la      t1, g_esp_comp_base
    sw      t0, 0(t1)
    li      t0, DEF_COMP_SIZE
    la      t1, g_esp_comp_size
    sw      t0, 0(t1)

    /* Scan up to 16 ESP-IDF partition entries at 0x8000 (sp+0..31 = entry) */
    li      s4, 0x8000
    li      s5, 16
.Leoi_pt_loop:
    beqz    s5, .Leoi_pt_done
    mv      a0, s4
    mv      a1, sp
    li      a2, 32
    call    hal_flash_read
    bnez    a0, .Leoi_pt_done

    lbu     t0, 0(sp)
    li      t1, 0xAA
    bne     t0, t1, .Leoi_pt_done
    lbu     t0, 1(sp)
    li      t1, 0x50
    bne     t0, t1, .Leoi_pt_done

    lbu     t0, 2(sp)               /* type */
    lbu     t1, 3(sp)               /* subtype */
    lw      t2, 4(sp)               /* offset */
    lw      t3, 8(sp)               /* size */
    bnez    t0, .Leoi_pt_data

    /* App partition (type == 0x00) */
    li      t4, 0x10
    bne     t1, t4, 1f
    mv      s0, t2
    mv      s1, t3
    j       .Leoi_pt_next
1:  li      t4, 0x11
    bne     t1, t4, .Leoi_pt_next
    mv      s2, t2
    mv      s3, t3
    j       .Leoi_pt_next

.Leoi_pt_data:
    li      t4, 1
    bne     t0, t4, .Leoi_pt_next
    bnez    t1, 2f
    la      t4, g_esp_otadata_base
    sw      t2, 0(t4)
    j       .Leoi_pt_next
2:  /* Check label "meshcore\0" or "companion\0" at sp+12 */
    lw      t4, 12(sp)
    lw      t5, 16(sp)
    li      t6, 0x6873656D          /* "mesh" */
    bne     t4, t6, 3f
    li      t6, 0x65726F63          /* "core" */
    bne     t5, t6, 3f
    lbu     t6, 20(sp)
    bnez    t6, 3f
    la      t6, g_esp_mc_base
    sw      t2, 0(t6)
    j       .Leoi_pt_next
3:  li      t6, 0x706D6F63          /* "comp" */
    bne     t4, t6, .Leoi_pt_next
    li      t6, 0x6F696E61          /* "anio" */
    bne     t5, t6, .Leoi_pt_next
    lbu     t6, 20(sp)
    li      t4, 0x6E                /* 'n' */
    bne     t6, t4, .Leoi_pt_next
    lbu     t6, 21(sp)
    bnez    t6, .Leoi_pt_next
    la      t6, g_esp_comp_base
    sw      t2, 0(t6)
    la      t6, g_esp_comp_size
    sw      t3, 0(t6)

.Leoi_pt_next:
    addi    s4, s4, 32
    addi    s5, s5, -1
    j       .Leoi_pt_loop

.Leoi_pt_done:
    /* Read otadata slot 0 (sp+0..31) and slot 1 (sp+32..63) */
    la      t0, g_esp_otadata_base
    lw      s4, 0(t0)
    mv      a0, s4
    mv      a1, sp
    li      a2, 32
    call    hal_flash_read

    li      t0, 0x1000
    add     a0, s4, t0
    addi    a1, sp, 32
    li      a2, 32
    call    hal_flash_read

    mv      a0, sp
    call    _esp_parse_entry
    mv      s4, a0                  /* seq0 */

    addi    a0, sp, 32
    call    _esp_parse_entry
    mv      s5, a0                  /* seq1 */

    bnez    s4, .Leoi_has_seq
    bnez    s5, .Leoi_has_seq
    /* Neither slot initialized -> factory/ota_0 */
    li      t0, 0
    li      t1, 0xFF
    li      t2, -1
    li      t3, 0                   /* booted_slot = 0 */
    j       .Leoi_set_slots

.Leoi_has_seq:
    bltu    s4, s5, .Leoi_pick1
    mv      t0, s4                  /* active_seq = seq0 */
    li      t1, 0                   /* active_dslot = 0 */
    lw      t2, 24(sp)              /* active_state */
    addi    t3, s4, -1
    andi    t3, t3, 1               /* booted_slot = (seq0 - 1) & 1 */
    j       .Leoi_set_slots

.Leoi_pick1:
    mv      t0, s5                  /* active_seq = seq1 */
    li      t1, 1                   /* active_dslot = 1 */
    lw      t2, 56(sp)              /* sp+32+24 = active_state */
    addi    t3, s5, -1
    andi    t3, t3, 1               /* booted_slot = (seq1 - 1) & 1 */

.Leoi_set_slots:
    la      t4, g_esp_active_seq
    sw      t0, 0(t4)
    la      t4, g_esp_active_dslot
    sw      t1, 0(t4)
    la      t4, g_esp_active_state
    sw      t2, 0(t4)
    la      t4, g_esp_booted_slot
    sw      t3, 0(t4)
    la      t4, g_esp_ota_write_locked
    sw      zero, 0(t4)
    la      t4, g_esp_ota_reboot_req
    sw      zero, 0(t4)

    bnez    t3, .Leoi_booted1
    la      t4, g_esp_run_base
    sw      s0, 0(t4)
    la      t4, g_esp_run_size
    sw      s1, 0(t4)
    la      t4, g_esp_tgt_base
    sw      s2, 0(t4)
    la      t4, g_esp_tgt_size
    sw      s3, 0(t4)
    j       .Leoi_ret
.Leoi_booted1:
    la      t4, g_esp_run_base
    sw      s2, 0(t4)
    la      t4, g_esp_run_size
    sw      s3, 0(t4)
    la      t4, g_esp_tgt_base
    sw      s0, 0(t4)
    la      t4, g_esp_tgt_size
    sw      s1, 0(t4)

.Leoi_ret:
    mv      a0, t3
    lw      s5, 68(sp)
    lw      s4, 72(sp)
    lw      s3, 76(sp)
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.size hal_esp_ota_init, .-hal_esp_ota_init

/* ============================================================================
 * u32 hal_esp_ota_select_slot(u32 slot, u32 state) -> 1=ok, 0=err
 * ============================================================================ */
.balign 4
.globl hal_esp_ota_select_slot
.type hal_esp_ota_select_slot, @function
hal_esp_ota_select_slot:
    addi    sp, sp, -64
    sw      ra, 60(sp)
    sw      s0, 56(sp)
    sw      s1, 52(sp)
    sw      s2, 48(sp)
    sw      s3, 44(sp)

    andi    s0, a0, 1               /* target slot (0 or 1) */
    mv      s1, a1                  /* state */

    la      t0, g_esp_active_dslot
    lw      t1, 0(t0)
    li      t2, 0xFF
    bne     t1, t2, .Less_has_active

    li      s2, 0                   /* write_dslot = 0 */
    addi    s3, s0, 1               /* slot 0 -> seq 1, slot 1 -> seq 2 */
    j       .Less_write

.Less_has_active:
    la      t0, g_esp_active_seq
    lw      t3, 0(t0)
    addi    t4, t3, -1
    andi    t4, t4, 1               /* cur_slot = (active_seq - 1) & 1 */
    bne     s0, t4, .Less_switch
    mv      s2, t1                  /* same slot -> overwrite active_dslot */
    mv      s3, t3                  /* keep active_seq */
    j       .Less_write

.Less_switch:
    xori    s2, t1, 1               /* alternate dslot (0 <-> 1) */
    addi    s3, t3, 1               /* active_seq + 1 */

.Less_write:
    /* Build 32B OtaSelectEntry at sp+0..31 */
    sw      s3, 0(sp)
    li      t0, -1
    sw      t0, 4(sp)
    sw      t0, 8(sp)
    sw      t0, 12(sp)
    sw      t0, 16(sp)
    sw      t0, 20(sp)
    sw      s1, 24(sp)
    mv      a0, s3
    call    hal_esp_ota_crc32
    sw      a0, 28(sp)

    la      t0, g_esp_otadata_base
    lw      t0, 0(t0)
    slli    t1, s2, 12
    add     s0, t0, t1              /* sector_addr */

    mv      a0, s0
    call    hal_flash_erase_sector
    bnez    a0, .Less_err

    mv      a0, s0
    mv      a1, sp
    li      a2, 32
    call    hal_flash_write
    bnez    a0, .Less_err

    la      t0, g_esp_active_seq
    sw      s3, 0(t0)
    la      t0, g_esp_active_dslot
    sw      s2, 0(t0)
    la      t0, g_esp_active_state
    sw      s1, 0(t0)
    li      a0, 1
    j       .Less_out

.Less_err:
    li      a0, 0
.Less_out:
    lw      s3, 44(sp)
    lw      s2, 48(sp)
    lw      s1, 52(sp)
    lw      s0, 56(sp)
    lw      ra, 60(sp)
    addi    sp, sp, 64
    ret
.size hal_esp_ota_select_slot, .-hal_esp_ota_select_slot

/* ============================================================================
 * u32 hal_esp_ota_boot_trial(void) -> 0=normal, 1=trial_ok, 2=rolled_back
 *   Checks & updates Blob::OtaTrial at meshcore + 0x8000/+0x9000.
 * ============================================================================ */
.balign 4
.globl hal_esp_ota_boot_trial
.type hal_esp_ota_boot_trial, @function
hal_esp_ota_boot_trial:
    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)
    sw      s3, 76(sp)

    la      t0, g_esp_mc_base
    lw      s0, 0(t0)
    li      t1, 0x8000
    add     s0, s0, t1              /* addr0 = mc_base + 0x8000 */
    li      t1, 0x1000
    add     s1, s0, t1              /* addr1 = mc_base + 0x9000 */

    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    li      a4, 64
    call    mc_storage_load_pair_safe
    li      t0, 3
    blt     a0, t0, .Lebt_normal

    mv      s2, a0                  /* loaded len */
    li      t0, 7
    bge     s2, t0, 1f
    sb      zero, 3(sp)
    sb      zero, 4(sp)
    sb      zero, 5(sp)
    sb      zero, 6(sp)
    li      s2, 7
1:
    lbu     t0, 0(sp)               /* trial_slot */
    li      t1, 0xFF
    beq     t0, t1, .Lebt_normal

    la      t2, g_esp_booted_slot
    lw      s3, 0(t2)               /* booted_slot */
    lbu     t3, 2(sp)               /* boots */

    bne     t0, s3, .Lebt_other_slot

    li      t4, 0xFE                /* ROLLBACK_SELECTED -> stop loop (#29) */
    beq     t3, t4, .Lebt_normal

    li      t4, 3                   /* MAX_TRIAL_BOOTS */
    bgeu    t3, t4, .Lebt_rollback

    /* Increment boots and save */
    addi    t3, t3, 1
    sb      t3, 2(sp)
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    mv      a4, s2
    call    mc_storage_save_pair_safe
    li      a0, 1
    j       .Lebt_out

.Lebt_other_slot:
    li      t1, 0xFF
    sb      t1, 0(sp)
    sb      zero, 1(sp)
    sb      zero, 2(sp)
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    mv      a4, s2
    call    mc_storage_save_pair_safe
    j       .Lebt_normal

.Lebt_rollback:
    /* 1. Record ROLLBACK_PENDING (0xFF) */
    xori    t4, s3, 1               /* prev_slot = 1 - booted */
    sb      s3, 0(sp)
    sb      t4, 1(sp)
    li      t5, 0xFF
    sb      t5, 2(sp)
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    mv      a4, s2
    call    mc_storage_save_pair_safe

    /* 2. Switch otadata back to prev_slot with Valid (2) */
    xori    a0, s3, 1
    li      a1, ESP_OTA_STATE_VALID
    call    hal_esp_ota_select_slot
    beqz    a0, .Lebt_rb_ret

    /* 3. Record ROLLBACK_SELECTED (0xFE) */
    li      t5, 0xFE
    sb      t5, 2(sp)
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    mv      a4, s2
    call    mc_storage_save_pair_safe

.Lebt_rb_ret:
    li      t0, 1
    la      t1, g_esp_ota_write_locked
    sw      t0, 0(t1)
    li      t0, 2
    la      t1, g_esp_ota_reboot_req
    sw      t0, 0(t1)
    li      a0, 2
    j       .Lebt_out

.Lebt_normal:
    li      a0, 0
.Lebt_out:
    lw      s3, 76(sp)
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.size hal_esp_ota_boot_trial, .-hal_esp_ota_boot_trial

/* ============================================================================
 * u32 hal_esp_ota_confirm(void) -> 1=ok, 0=err
 *   Clears Blob::OtaTrial AND marks active otadata slot Valid (2) so neither
 *   meshcore-rs nor ESP-IDF 2nd-stage bootloader rolls back after 3 reboots.
 * ============================================================================ */
.balign 4
.globl hal_esp_ota_confirm
.type hal_esp_ota_confirm, @function
hal_esp_ota_confirm:
    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)

    la      t0, g_esp_mc_base
    lw      s0, 0(t0)
    li      t1, 0x8000
    add     s0, s0, t1
    li      t1, 0x1000
    add     s1, s0, t1

    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    li      a4, 64
    call    mc_storage_load_pair_safe
    li      t0, 3
    blt     a0, t0, .Lec_otadata

    mv      s2, a0
    lbu     t0, 0(sp)
    li      t1, 0xFF
    beq     t0, t1, .Lec_otadata
    lbu     t2, 2(sp)
    beq     t2, t1, .Lec_fail       /* ROLLBACK_PENDING -> do not confirm */
    li      t1, 0xFE
    beq     t2, t1, .Lec_fail       /* ROLLBACK_SELECTED -> do not confirm */

    li      t0, 7
    bge     s2, t0, 1f
    sb      zero, 3(sp)
    sb      zero, 4(sp)
    sb      zero, 5(sp)
    sb      zero, 6(sp)
    li      s2, 7
1:
    li      t1, 0xFF
    sb      t1, 0(sp)
    sb      zero, 1(sp)
    sb      zero, 2(sp)
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    mv      a4, s2
    call    mc_storage_save_pair_safe
    beqz    a0, .Lec_fail

.Lec_otadata:
    la      t0, g_esp_active_dslot
    lw      t0, 0(t0)
    li      t1, 0xFF
    beq     t0, t1, .Lec_ok
    la      t0, g_esp_active_state
    lw      t0, 0(t0)
    li      t1, ESP_OTA_STATE_VALID
    beq     t0, t1, .Lec_ok

    la      t0, g_esp_booted_slot
    lw      a0, 0(t0)
    li      a1, ESP_OTA_STATE_VALID
    call    hal_esp_ota_select_slot
    j       .Lec_out

.Lec_ok:
    li      a0, 1
    j       .Lec_out
.Lec_fail:
    li      a0, 0
.Lec_out:
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.size hal_esp_ota_confirm, .-hal_esp_ota_confirm

/* ============================================================================
 * OtaTargetVtable Callbacks for Dual-Slot ESP32-C6 OTA
 * ============================================================================ */
esp_vt_capacity:
    la      t0, g_esp_tgt_size
    lw      a0, 0(t0)
    ret

esp_vt_run_cap:
    la      t0, g_esp_run_size
    lw      a0, 0(t0)
    ret

esp_vt_erase:
    /* a0=ctx, a1=off, a2=len -> 1=ok, 0=err */
    la      t0, g_esp_ota_write_locked
    lw      t0, 0(t0)
    bnez    t0, .Levte_fail
    beqz    a2, .Levte_ok
    la      t0, g_esp_tgt_size
    lw      t0, 0(t0)
    add     t1, a1, a2
    bltu    t1, a1, .Levte_fail
    bltu    t0, t1, .Levte_fail

    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    la      t0, g_esp_tgt_base
    lw      t0, 0(t0)
    add     s0, t0, a1
    add     s1, s0, a2
.Levte_loop:
    bgeu    s0, s1, .Levte_done
    mv      a0, s0
    call    hal_flash_erase_sector
    bnez    a0, .Levte_err
    li      t0, 4096
    add     s0, s0, t0
    j       .Levte_loop
.Levte_done:
    li      a0, 1
    j       .Levte_out
.Levte_err:
    li      a0, 0
.Levte_out:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.Levte_ok:
    li      a0, 1
    ret
.Levte_fail:
    li      a0, 0
    ret

esp_vt_write:
    /* a0=ctx, a1=off, a2=src, a3=len -> 1=ok, 0=err */
    la      t0, g_esp_ota_write_locked
    lw      t0, 0(t0)
    bnez    t0, .Levtw_fail
    la      t0, g_esp_tgt_size
    lw      t0, 0(t0)
    add     t1, a1, a3
    bltu    t1, a1, .Levtw_fail
    bltu    t0, t1, .Levtw_fail
    addi    sp, sp, -16
    sw      ra, 12(sp)
    la      t0, g_esp_tgt_base
    lw      t0, 0(t0)
    add     a0, t0, a1
    mv      a1, a2
    mv      a2, a3
    call    hal_flash_write
    seqz    a0, a0
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.Levtw_fail:
    li      a0, 0
    ret

esp_vt_read:
    /* a0=ctx, a1=off, a2=dst, a3=len -> 1=ok, 0=err */
    la      t0, g_esp_tgt_size
    lw      t0, 0(t0)
    add     t1, a1, a3
    bltu    t1, a1, .Levtr_fail
    bltu    t0, t1, .Levtr_fail
    addi    sp, sp, -16
    sw      ra, 12(sp)
    la      t0, g_esp_tgt_base
    lw      t0, 0(t0)
    add     a0, t0, a1
    mv      a1, a2
    mv      a2, a3
    call    hal_flash_read
    seqz    a0, a0
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.Levtr_fail:
    li      a0, 0
    ret

esp_vt_read_run:
    /* a0=ctx, a1=off, a2=dst, a3=len -> 1=ok, 0=err */
    la      t0, g_esp_run_size
    lw      t0, 0(t0)
    add     t1, a1, a3
    bltu    t1, a1, .Levtr_fail
    bltu    t0, t1, .Levtr_fail
    addi    sp, sp, -16
    sw      ra, 12(sp)
    la      t0, g_esp_run_base
    lw      t0, 0(t0)
    add     a0, t0, a1
    mv      a1, a2
    mv      a2, a3
    call    hal_flash_read
    seqz    a0, a0
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

esp_vt_activate:
    /* a0=ctx, a1=size, a2=allow_no_rb -> OTA_ERR_OK(0) / OTA_ERR_FLASH_ERROR(5) */
    la      t0, g_esp_ota_write_locked
    lw      t0, 0(t0)
    bnez    t0, .Levta_err

    addi    sp, sp, -96
    sw      ra, 92(sp)
    sw      s0, 88(sp)
    sw      s1, 84(sp)
    sw      s2, 80(sp)

    la      t0, g_esp_mc_base
    lw      s0, 0(t0)
    li      t1, 0x8000
    add     s0, s0, t1
    li      t1, 0x1000
    add     s1, s0, t1

    /* Preserve skip_counter if existing OtaTrial has >= 7 bytes */
    sw      zero, 64(sp)            /* skip = 0 */
    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    li      a4, 64
    call    mc_storage_load_pair_safe
    li      t0, 7
    blt     a0, t0, 1f
    lbu     t1, 3(sp)
    lbu     t2, 4(sp)
    lbu     t3, 5(sp)
    lbu     t4, 6(sp)
    slli    t2, t2, 8
    slli    t3, t3, 16
    slli    t4, t4, 24
    or      t1, t1, t2
    or      t1, t1, t3
    or      t1, t1, t4
    sw      t1, 64(sp)
1:
    la      t0, g_esp_booted_slot
    lw      s2, 0(t0)
    xori    t1, s2, 1               /* tgt_slot = 1 - booted */
    sb      t1, 0(sp)
    sb      s2, 1(sp)
    sb      zero, 2(sp)             /* boots = 0 */
    lw      t2, 64(sp)
    sb      t2, 3(sp)
    srli    t3, t2, 8
    sb      t3, 4(sp)
    srli    t3, t2, 16
    sb      t3, 5(sp)
    srli    t3, t2, 24
    sb      t3, 6(sp)

    la      t0, .Lesp_lbl_ver
    addi    t1, sp, 7
    li      t2, ESP_LBL_VER_LEN
2:  lbu     t3, 0(t0)
    sb      t3, 0(t1)
    addi    t0, t0, 1
    addi    t1, t1, 1
    addi    t2, t2, -1
    bnez    t2, 2b

    la      a0, g_esp_flash_ops
    mv      a1, s0
    mv      a2, s1
    mv      a3, sp
    li      a4, (7 + ESP_LBL_VER_LEN)
    call    mc_storage_save_pair_safe
    beqz    a0, .Levta_fail_pop

    xori    a0, s2, 1               /* tgt_slot */
    li      a1, ESP_OTA_STATE_NEW
    call    hal_esp_ota_select_slot
    beqz    a0, .Levta_fail_pop

    li      t0, 1
    la      t1, g_esp_ota_write_locked
    sw      t0, 0(t1)
    la      t1, g_esp_ota_reboot_req
    sw      t0, 0(t1)
    li      a0, OTA_ERR_OK
    j       .Levta_out

.Levta_fail_pop:
    li      a0, OTA_ERR_FLASH_ERROR
.Levta_out:
    lw      s2, 80(sp)
    lw      s1, 84(sp)
    lw      s0, 88(sp)
    lw      ra, 92(sp)
    addi    sp, sp, 96
    ret
.Levta_err:
    li      a0, OTA_ERR_FLASH_ERROR
    ret
