/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — Seeed XIAO ESP32-C6 + Core2021-HF Board
 * Pinout (matching C:\projects\meshcore_rust\firmware\models\xiao-c6\):
 *   SPI2 CLK = GPIO19, MISO = GPIO20, MOSI = GPIO18, CS = GPIO21
 *   LR2021 DIO11/IRQ = GPIO1, RST = GPIO2, BUSY = GPIO0
 *   LED = GPIO15 (active low), BOOT = GPIO9, I2C = GPIO22/23
 *   Console = USB Serial/JTAG (0x6000F000), 4 MB Flash
 * ============================================================================ */

.include "meshcore_consts.inc"
.include "board_desc_consts.inc"

.section .rodata.xiao_c6_board, "a", @progbits
.align 2
.globl g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_XIAO_C6             /* +0  board_id */
    .byte MCEP_BOARD_XIAO_C6        /* +1  mcep_board_id */
    .byte RADIO_CHIP_LR2021         /* +2  radio_chip */
    .byte 0x01                      /* +3  radio_flags: rx_boost (XTAL, no TCXO) */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_NONE            /* +5  disp_type: headless */
    .byte SERIAL_TYPE_USB           /* +6  serial_type: USB Serial/JTAG */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_LED | HW_CAP_WIFI | HW_CAP_BLE | HW_CAP_OTA_ROLLBACK | \
           HW_CAP_LED_ACT_LOW | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456)
    /* +12..+25 Radio SPI & Control pins */
    .byte 19                        /* +12 radio_sck:  GPIO19 */
    .byte 18                        /* +13 radio_mosi: GPIO18 */
    .byte 20                        /* +14 radio_miso: GPIO20 */
    .byte 21                        /* +15 radio_nss:  GPIO21 */
    .byte 2                         /* +16 radio_rst:  GPIO2 */
    .byte 1                         /* +17 radio_dio_irq: GPIO1 (DIO11) */
    .byte 0                         /* +18 radio_busy: GPIO0 */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte 15                        /* +27 led_pin:    GPIO15 (active low) */
    .byte 9                         /* +28 btn_pin:    GPIO9 (BOOT) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 16                        /* +30 piezo_a_pin: D6 / GPIO16 */
    .byte 17                        /* +31 piezo_b_pin: D7 / GPIO17 */
    .byte 22                        /* +32 ext_led_pin: D4 / GPIO22 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte BDESC_PIN_NONE            /* +34 batt_ain:   none */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin */
    .byte 0                         /* +36 batt_gain */
    .byte 0x12                      /* +37 sync_word_hi (LR2021 private) */
    .hword 0                        /* +38 batt_scale */
    /* +40..+51 I2C, Display & UART pins */
    .byte 22                        /* +40 i2c_sda:    GPIO22 */
    .byte 23                        /* +41 i2c_scl:    GPIO23 */
    .byte BDESC_PIN_NONE            /* +42 disp_sck */
    .byte BDESC_PIN_NONE            /* +43 disp_mosi */
    .byte BDESC_PIN_NONE            /* +44 disp_cs */
    .byte BDESC_PIN_NONE            /* +45 disp_dc */
    .byte BDESC_PIN_NONE            /* +46 disp_rst */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte BDESC_PIN_NONE            /* +50 uart_tx */
    .byte BDESC_PIN_NONE            /* +51 uart_rx */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0                         /* +60 flash_data_addr (ESP partition table) */
    .word 0                         /* +64 flash_data_size */
    .word 0                         /* +68 comp_store_base */
    .word 0                         /* +72 comp_store_size */
    .byte 0x00                      /* +76 sync_word_lo */
    .byte OTA_STAGE_ESP_PART        /* +77 ota_stage_kind */
    .byte 4                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
.size g_board_desc, .-g_board_desc

.Ls_name: .asciz "Xiao C6"
.Ls_mfr:  .asciz "XIAO ESP32-C6 LR2021"

/* ----------------------------------------------------------------------------
 * void board_init()
 *   Initializes USB Serial/JTAG console and GPIO + GPSPI2 for LR2021 radio.
 * ---------------------------------------------------------------------------- */
.section .text.board_init, "ax", @progbits
.balign 4
.globl board_init
.type board_init, @function
board_init:
    addi    sp, sp, -16
    sw      ra, 12(sp)

    call    hal_serial_init
    call    hal_gpio_spi2_init

    /* Enable Seeed XIAO ESP32-C6 RF antenna switch: GPIO3=LOW (power), GPIO14=LOW (internal ceramic antenna) */
    li      t0, 0x60090000                  /* IO_MUX_BASE */
    li      t1, 0x00001000                  /* MCU_SEL = 1 (GPIO) */
    sw      t1, (0x04 + 3*4)(t0)            /* IO_MUX_GPIO3 */
    sw      t1, (0x04 + 14*4)(t0)           /* IO_MUX_GPIO14 */
    li      t0, 0x60091000                  /* GPIO_BASE */
    li      t1, 128                         /* SIG_GPIO_OUT */
    sw      t1, (0x554 + 3*4)(t0)           /* GPIO_FUNC3_OUT_SEL_CFG */
    sw      t1, (0x554 + 14*4)(t0)          /* GPIO_FUNC14_OUT_SEL_CFG */
    li      t1, ((1 << 3) | (1 << 14))
    sw      t1, 0x0C(t0)                    /* GPIO_OUT_W1TC: drive LOW */
    sw      t1, 0x24(t0)                    /* GPIO_ENABLE_W1TS: output enable */

    /* Ensure LED starts off (active-low -> high) */
    li      a0, 0
    call    hal_led_set

    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.size board_init, .-board_init
