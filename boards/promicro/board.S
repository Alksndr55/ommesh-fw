/* ============================================================================
 * Board Config: nRF52840 Pro Micro DIY (nice!nano + SX1262 + SSD1306 OLED)
 * Pinout from C:\projects\meshcore_rust\firmware\models\promicro\src\board.rs
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"
    .include "board_desc_consts.inc"

    .section .rodata
    .align 2
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_PROMICRO            /* +0  board_id */
    .byte MCEP_BOARD_PROMICRO       /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x03                      /* +3  radio_flags: rx_boost | use_tcxo */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1306         /* +5  disp_type: SSD1306 I2C OLED */
    .byte SERIAL_TYPE_USB           /* +6  serial_type */
    .byte 0                         /* +7  lfclk_src: 0 (RC) */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_BLE | HW_CAP_ADC_MULT | \
           HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456)
    /* +12..+25 Radio SPI & Control pins */
    .byte (32 + 11)                 /* +12 radio_sck:  P1.11 */
    .byte (32 + 15)                 /* +13 radio_mosi: P1.15 */
    .byte 2                         /* +14 radio_miso: P0.02 */
    .byte (32 + 13)                 /* +15 radio_nss:  P1.13 */
    .byte 9                         /* +16 radio_rst:  P0.09 */
    .byte 10                        /* +17 radio_dio_irq: P0.10 */
    .byte 29                        /* +18 radio_busy: P0.29 */
    .byte 17                        /* +19 radio_rxen: P0.17 */
    .byte 13                        /* +20 radio_pwr:  P0.13 (SX1262 supply) */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr:   DIO3 internal */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte 15                        /* +27 led_pin:    P0.15 (active high) */
    .byte (32 + 0)                  /* +28 btn_pin:    P1.00 */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 38                        /* +30 piezo_a_pin: P1.06 */
    .byte 24                        /* +31 piezo_b_pin: P0.24 */
    .byte 39                        /* +32 ext_led_pin: P1.07 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 8                         /* +34 batt_ain:   AIN7 (P0.31) */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin */
    .byte 0                         /* +36 batt_gain:  1/6 (3.6V FS) */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 1815                     /* +38 batt_scale: 1.815 mV/LSB */
    /* +40..+51 I2C, Display & UART pins */
    .byte (32 + 4)                  /* +40 i2c_sda:    P1.04 */
    .byte 11                        /* +41 i2c_scl:    P0.11 */
    .byte BDESC_PIN_NONE            /* +42 disp_sck */
    .byte BDESC_PIN_NONE            /* +43 disp_mosi */
    .byte BDESC_PIN_NONE            /* +44 disp_cs */
    .byte BDESC_PIN_NONE            /* +45 disp_dc */
    .byte BDESC_PIN_NONE            /* +46 disp_rst */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0x3C                      /* +49 disp_i2c_addr: SSD1306 0x3C */
    .byte 6                         /* +50 uart_tx:    P0.06 */
    .byte 8                         /* +51 uart_rx:    P0.08 */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0x000DA000                /* +60 flash_data_addr */
    .word 0x00010000                /* +64 flash_data_size */
    .word 0x0008F000                /* +68 comp_store_base */
    .word 0x00042000                /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_NRF_STD         /* +77 ota_stage_kind */
    .byte 1                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

.Ls_name: .asciz "ProMicro"
.Ls_mfr:  .asciz "ProMicro (ommesh-fw)"

    .text
    .global board_init
    .type board_init, %function
    .thumb_func
board_init:
    push    {r4, lr}
    /* Power SX1262 supply P0.13 high, RXEN P0.17 high (RX), LED P0.15 off, BTN P1.00 pull-up */
    movs    r0, #13;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #17;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #15;        movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 0);  movs r1, #3; bl hal_gpio_cfg_in
    movs    r0, #10;                     bl hal_delay_ms
    bl      hal_radio_gpio_spi_init
    pop     {r4, pc}
    .size board_init, . - board_init
