/* ============================================================================
 * Board Config: Heltec MeshPocket (nRF52840 + SX1262 + SSD1680 250x122 E-Paper)
 * Pinout from C:\projects\meshcore_rust\firmware\models\mesh-pocket\src\board.rs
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
    .byte BOARD_MESHPOCKET          /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_MESH_POCKET /* +1 mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x03                      /* +3  radio_flags: rx_boost | use_tcxo */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1680         /* +5  disp_type: SSD1680 250x122 E-Paper */
    .byte SERIAL_TYPE_USB           /* +6  serial_type */
    .byte 1                         /* +7  lfclk_src: 1 (External XTAL) */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_BLE | HW_CAP_ADC_MULT | \
           HW_CAP_LED_ACT_LOW | HW_CAP_BATT_EN_ACT_HIGH)
    /* +12..+25 Radio SPI & Control pins */
    .byte 4                         /* +12 radio_sck:  P0.04 */
    .byte 5                         /* +13 radio_mosi: P0.05 */
    .byte (32 + 9)                  /* +14 radio_miso: P1.09 */
    .byte 26                        /* +15 radio_nss:  P0.26 */
    .byte 12                        /* +16 radio_rst:  P0.12 */
    .byte 16                        /* +17 radio_dio_irq: P0.16 */
    .byte 15                        /* +18 radio_busy: P0.15 */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen: DIO2 */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr:   DIO3 internal */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte 13                        /* +27 led_pin:    P0.13 (active low) */
    .byte (32 + 10)                 /* +28 btn_pin:    P1.10 */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 7                         /* +30 piezo_a_pin: P0.07 */
    .byte 6                         /* +31 piezo_b_pin: P0.06 */
    .byte BDESC_PIN_NONE            /* +32 ext_led_pin: none */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 6                         /* +34 batt_ain:   AIN5 (P0.29) */
    .byte (32 + 2)                  /* +35 batt_en_pin: P1.02 (divider enable) */
    .byte 0                         /* +36 batt_gain:  1/6 (3.6V FS) */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 4307                     /* +38 batt_scale: 4.307 mV/LSB */
    /* +40..+51 I2C, Display & UART pins */
    .byte (32 + 15)                 /* +40 i2c_sda:    P1.15 */
    .byte (32 + 13)                 /* +41 i2c_scl:    P1.13 */
    .byte 22                        /* +42 disp_sck:   P0.22 */
    .byte 20                        /* +43 disp_mosi:  P0.20 */
    .byte 24                        /* +44 disp_cs:    P0.24 */
    .byte 31                        /* +45 disp_dc:    P0.31 */
    .byte (32 + 4)                  /* +46 disp_rst:   P1.04 */
    .byte (32 + 6)                  /* +47 disp_busy:  P1.06 */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte BDESC_PIN_NONE            /* +50 uart_tx:    USB only */
    .byte BDESC_PIN_NONE            /* +51 uart_rx:    USB only */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0x000D4000                /* +60 flash_data_addr */
    .word 0x00010000                /* +64 flash_data_size */
    .word 0x0009C000                /* +68 comp_store_base */
    .word 0x00038000                /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_NRF_MESHPOCKET  /* +77 ota_stage_kind */
    .byte 1                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

.Ls_name: .asciz "Heltec MeshPocket"
.Ls_mfr:  .asciz "MeshPocket (ommesh-fw)"

    .text
    .global board_init
    .type board_init, %function
    .thumb_func
board_init:
    push    {r4, lr}
    /* LED P0.13 off (high), BATT_EN P1.02 low, BTN P1.10 pull-up */
    movs    r0, #13;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #(32 + 2);  movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 10); movs r1, #3; bl hal_gpio_cfg_in
    bl      hal_radio_gpio_spi_init
    pop     {r4, pc}
    .size board_init, . - board_init
