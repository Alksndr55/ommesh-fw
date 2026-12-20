/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — LilyGo LoRa32 T3-S3 (4 MB Flash)
 * Pinout from C:\projects\meshcore_rust\firmware\models\t3s3:
 *   - SX1262 (SPI2): NSS=7, SCK=5, MOSI=6, MISO=3, RST=8, BUSY=34, DIO1=33
 *   - No FEM, no Heltec RX register patch (DIO2 RF switch, DIO3 1.8V TCXO)
 *   - OLED SSD1306 (I2C0): SDA=18, SCL=17, RST=21 (swapped vs Heltec!)
 *   - TX LED=37 (active HIGH), BOOT BTN=0
 *   - Battery: ADC1 GPIO1 (always-on 100k/100k divider, no enable switch)
 *   - Console: Native USB-Serial/JTAG (0x60038000), 4 MB Flash
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .section .rodata
    .align 4
.Lboard_name:
    .asciz "LilyGo T3-S3"
.Lboard_mfr:
    .asciz "ommesh-fw ESP32-S3"

    .align 4
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_T3S3                /* +0  board_id */
    .byte MCEP_BOARD_T3S3           /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x03                      /* +3  radio_flags: boost|tcxo (no rx_patch, no fem) */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1306         /* +5  disp_type: SSD1306 I2C OLED */
    .byte SERIAL_TYPE_USB           /* +6  serial_type: USB_SERIAL_JTAG */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_BLE | \
           HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | \
           HW_CAP_DEFAULT_PIN_123456)
    /* +12..+25 Radio SPI & Control pins */
    .byte 5                         /* +12 radio_sck  (GPIO5) */
    .byte 6                         /* +13 radio_mosi (GPIO6) */
    .byte 3                         /* +14 radio_miso (GPIO3) */
    .byte 7                         /* +15 radio_nss  (GPIO7) */
    .byte 8                         /* +16 radio_rst  (GPIO8) */
    .byte 33                        /* +17 radio_dio_irq (GPIO33) */
    .byte 34                        /* +18 radio_busy (GPIO34) */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte 37                        /* +27 led_pin (GPIO37, active HIGH) */
    .byte 0                         /* +28 btn_pin (GPIO0, BOOT) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 15                        /* +30 piezo_a_pin: GPIO15 */
    .byte 16                        /* +31 piezo_b_pin: GPIO16 */
    .byte 47                        /* +32 ext_led_pin: GPIO47 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 1                         /* +34 batt_ain (GPIO1 / ADC1) */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin (always wired) */
    .byte 0                         /* +36 batt_gain */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 2000                     /* +38 batt_scale: 2.0x divider */
    /* +40..+51 I2C, Display & UART pins */
    .byte 18                        /* +40 i2c_sda (I2C0 SDA = GPIO18) */
    .byte 17                        /* +41 i2c_scl (I2C0 SCL = GPIO17) */
    .byte BDESC_PIN_NONE            /* +42 disp_sck */
    .byte BDESC_PIN_NONE            /* +43 disp_mosi */
    .byte BDESC_PIN_NONE            /* +44 disp_cs */
    .byte BDESC_PIN_NONE            /* +45 disp_dc */
    .byte 21                        /* +46 disp_rst (OLED RST = GPIO21) */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0x3C                      /* +49 disp_i2c_addr */
    .byte BDESC_PIN_NONE            /* +50 uart_tx */
    .byte BDESC_PIN_NONE            /* +51 uart_rx */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Lboard_name              /* +52 name_ptr */
    .word .Lboard_mfr               /* +56 mfr_ptr */
    .word 0                         /* +60 flash_data_addr */
    .word 0                         /* +64 flash_data_size */
    .word 0                         /* +68 comp_store_base */
    .word 0                         /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_ESP_PART        /* +77 ota_stage_kind */
    .byte 4                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

    .text

    .align 4
    .global board_init
    .type board_init, @function
board_init:
    entry   sp, 32

    /* TX LED (GPIO37 output LOW) and BOOT button (GPIO0 input pullup) */
    movi    a10, 37
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 37
    call8   hal_gpio_set_output
    movi    a10, 0
    movi    a11, 1
    call8   hal_gpio_set_input

    /* Initialize USB-Serial/JTAG, GPSPI2 (SCK5/MOSI6/MISO3/NSS7), and SSD1306 OLED */
    call8   hal_serial_init
    call8   hal_spi_init
    call8   hal_display_init

    retw.n
    .size board_init, .-board_init
