/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — Heltec WiFi LoRa 32 V3 (8 MB Flash)
 * Pinout from C:\projects\meshcore_rust\firmware\models\heltec\{shared,v3}:
 *   - SX1262 (SPI2): NSS=8, SCK=9, MOSI=10, MISO=11, RST=12, BUSY=13, DIO1=14
 *   - No FEM (SX1262 drives antenna via DIO2 RF switch, default TX = 22 dBm)
 *   - VEXT=36 (active LOW), TX LED=35, PRG BTN=0
 *   - OLED SSD1306 (I2C0): SDA=17, SCL=18, RST=21
 *   - Battery: ADC1 GPIO1, Divider Enable GPIO37 (V3.1 LOW / V3.2 HIGH)
 *   - Console: UART0 (0x60000000, CP2102 bridge TX=43, RX=44), 8 MB Flash
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .section .rodata
    .align 4
.Lboard_name:
    .asciz "Heltec V3"
.Lboard_mfr:
    .asciz "ommesh-fw ESP32-S3"

    .align 4
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_HELTEC_V3           /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_V3      /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x07                      /* +3  radio_flags: boost|tcxo|rx_patch */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1306         /* +5  disp_type: SSD1306 I2C OLED */
    .byte SERIAL_TYPE_UART0         /* +6  serial_type: UART0 (CP2102) */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_BLE | \
           HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_VEXT_ACT_LOW | \
           HW_CAP_BATT_POL_FLIP | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456)
    /* +12..+25 Radio SPI & Control pins */
    .byte 9                         /* +12 radio_sck */
    .byte 10                        /* +13 radio_mosi */
    .byte 11                        /* +14 radio_miso */
    .byte 8                         /* +15 radio_nss */
    .byte 12                        /* +16 radio_rst */
    .byte 14                        /* +17 radio_dio_irq */
    .byte 13                        /* +18 radio_busy */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte 36                        /* +26 vext_pin (GPIO36, active LOW) */
    .byte 35                        /* +27 led_pin (GPIO35, active HIGH) */
    .byte 0                         /* +28 btn_pin (GPIO0, PRG) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 4                         /* +30 piezo_a_pin: GPIO4 */
    .byte 6                         /* +31 piezo_b_pin: GPIO6 */
    .byte 7                         /* +32 ext_led_pin: GPIO7 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 1                         /* +34 batt_ain (GPIO1 / ADC1) */
    .byte 37                        /* +35 batt_en_pin (GPIO37) */
    .byte 0                         /* +36 batt_gain */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 4900                     /* +38 batt_scale: 4.9x divider */
    /* +40..+51 I2C, Display & UART pins */
    .byte 17                        /* +40 i2c_sda (I2C0 SDA = GPIO17) */
    .byte 18                        /* +41 i2c_scl (I2C0 SCL = GPIO18) */
    .byte BDESC_PIN_NONE            /* +42 disp_sck */
    .byte BDESC_PIN_NONE            /* +43 disp_mosi */
    .byte BDESC_PIN_NONE            /* +44 disp_cs */
    .byte BDESC_PIN_NONE            /* +45 disp_dc */
    .byte 21                        /* +46 disp_rst (OLED RST = GPIO21) */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0x3C                      /* +49 disp_i2c_addr */
    .byte 43                        /* +50 uart_tx */
    .byte 44                        /* +51 uart_rx */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Lboard_name              /* +52 name_ptr */
    .word .Lboard_mfr               /* +56 mfr_ptr */
    .word 0                         /* +60 flash_data_addr */
    .word 0                         /* +64 flash_data_size */
    .word 0                         /* +68 comp_store_base */
    .word 0                         /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_ESP_PART        /* +77 ota_stage_kind */
    .byte 8                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

    .text

    .align 4
    .global board_init
    .type board_init, @function
board_init:
    entry   sp, 32

    /* Enable VEXT rail (GPIO36 LOW) + 20ms settle */
    movi    a10, 36
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 36
    call8   hal_gpio_set_output
    movi    a10, 20
    call8   hal_delay_ms

    /* TX LED (GPIO35 output LOW) and PRG button (GPIO0 input pullup) */
    movi    a10, 35
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 35
    call8   hal_gpio_set_output
    movi    a10, 0
    movi    a11, 1
    call8   hal_gpio_set_input

    /* Initialize UART0 (CP2102), GPSPI2, and SSD1306 OLED */
    call8   hal_serial_init
    call8   hal_spi_init
    call8   hal_display_init

    retw.n
    .size board_init, .-board_init
