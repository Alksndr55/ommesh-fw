/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — Heltec Wireless Paper (8 MB Flash)
 * Pinout from C:\projects\meshcore_rust\firmware\models\heltec\paper:
 *   - SX1262 (SPI2): NSS=8, SCK=9, MOSI=10, MISO=11, RST=12, BUSY=13, DIO1=14
 *   - E-paper (SSD1682 / FC1 250x122): MOSI=2, SCK=3, CS=4, DC=5, RST=6, BUSY=7
 *   - VEXT=45 (active LOW, powers radio & e-paper), TX LED=18, PRG BTN=0
 *   - Battery: ADC2 GPIO20, Divider Enable GPIO19 (active LOW)
 *   - Console: UART0 (0x60000000, CP2102 bridge), 8 MB Flash
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .section .rodata
    .align 4
.Lboard_name:
    .asciz "Heltec Paper"
.Lboard_mfr:
    .asciz "ommesh-fw ESP32-S3"

    .align 4
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_HELTEC_PAPER        /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_PAPER   /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x07                      /* +3  radio_flags: boost|tcxo|rx_patch */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1682_FC1     /* +5  disp_type: SSD1682 / FC1 SPI e-paper */
    .byte SERIAL_TYPE_UART0         /* +6  serial_type: UART0 (CP2102) */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_BLE | \
           HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_VEXT_ACT_LOW | \
           HW_CAP_BATT_POL_FLIP | HW_CAP_DEFAULT_PIN_123456)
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
    .byte 45                        /* +26 vext_pin (GPIO45, active LOW) */
    .byte 18                        /* +27 led_pin (GPIO18, active HIGH) */
    .byte 0                         /* +28 btn_pin (GPIO0, PRG) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte BDESC_PIN_NONE            /* +30 piezo_a_pin: none */
    .byte BDESC_PIN_NONE            /* +31 piezo_b_pin: none */
    .byte BDESC_PIN_NONE            /* +32 ext_led_pin: none */
    .byte 1                         /* +33 alert_outputs: onboard LED only */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 20                        /* +34 batt_ain (GPIO20 / ADC2) */
    .byte 19                        /* +35 batt_en_pin (GPIO19, active LOW) */
    .byte 0                         /* +36 batt_gain */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 2000                     /* +38 batt_scale: 2.0x divider */
    /* +40..+51 I2C, Display & UART pins */
    .byte BDESC_PIN_NONE            /* +40 i2c_sda: none */
    .byte BDESC_PIN_NONE            /* +41 i2c_scl: none */
    .byte 3                         /* +42 disp_sck  (EPD SCK  = GPIO3) */
    .byte 2                         /* +43 disp_mosi (EPD MOSI = GPIO2) */
    .byte 4                         /* +44 disp_cs   (EPD CS   = GPIO4) */
    .byte 5                         /* +45 disp_dc   (EPD DC   = GPIO5) */
    .byte 6                         /* +46 disp_rst  (EPD RST  = GPIO6) */
    .byte 7                         /* +47 disp_busy (EPD BUSY = GPIO7) */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0                         /* +49 disp_i2c_addr */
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

    /* Enable VEXT rail (GPIO45 LOW — powers SX1262 and e-paper!) + 20ms settle */
    movi    a10, 45
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 45
    call8   hal_gpio_set_output
    movi    a10, 20
    call8   hal_delay_ms

    /* TX LED (GPIO18 output LOW) and PRG button (GPIO0 input pullup) */
    movi    a10, 18
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 18
    call8   hal_gpio_set_output
    movi    a10, 0
    movi    a11, 1
    call8   hal_gpio_set_input

    /* Initialize UART0 (CP2102), GPSPI2, and SSD1682 e-paper */
    call8   hal_serial_init
    call8   hal_spi_init
    call8   hal_display_init

    retw.n
    .size board_init, .-board_init
