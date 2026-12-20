/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Serial HAL
 * Supports BOTH:
 *   - USB_SERIAL_JTAG (0x60038000): Heltec V4, LilyGo T3-S3 (serial_type = 0)
 *   - UART0           (0x60000000): Heltec V3, Wireless Paper (serial_type = 1)
 * Windowed ABI, dc232b + ESP32-S3 compatible.
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

.equ UART0_BASE,                0x60000000
.equ UART_FIFO_OFF,             0x00
.equ UART_CLKDIV_OFF,           0x14
.equ UART_STATUS_OFF,           0x1C
.equ UART_CLK_CONF_OFF,         0x78
.equ UART_ID_OFF,               0x80

.equ USB_JTAG_BASE,             0x60038000
.equ USB_JTAG_EP1_OFF,          0x00
.equ USB_JTAG_EP1_CONF_OFF,     0x04
.equ USB_JTAG_FRAM_NUM_OFF,     0x24


    .weak g_ps_state
    .weak g_esp_sim_flash_ptr
    .weak g_s3_ble_running
    .weak hal_ble_poll
    .weak hal_millis

    .bss
    .align 4
g_usb_jtag_stalled: .space 4

    .text

/* ----------------------------------------------------------------------------
 * void hal_serial_init(void)
 *   For UART0 (serial_type == 1): ensures 115200 baud divider (40MHz / 115200
 *   = 347 = 0x15B, frac = 4). USB_SERIAL_JTAG is already active from ROM boot.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_init
    .type hal_serial_init, @function
hal_serial_init:
    entry   sp, 16
    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    beqz    a8, .Lsinit_done

    /* Lock UART0 core clock to 40 MHz XTAL (SCLK_SEL=3, div=1, TX/RX/SCLK_EN=1)
     * so 115200 baud stays exact across 40 MHz XTAL <-> 80 MHz PLL CPU scaling. */
    movi    a5, UART0_BASE
    movi    a9, 50000
.Lsinit_drain:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    beqz    a8, .Lsinit_clk
    addi    a9, a9, -1
    bnez    a9, .Lsinit_drain
.Lsinit_clk:
    movi    a8, 0x03700000          /* RX_SCLK_EN(25)|TX_SCLK_EN(24)|SCLK_EN(22)|SCLK_SEL=3(21:20), div=1 */
    s32i    a8, a5, UART_CLK_CONF_OFF
    movi    a8, (4 << 20) | 347     /* 40 MHz / 115200 = 347.222 -> int=347, frag=4 */
    s32i    a8, a5, UART_CLKDIV_OFF
    movi    a8, 0x80000500          /* HIGH_SPEED=0, REG_UPDATE=1 -> sync into UART core clock */
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 50000
.Lsinit_sync:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lsinit_done
    addi    a9, a9, -1
    bnez    a9, .Lsinit_sync
.Lsinit_done:
    retw.n
    .size hal_serial_init, .-hal_serial_init


/* ----------------------------------------------------------------------------
 * void hal_serial_write(const u8 *buf, u32 len)
 *   a2 = buf, a3 = len
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_try_write
    .type hal_serial_try_write, @function
hal_serial_try_write:
    .global hal_serial_write
    .type hal_serial_write, @function
hal_serial_write:
    entry   sp, 32
    beqz    a3, .Lsw_ok

    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Lsw_uart0

    /* --- USB_SERIAL_JTAG (0x60038000) with fast stall latch --- */
    movi    a5, USB_JTAG_BASE
    movi    a6, g_usb_jtag_stalled
.Lsw_usb_loop:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lsw_usb_ready
    /* Endpoint full: drop in 0 us if already latched stalled, else bounded <1 ms wait */
    l32i    a8, a6, 0
    bnez    a8, .Lsw_fail
    movi    a9, 4000
.Lsw_usb_wait:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lsw_usb_ready
    addi    a9, a9, -1
    bnez    a9, .Lsw_usb_wait
    movi    a8, 1
    s32i    a8, a6, 0               /* latch stalled until EP frees or host sends RX */
    j       .Lsw_fail
.Lsw_usb_ready:
    movi    a8, 0
    s32i    a8, a6, 0
.Lsw_usb_put:
    l8ui    a8, a2, 0
    s32i    a8, a5, USB_JTAG_EP1_OFF
    memw
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lsw_usb_loop

    /* Flush TX endpoint packet via WR_DONE (bit 0) */
    movi    a8, 1
    s32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    memw
    j       .Lsw_ok

    /* --- UART0 (0x60000000): bounded wait + BLE poll while TXFIFO >= 120 --- */
.Lsw_uart0:
    movi    a5, UART0_BASE
.Lsw_u0_next:
    movi    a6, 200000              /* bounded spin per byte so UART0 never hangs */
.Lsw_u0_loop:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    movi    a9, 120
    bltu    a8, a9, .Lsw_u0_put
    addi    a6, a6, -1
    beqz    a6, .Lsw_fail
    movi    a8, g_s3_ble_running
    beqz    a8, .Lsw_u0_loop
    l32i    a8, a8, 0
    beqz    a8, .Lsw_u0_loop
    movi    a8, hal_ble_poll
    beqz    a8, .Lsw_u0_loop
    movi    a8, hal_millis
    beqz    a8, .Lsw_u0_loop
    callx8  a8                      /* a10 = now_ms (a2,a3,a5,a6 preserved) */
    movi    a8, hal_ble_poll
    callx8  a8
    j       .Lsw_u0_loop
.Lsw_u0_put:
    l8ui    a8, a2, 0
    s32i    a8, a5, UART_FIFO_OFF
    memw
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lsw_u0_next

.Lsw_ok:
    movi    a2, 1
    retw.n
.Lsw_fail:
    movi    a2, 0
    retw.n
    .size hal_serial_write, .-hal_serial_write


/* ----------------------------------------------------------------------------
 * i32 hal_serial_read_byte(void)
 *   Non-blocking read: returns 0..255 or -1 if no byte is available.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_read_byte
    .type hal_serial_read_byte, @function
hal_serial_read_byte:
    entry   sp, 16

    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Lsr_uart0

    /* --- USB_SERIAL_JTAG (0x60038000) --- */
    movi    a5, USB_JTAG_BASE
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbci    a8, 2, .Lsr_empty       /* bit 2 = SERIAL_OUT_EP_DATA_AVAIL */
    movi    a4, g_usb_jtag_stalled
    movi    a8, 0
    s32i    a8, a4, 0               /* host active -> unlatch TX stall */
    l32i    a2, a5, USB_JTAG_EP1_OFF
    extui   a2, a2, 0, 8
    retw.n

    /* --- UART0 (0x60000000) --- */
.Lsr_uart0:
    movi    a5, UART0_BASE
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8            /* RXFIFO_CNT */
    beqz    a8, .Lsr_empty
    l32i    a2, a5, UART_FIFO_OFF
    extui   a2, a2, 0, 8
    retw.n

.Lsr_empty:
    movi    a2, -1
    retw.n
    .size hal_serial_read_byte, .-hal_serial_read_byte

    .align 4
    .global hal_dbg_ch
    .type hal_dbg_ch, @function
hal_dbg_ch:
    /* a2 = char -> writes 1 byte + WR_DONE directly to USB_SERIAL_JTAG (0x60038000) */
    entry   sp, 16
    movi    a5, USB_JTAG_BASE
    s32i    a2, a5, USB_JTAG_EP1_OFF
    movi    a8, 1
    s32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    memw
    retw.n
    .size hal_dbg_ch, .-hal_dbg_ch

/* ----------------------------------------------------------------------------
 * u32 hal_usb_host_active(void) -> 1 if USB-Serial/JTAG host active, else 0
 *   Always returns 0 on UART0 CP2102 boards (Heltec V3, Heltec Paper) and QEMU.
 *   On native USB-Serial/JTAG boards (Heltec V4, T3-S3), tracks SOF counter
 *   changes in USB_SERIAL_JTAG_FRAM_NUM (0x60038024) within 3000 ms window.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_poll, "ax", @progbits
    .align 4
    .global hal_serial_poll
    .type hal_serial_poll, @function
hal_serial_poll:
    entry   sp, 16
    retw.n
    .size hal_serial_poll, .-hal_serial_poll

    .section .text.hal_usb_host_active, "ax", @progbits
    .align 4
    .global hal_is_ext_powered
    .type hal_is_ext_powered, @function
hal_is_ext_powered:
    .global hal_usb_host_active
    .type hal_usb_host_active, @function
hal_usb_host_active:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Luha_no
1:
    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Luha_no

    movi    a4, USB_JTAG_BASE
    l32i    a4, a4, USB_JTAG_FRAM_NUM_OFF
    extui   a4, a4, 0, 11           /* FRAM_NUM[10:0] */
    call8   hal_millis
    mov     a5, a10                 /* now_ms */

    movi    a6, g_ps_state
    beqz    a6, .Luha_no
    l16ui   a8, a6, PS_OFF_LAST_SOF_NUM
    beq     a4, a8, .Luha_same
    s16i    a4, a6, PS_OFF_LAST_SOF_NUM
    s32i    a5, a6, PS_OFF_LAST_SOF_MS
    movi    a8, 1
    s8i     a8, a6, PS_OFF_USB_ACTIVE
    movi    a2, 1
    retw.n

.Luha_same:
    l32i    a8, a6, PS_OFF_LAST_SOF_MS
    bnez    a8, 2f
    beqz    a4, .Luha_clear
2:
    sub     a9, a5, a8
    movi    a10, 3000
    bgeu    a9, a10, .Luha_clear
    movi    a8, 1
    s8i     a8, a6, PS_OFF_USB_ACTIVE
    movi    a2, 1
    retw.n

.Luha_clear:
    movi    a8, 0
    s8i     a8, a6, PS_OFF_USB_ACTIVE
.Luha_no:
    movi    a2, 0
    retw.n
    .size hal_usb_host_active, .-hal_usb_host_active
