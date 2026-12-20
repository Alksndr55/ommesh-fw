/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — ESP32-C6 USB Serial/JTAG Driver
 * Peripheral:
 *   USB_DEVICE = 0x6000F000
 *     +0x00 EP1      (CDC-ACM TX/RX FIFO byte access)
 *     +0x04 EP1_CONF (bit0=WR_DONE, bit1=SERIAL_IN_EP_DATA_FREE, bit2=OUT_AVAIL)
 *   PCR        = 0x60096000
 *     +0x8C USB_DEVICE_CONF (bit0=CLK_EN, bit1=RST_EN)
 * Exports:
 *   hal_serial_init()
 *   hal_serial_write(const u8 *buf, u32 len)
 *   hal_serial_read_byte() -> i32 (0..255 or -1 if no byte available)
 * ============================================================================ */

.include "meshcore_consts.inc"

.weak g_esp_sim_flash_ptr
.weak g_ps_state

.equ PCR_BASE,                  0x60096000
.equ PCR_USB_DEVICE_CONF,       0x8C

.equ USB_JTAG_BASE,             0x6000F000
.equ USB_EP1,                   0x00
.equ USB_EP1_CONF,              0x04
.equ USB_FRAM_NUM,              0x24

.equ USB_CONF_WR_DONE,          (1 << 0)
.equ USB_CONF_TX_FREE,          (1 << 1)
.equ USB_CONF_RX_AVAIL,         (1 << 2)

/* ----------------------------------------------------------------------------
 * void hal_serial_init()
 * ---------------------------------------------------------------------------- */
.section .text.hal_serial_init, "ax", @progbits
.balign 4
.globl hal_serial_init
.type hal_serial_init, @function
hal_serial_init:
    li      t0, PCR_BASE
    lw      t1, PCR_USB_DEVICE_CONF(t0)
    ori     t1, t1, 1                   /* CLK_EN */
    andi    t1, t1, ~2                  /* clear RST_EN */
    sw      t1, PCR_USB_DEVICE_CONF(t0)
    ret
.size hal_serial_init, .-hal_serial_init

/* ----------------------------------------------------------------------------
 * void hal_serial_write(const u8 *buf, u32 len)
 *   a0 = buf, a1 = len
 *   Writes bytes into USB Serial/JTAG IN EP1 FIFO and flushes with WR_DONE.
 *   Uses a bounded spin count so disconnected USB never blocks indefinitely.
 * ---------------------------------------------------------------------------- */
.section .text.hal_serial_write, "ax", @progbits
.balign 4
.globl hal_serial_try_write
.type hal_serial_try_write, @function
hal_serial_try_write:
.globl hal_serial_write
.type hal_serial_write, @function
hal_serial_write:
    beqz    a1, .Lusbw_ok
    beqz    a0, .Lusbw_fail

    li      t0, USB_JTAG_BASE
    li      t4, 0                       /* bytes written in current 64B USB pkt */
.Lusbw_loop:
    beqz    a1, .Lusbw_flush

    /* Wait for TX FIFO room (bounded spin) */
    li      t2, 100000
.Lusbw_wait:
    lw      t1, USB_EP1_CONF(t0)
    andi    t1, t1, USB_CONF_TX_FREE
    bnez    t1, .Lusbw_send
    addi    t2, t2, -1
    bnez    t2, .Lusbw_wait
.Lusbw_fail:
    li      a0, 0
    ret                                 /* USB host not draining; report failure */

.Lusbw_send:
    lbu     t3, 0(a0)
    sw      t3, USB_EP1(t0)
    addi    a0, a0, 1
    addi    a1, a1, -1
    addi    t4, t4, 1
    li      t5, 64
    bltu    t4, t5, .Lusbw_loop
    /* Flush full 64-byte USB packet */
    li      t1, USB_CONF_WR_DONE
    sw      t1, USB_EP1_CONF(t0)
    li      t4, 0
    j       .Lusbw_loop

.Lusbw_flush:
    beqz    t4, .Lusbw_ok
    li      t1, USB_CONF_WR_DONE
    sw      t1, USB_EP1_CONF(t0)
.Lusbw_ok:
    li      a0, 1
    ret
.size hal_serial_write, .-hal_serial_write

/* ----------------------------------------------------------------------------
 * i32 hal_serial_read_byte()
 *   Returns received byte (0..255) or -1 if RX FIFO is empty.
 * ---------------------------------------------------------------------------- */
.section .text.hal_serial_read_byte, "ax", @progbits
.balign 4
.globl hal_serial_read_byte
.type hal_serial_read_byte, @function
hal_serial_read_byte:
    li      t0, USB_JTAG_BASE
    lw      t1, USB_EP1_CONF(t0)
    andi    t1, t1, USB_CONF_RX_AVAIL
    beqz    t1, .Lusbr_empty
    lbu     a0, USB_EP1(t0)
    ret
.Lusbr_empty:
    li      a0, -1
    ret
.size hal_serial_read_byte, .-hal_serial_read_byte

/* ----------------------------------------------------------------------------
 * u32 hal_usb_host_active(void) -> 1 if USB host SOF seen within last 3000 ms
 *   Reads USB_DEVICE.FRAM_NUM (0x6000F024) & 0x7FF and updates g_ps_state.
 * ---------------------------------------------------------------------------- */
.section .text.hal_serial_poll, "ax", @progbits
.balign 4
.globl hal_serial_poll
.type hal_serial_poll, @function
hal_serial_poll:
    ret
.size hal_serial_poll, .-hal_serial_poll

.section .text.hal_usb_host_active, "ax", @progbits
.balign 4
.globl hal_is_ext_powered
.type hal_is_ext_powered, @function
hal_is_ext_powered:
.globl hal_usb_host_active
.type hal_usb_host_active, @function
hal_usb_host_active:
    la      t0, g_esp_sim_flash_ptr
    beqz    t0, 1f
    lw      t0, 0(t0)
    bnez    t0, .Luha_zero
1:  la      t0, g_ps_state
    beqz    t0, .Luha_zero

    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)

    mv      s0, t0
    li      t0, USB_JTAG_BASE
    lw      s1, USB_FRAM_NUM(t0)
    andi    s1, s1, 0x7FF

    call    hal_millis                  /* a0 = now_ms */
    lhu     t1, PS_OFF_LAST_SOF_NUM(s0)
    beq     s1, t1, .Luha_same
    sh      s1, PS_OFF_LAST_SOF_NUM(s0)
    bnez    a0, 2f
    li      a0, 1                       /* avoid 0 sentinel at boot ms=0 */
2:  sw      a0, PS_OFF_LAST_SOF_MS(s0)
    li      t2, 1
    j       .Luha_store

.Luha_same:
    lw      t1, PS_OFF_LAST_SOF_MS(s0)
    li      t2, 0
    beqz    t1, .Luha_store
    sub     t3, a0, t1
    li      t4, 3000
    bgeu    t3, t4, .Luha_store
    li      t2, 1

.Luha_store:
    sb      t2, PS_OFF_USB_ACTIVE(s0)
    mv      a0, t2
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
.Luha_zero:
    li      a0, 0
    ret
.size hal_usb_host_active, .-hal_usb_host_active
