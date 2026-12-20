/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — Bare-Metal nRF52840 USBD USB-CDC ACM Driver
 *
 * Implements full-speed USB 2.0 CDC-ACM serial port directly on nRF52840 USBD
 * (0x40027000) with ZERO C/Rust/SoftDevice dependencies:
 *   - VID 0x239A / PID 0x8029 (matches Heltec T096 / Adafruit nRF52840)
 *   - IAD + CDC-ACM Control (EP1IN) + CDC-Data (EP2OUT / EP2IN, 64B Bulk)
 *   - Interrupt-driven USBD_IRQHandler (IRQ 39) -> responds in <10 us even
 *     during display/radio init delays
 *   - nRF52840 Errata 171, 187, and 199 (meshcore-rust DMA task-drop patch)
 *   - nRF52840 meshcore-rust EPOUT auto-rearm fix (SIZE.EPOUT written once!)
 *   - Bulk IN trailing ZLP on exact 64B multiples for Windows usbser.sys
 *   - 1200-baud + DTR falling-edge auto-reboot into Adafruit UF2 bootloader
 *     via POWER->GPREGRET = 0x57 + SCB->AIRCR SYSRESETREQ
 * ============================================================================ */
    .syntax unified
    .cpu cortex-m4
    .thumb
    .include "meshcore_consts.inc"

    /* POWER / CLOCK peripheral (0x40000000) */
    .equ NRF_POWER_BASE,            0x40000000
    .equ CLK_TASKS_HFCLKSTART,      0x000
    .equ CLK_TASKS_HFCLKSTOP,       0x004
    .equ CLK_EVENTS_HFSTARTED,      0x100
    .equ POWER_USBREGSTATUS,        0x438
    .equ POWER_GPREGRET,            0x51C
    .equ DFU_MAGIC_UF2_RESET,       0x57

    /* USBD peripheral (0x40027000) — verified against nrf-pac 0.4.0 nRF52840 */
    .equ NRF_USBD_BASE,             0x40027000
    .equ USBD_TASKS_STARTEPIN0,     0x004
    .equ USBD_TASKS_STARTEPIN2,     0x00C
    .equ USBD_TASKS_STARTEPOUT0,    0x028
    .equ USBD_TASKS_STARTEPOUT2,    0x030
    .equ USBD_TASKS_EP0RCVOUT,      0x04C
    .equ USBD_TASKS_EP0STATUS,      0x050
    .equ USBD_TASKS_EP0STALL,       0x054
    .equ USBD_EVENTS_USBRESET,      0x100
    .equ USBD_EVENTS_ENDEPIN0,      0x108
    .equ USBD_EVENTS_ENDEPIN2,      0x110
    .equ USBD_EVENTS_EP0DATADONE,   0x128
    .equ USBD_EVENTS_ENDEPOUT0,     0x130
    .equ USBD_EVENTS_ENDEPOUT2,     0x138
    .equ USBD_EVENTS_USBEVENT,      0x158
    .equ USBD_EVENTS_EP0SETUP,      0x15C
    .equ USBD_EVENTS_EPDATA,        0x160
    .equ USBD_SHORTS,               0x200
    .equ USBD_INTENSET,             0x304
    .equ USBD_INTENCLR,             0x308
    .equ USBD_EVENTCAUSE,           0x400
    .equ USBD_EPDATASTATUS,         0x46C
    .equ USBD_BMREQUESTTYPE,        0x480
    .equ USBD_BREQUEST,             0x484
    .equ USBD_WVALUEL,              0x488
    .equ USBD_WVALUEH,              0x48C
    .equ USBD_WINDEXL,              0x490
    .equ USBD_WINDEXH,              0x494
    .equ USBD_WLENGTHL,             0x498
    .equ USBD_WLENGTHH,             0x49C
    .equ USBD_SIZE_EPOUT0,          0x4A0
    .equ USBD_SIZE_EPOUT2,          0x4A8
    .equ USBD_ENABLE,               0x500
    .equ USBD_USBPULLUP,            0x504
    .equ USBD_EPINEN,               0x510
    .equ USBD_EPOUTEN,              0x514
    .equ USBD_EPIN0_PTR,            0x600
    .equ USBD_EPIN0_MAXCNT,         0x604
    .equ USBD_EPIN2_PTR,            0x628
    .equ USBD_EPIN2_MAXCNT,         0x62C
    .equ USBD_EPOUT0_PTR,           0x700
    .equ USBD_EPOUT0_MAXCNT,        0x704
    .equ USBD_EPOUT2_PTR,           0x728
    .equ USBD_EPOUT2_MAXCNT,        0x72C
    .equ USBD_ERRATA199_OFF,        0xC1C   /* 0x40027C1C: 0x82 during DMA */

    /* NVIC for USBD IRQ 39 (ISER1/ICER1/ICPR1 bit 7, IPR byte +39 = 0xE000E427) */
    .equ NVIC_ISER1,                0xE000E104
    .equ NVIC_ICER1,                0xE000E184
    .equ NVIC_ICPR1,                0xE000E284
    .equ NVIC_IPR_USBD,             0xE000E427  /* Priority P2 = 0x40 (SoftDevice-safe!) */
    .equ USBD_IRQ_BIT,              (1 << 7)

    /* USBD INTEN mask: USBRESET(0) | EP0DATADONE(10) | USBEVENT(22) | EP0SETUP(23) | EPDATA(24) */
    .equ USBD_INTEN_MASK,           0x01C00401

    .equ USBD_RX_RING_SIZE,         512
    .equ USBD_RX_RING_MASK,         511

/* ============================================================================
 * RAM Buffers & State (4-byte aligned for nRF52840 EasyDMA >= 0x20000000)
 * ============================================================================ */
    .bss
    .align 2
usbd_ep0_buf:       .space 64
usbd_ep2_rx_buf:    .space 64
usbd_ep2_tx_buf:    .space 64
usbd_rx_ring:       .space USBD_RX_RING_SIZE

    .align 2
    .global usbd_rx_head
    .global usbd_rx_tail
usbd_rx_head:       .word 0
usbd_rx_tail:       .word 0
usbd_active:        .word 0
    .global usbd_configured
    .global usbd_irq_cnt
usbd_configured:    .word 0
usbd_irq_cnt:       .word 0
usbd_ep2in_ready:   .word 0
usbd_tx_stalled:    .word 0
usbd_dtr:           .word 0
usbd_boot_req:      .word 0
usbd_ep0_in_ptr:    .word 0
usbd_ep0_in_rem:    .word 0
usbd_ep0_in_zlp:    .word 0
usbd_ep0_out_cmd:   .word 0

    .data
    .align 2
usbd_line_coding:
    .word 115200                    /* dwDTERate */
    .byte 0                         /* bCharFormat: 1 stop bit */
    .byte 0                         /* bParityType: None */
    .byte 8                         /* bDataBits: 8 */
    .byte 0                         /* pad */

    .text

/* ============================================================================
 * Internal nRF52840 USBD Errata 187 & 171 Helpers
 * ============================================================================ */
    .type _usbd_errata_pre_enable, %function
    .thumb_func
_usbd_errata_pre_enable:
    /* Exact Nordic Errata 187 + 171 sequence matching embassy-nrf 0x54078..0x5408e */
    ldr     r0, =0x4006EC00
    movw    r1, #0x9375
    str     r1, [r0]
    movs    r2, #3
    str     r2, [r0, #0x114]        /* *(0x4006ED14) = 3 */
    str     r1, [r0]
    ldr     r2, [r0]
    cbnz    r2, 1f
    str     r1, [r0]
1:
    movs    r2, #0xC0
    str     r2, [r0, #0x14]         /* *(0x4006EC14) = 0xC0 */
    str     r1, [r0]
    dsb
    bx      lr

    .type _usbd_errata_post_enable, %function
    .thumb_func
_usbd_errata_post_enable:
    /* Exact Nordic Errata 171 + 187 post-enable matching embassy-nrf 0x540ce..0x540ee */
    ldr     r0, =0x4006EC00
    movw    r1, #0x9375
    ldr     r2, [r0]
    cbnz    r2, 1f
    str     r1, [r0]
1:
    movs    r2, #0
    str     r2, [r0, #0x14]         /* *(0x4006EC14) = 0 */
    str     r1, [r0]
    str     r1, [r0]                /* unconditional unlock for Erratum 187 clear! */
    str     r2, [r0, #0x114]        /* *(0x4006ED14) = 0 — releases USB PHY onto bus! */
    str     r1, [r0]
    dsb
    bx      lr


/* ============================================================================
 * Internal: _usbd_enable()
 * Enables nRF52840 USBD if VBUS regulator is ready, attaches pullup & IRQ 39.
 * ============================================================================ */
    .type _usbd_enable, %function
    .thumb_func
_usbd_enable:
    push    {r4-r5, lr}
    ldr     r4, =NRF_USBD_BASE
    ldr     r5, =NRF_POWER_BASE

    /* 1. Check VBUS detect (bit 0) via SoftDevice-safe helper — OUTPUTRDY (bit 1)
     *    only asserts AFTER USBD->ENABLE = 1 powers up the 3.3V USB PHY LDO! */
    bl      sd_usbregstatus_get
    tst     r0, #1
    beq     .Lue_done
    bl      sd_is_enabled
    cmp     r0, #0
    bne     1f
    /* Bare-metal (no SoftDevice): ensure 32 MHz HFXO is running for USBD */
    movs    r0, #0
    str     r0, [r5, #CLK_EVENTS_HFSTARTED]
    movs    r0, #1
    str     r0, [r5, #CLK_TASKS_HFCLKSTART]
    ldr     r1, =200000
0:  ldr     r0, [r5, #CLK_EVENTS_HFSTARTED]
    cmp     r0, #0
    bne     2f
    subs    r1, r1, #1
    bne     0b
    b       2f
1:  bl      sd_ensure_usb_hfclk
2:

    /* 2. Mask USBD NVIC IRQ first */
    ldr     r0, =NVIC_ICER1
    movs    r1, #USBD_IRQ_BIT
    str     r1, [r0]

    /* Reset driver software RAM state BEFORE touching USBD */
    movs    r0, #0
    ldr     r1, =usbd_rx_head;     str r0, [r1]
    ldr     r1, =usbd_rx_tail;     str r0, [r1]
    ldr     r1, =usbd_configured;  str r0, [r1]
    ldr     r1, =usbd_ep2in_ready; str r0, [r1]
    ldr     r1, =usbd_dtr;         str r0, [r1]
    ldr     r1, =usbd_boot_req;    str r0, [r1]
    ldr     r1, =usbd_ep0_in_rem;  str r0, [r1]
    ldr     r1, =usbd_ep0_in_zlp;  str r0, [r1]
    ldr     r1, =usbd_ep0_out_cmd; str r0, [r1]

    /* Only disable USBD if bootloader left ENABLE != 0; NEVER write USBD
     * registers while ENABLE == 0 (nRF52840 PS §6.35.5 / Erratum 187)! */
    ldr     r0, [r4, #USBD_ENABLE]
    cmp     r0, #0
    beq     .Lue_se0_wait
    movs    r0, #0
    str     r0, [r4, #USBD_USBPULLUP]
    str     r0, [r4, #USBD_ENABLE]

.Lue_se0_wait:
    /* Hold USB lines in SE0 detach for 120 ms so Windows xHCI cleanly drops
     * the UF2 Mass Storage device before we pull D+ high as CDC-ACM! */
    movs    r0, #120
    bl      hal_delay_ms

.Lue_power_up:
    /* Apply Errata 187 + 171 pre-enable, then USBD->ENABLE = 1 (FIRST USBD write!) */
    bl      _usbd_errata_pre_enable
    movs    r0, #1
    str     r0, [r4, #USBD_ENABLE]

    /* Wait for EVENTCAUSE.READY (bit 11 = 0x800) */
    ldr     r1, =2000000
3:
    ldr     r0, [r4, #USBD_EVENTCAUSE]
    tst     r0, #(1 << 11)
    bne     4f
    subs    r1, r1, #1
    bne     3b
4:
    mov     r0, #(1 << 11)
    str     r0, [r4, #USBD_EVENTCAUSE]
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_USBEVENT]

    bl      _usbd_errata_post_enable

    /* Set USBD IRQ 39 priority = P2 (0x40, SoftDevice-safe!) and enable NVIC BEFORE D+ pull-up */
    ldr     r0, =NVIC_IPR_USBD
    movs    r1, #0x40
    strb    r1, [r0]
    ldr     r0, =USBD_INTEN_MASK
    str     r0, [r4, #USBD_INTENSET]
    ldr     r0, =NVIC_ICPR1
    movs    r1, #USBD_IRQ_BIT
    str     r1, [r0]
    ldr     r0, =NVIC_ISER1
    str     r1, [r0]
    dsb

    /* 5. Wait for 3.3V USB regulator OUTPUTRDY (bit 1) now that USBD is enabled */
    ldr     r5, =2000000
5:
    bl      sd_usbregstatus_get
    tst     r0, #2
    bne     6f
    subs    r5, r5, #1
    bne     5b
6:
    /* Mark active and connect D+ pullup -> Windows enumerates immediately! */
    ldr     r1, =usbd_active
    movs    r0, #1
    str     r0, [r1]
    str     r0, [r4, #USBD_USBPULLUP]

.Lue_done:
    pop     {r4-r5, pc}


/* ============================================================================
 * Internal: _usbd_ep0_send_next() — called from USBD_IRQHandler (r4 = USBD_BASE)
 * Sends next <= 64B chunk (or trailing ZLP) from usbd_ep0_in_ptr via EPIN0 DMA.
 * ============================================================================ */
    .type _usbd_ep0_send_next, %function
    .thumb_func
_usbd_ep0_send_next:
    push    {r5-r7, lr}
    ldr     r5, =usbd_ep0_in_rem
    ldr     r6, [r5]                /* rem */
    ldr     r7, =usbd_ep0_in_ptr
    ldr     r0, [r7]                /* src */

    cmp     r6, #0
    bne     .Lep0s_data
    /* rem == 0: check trailing ZLP */
    ldr     r1, =usbd_ep0_in_zlp
    ldr     r2, [r1]
    cmp     r2, #0
    beq     .Lep0s_ret
    movs    r2, #0
    str     r2, [r1]                /* clear zlp */
    movs    r1, #0                  /* chunk = 0 (ZLP) */
    movs    r2, #1                  /* last = 1 */
    b       .Lep0s_dma

.Lep0s_data:
    mov     r1, r6
    cmp     r1, #64
    it      hi
    movhi   r1, #64                 /* chunk = min(rem, 64) */

    /* Copy chunk from Flash/RAM to RAM usbd_ep0_buf */
    ldr     r2, =usbd_ep0_buf
    movs    r3, #0
1:
    cmp     r3, r1
    bhs     2f
    ldrb    r12, [r0, r3]
    strb    r12, [r2, r3]
    adds    r3, r3, #1
    b       1b
2:
    add     r0, r0, r1
    str     r0, [r7]                /* advance ptr */
    subs    r6, r6, r1
    str     r6, [r5]                /* update rem */

    /* last = (rem == 0 && zlp == 0) */
    movs    r2, #0
    cmp     r6, #0
    bne     .Lep0s_dma
    ldr     r3, =usbd_ep0_in_zlp
    ldr     r3, [r3]
    cmp     r3, #0
    it      eq
    moveq   r2, #1

.Lep0s_dma:
    /* Set SHORTS = EP0DATADONE_EP0STATUS (bit 2) iff last != 0 */
    cmp     r2, #0
    ite     ne
    movne   r0, #4
    moveq   r0, #0
    str     r0, [r4, #USBD_SHORTS]

    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EP0DATADONE]
    str     r0, [r4, #USBD_EVENTS_ENDEPIN0]

    ldr     r2, =usbd_ep0_buf
    str     r2, [r4, #USBD_EPIN0_PTR]
    str     r1, [r4, #USBD_EPIN0_MAXCNT]

    /* Erratum 199: protect EasyDMA transfer */
    movs    r0, #0x82
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_STARTEPIN0]

    ldr     r3, =50000
3:
    ldr     r0, [r4, #USBD_EVENTS_ENDEPIN0]
    cmp     r0, #0
    bne     4f
    subs    r3, r3, #1
    bne     3b
4:
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_ENDEPIN0]
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb

.Lep0s_ret:
    pop     {r5-r7, pc}


/* Helper: start EP0 IN transfer of (r0=ptr, r1=len, r2=wLength), r4=USBD_BASE */
    .type _usbd_ep0_start_in, %function
    .thumb_func
_usbd_ep0_start_in:
    push    {lr}
    movs    r3, #0                  /* zlp = 0 */
    cmp     r1, r2
    blo     1f
    mov     r1, r2                  /* send_len = wLength (exact, no ZLP) */
    b       2f
1:
    /* send_len < wLength: need ZLP iff send_len > 0 && (send_len & 63) == 0 */
    cmp     r1, #0
    beq     2f
    tst     r1, #63
    it      eq
    moveq   r3, #1
2:
    ldr     r12, =usbd_ep0_in_ptr; str r0, [r12]
    ldr     r12, =usbd_ep0_in_rem; str r1, [r12]
    ldr     r12, =usbd_ep0_in_zlp; str r3, [r12]
    bl      _usbd_ep0_send_next
    pop     {pc}


/* ============================================================================
 * USBD_IRQHandler (IRQ 39) — Full USB 2.0 + CDC-ACM Hardware Event Handler
 * ============================================================================ */
    .global USBD_IRQHandler
    .type USBD_IRQHandler, %function
    .thumb_func
USBD_IRQHandler:
    push    {r4-r10, lr}            /* 32 bytes, 8-byte aligned */
    ldr     r0, =usbd_irq_cnt
    ldr     r1, [r0]
    adds    r1, r1, #1
    str     r1, [r0]
    ldr     r4, =NRF_USBD_BASE

    /* 1. EVENTS_USBRESET */
    ldr     r0, [r4, #USBD_EVENTS_USBRESET]
    cmp     r0, #0
    beq     .Lirq_usbevent
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_USBRESET]
    str     r0, [r4, #USBD_SHORTS]
    movs    r1, #1
    str     r1, [r4, #USBD_EPINEN]
    str     r1, [r4, #USBD_EPOUTEN]
    ldr     r1, =0xFFFFFFFF
    str     r1, [r4, #USBD_EPDATASTATUS]
    ldr     r1, =usbd_configured;  str r0, [r1]
    ldr     r1, =usbd_ep2in_ready; str r0, [r1]
    ldr     r1, =usbd_dtr;         str r0, [r1]
    ldr     r1, =usbd_ep0_in_rem;  str r0, [r1]
    ldr     r1, =usbd_ep0_in_zlp;  str r0, [r1]
    ldr     r1, =usbd_ep0_out_cmd; str r0, [r1]

.Lirq_usbevent:
    /* 2. EVENTS_USBEVENT (ack all EVENTCAUSE flags cleanly) */
    ldr     r0, [r4, #USBD_EVENTS_USBEVENT]
    cmp     r0, #0
    beq     .Lirq_ep0setup
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_USBEVENT]
    ldr     r0, [r4, #USBD_EVENTCAUSE]
    str     r0, [r4, #USBD_EVENTCAUSE]

.Lirq_ep0setup:
    /* 3. EVENTS_EP0SETUP */
    ldr     r0, [r4, #USBD_EVENTS_EP0SETUP]
    cmp     r0, #0
    beq     .Lirq_ep0data
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EP0SETUP]
    str     r0, [r4, #USBD_SHORTS]
    ldr     r1, =usbd_ep0_in_rem;  str r0, [r1]
    ldr     r1, =usbd_ep0_in_zlp;  str r0, [r1]
    ldr     r1, =usbd_ep0_out_cmd; str r0, [r1]

    /* Load SETUP fields: r5=bmReqType, r6=bReq, r7=wValue, r8=wIndex, r9=wLength */
    ldr     r5, [r4, #USBD_BMREQUESTTYPE]; ands r5, r5, #0xFF
    ldr     r6, [r4, #USBD_BREQUEST];      ands r6, r6, #0xFF
    ldr     r7, [r4, #USBD_WVALUEL];       ands r7, r7, #0xFF
    ldr     r0, [r4, #USBD_WVALUEH];       ands r0, r0, #0xFF
    orr     r7, r7, r0, lsl #8
    ldr     r8, [r4, #USBD_WINDEXL];       ands r8, r8, #0xFF
    ldr     r0, [r4, #USBD_WINDEXH];       ands r0, r0, #0xFF
    orr     r8, r8, r0, lsl #8
    ldr     r9, [r4, #USBD_WLENGTHL];      ands r9, r9, #0xFF
    ldr     r0, [r4, #USBD_WLENGTHH];      ands r0, r0, #0xFF
    orr     r9, r9, r0, lsl #8

    /* Dispatch by bmRequestType */
    cmp     r5, #0x80
    beq     .Lsup_std_dev_in
    cmp     r5, #0x81
    beq     .Lsup_std_if_in
    cmp     r5, #0x82
    beq     .Lsup_std_if_in
    cmp     r5, #0x00
    beq     .Lsup_std_dev_out
    cmp     r5, #0x01
    beq     .Lsup_std_if_out
    cmp     r5, #0x02
    beq     .Lsup_std_if_out
    cmp     r5, #0x21
    beq     .Lsup_cls_if_out
    cmp     r5, #0xA1
    beq     .Lsup_cls_if_in
    b       .Lsup_stall

/* --- Standard Device IN (0x80) --- */
.Lsup_std_dev_in:
    cmp     r6, #0x06               /* GET_DESCRIPTOR */
    beq     .Lsup_get_desc
    cmp     r6, #0x00               /* GET_STATUS */
    beq     .Lsup_send_zero2
    cmp     r6, #0x08               /* GET_CONFIGURATION */
    bne     .Lsup_stall
    ldr     r0, =usbd_configured
    movs    r1, #1
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data

.Lsup_get_desc:
    lsrs    r0, r7, #8              /* desc_type */
    ands    r1, r7, #0xFF           /* desc_idx */
    cmp     r0, #1                  /* DEVICE */
    bne     1f
    ldr     r0, =.Lusb_desc_dev
    movs    r1, #18
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data
1:
    cmp     r0, #2                  /* CONFIGURATION */
    bne     2f
    ldr     r0, =.Lusb_desc_cfg
    movs    r1, #70
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data
2:
    cmp     r0, #3                  /* STRING */
    bne     .Lsup_stall
    cmp     r1, #0
    bne     3f
    ldr     r0, =.Lusb_str0
    movs    r1, #4
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data
3:
    cmp     r1, #1
    bne     4f
    ldr     r0, =.Lusb_str1
    movs    r1, #24
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data
4:
    cmp     r1, #2
    bne     5f
    ldr     r0, =.Lusb_str2
    movs    r1, #20
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data
5:
    cmp     r1, #3
    bne     .Lsup_stall
    ldr     r0, =.Lusb_str3
    movs    r1, #20
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data

/* --- Standard Interface / Endpoint IN (0x81 / 0x82) --- */
.Lsup_std_if_in:
    cmp     r6, #0x00               /* GET_STATUS */
    beq     .Lsup_send_zero2
    cmp     r6, #0x0A               /* GET_INTERFACE */
    bne     .Lsup_stall
    ldr     r0, =.Lusb_zero2
    movs    r1, #1
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data

.Lsup_send_zero2:
    ldr     r0, =.Lusb_zero2
    movs    r1, #2
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data

/* --- Standard Device OUT (0x00) --- */
.Lsup_std_dev_out:
    cmp     r6, #0x05               /* SET_ADDRESS (HW handles; accept if seen) */
    beq     .Lsup_status_ok
    cmp     r6, #0x01               /* CLEAR_FEATURE */
    beq     .Lsup_status_ok
    cmp     r6, #0x03               /* SET_FEATURE */
    beq     .Lsup_status_ok
    cmp     r6, #0x09               /* SET_CONFIGURATION */
    bne     .Lsup_stall

    ands    r0, r7, #0xFF
    cmp     r0, #0
    beq     .Lsup_unconf
    movs    r0, #1
    ldr     r1, =usbd_configured;  str r0, [r1]
    ldr     r1, =usbd_ep2in_ready; str r0, [r1]
    /* Enable EP0 + EP1IN + EP2IN (0x07) and EP0 + EP2OUT (0x05) */
    movs    r0, #0x07
    str     r0, [r4, #USBD_EPINEN]
    movs    r0, #0x05
    str     r0, [r4, #USBD_EPOUTEN]
    /* Arm EP2OUT ONCE by writing 0 to SIZE.EPOUT[2] */
    movs    r0, #0
    str     r0, [r4, #USBD_SIZE_EPOUT2]
    b       .Lsup_status_ok

.Lsup_unconf:
    movs    r0, #0
    ldr     r1, =usbd_configured;  str r0, [r1]
    ldr     r1, =usbd_ep2in_ready; str r0, [r1]
    movs    r0, #1
    str     r0, [r4, #USBD_EPINEN]
    str     r0, [r4, #USBD_EPOUTEN]
    b       .Lsup_status_ok

/* --- Standard Interface / Endpoint OUT (0x01 / 0x02) --- */
.Lsup_std_if_out:
    cmp     r6, #0x0B               /* SET_INTERFACE */
    beq     .Lsup_status_ok
    cmp     r6, #0x01               /* CLEAR_FEATURE */
    beq     .Lsup_status_ok
    cmp     r6, #0x03               /* SET_FEATURE */
    beq     .Lsup_status_ok
    b       .Lsup_stall

/* --- CDC Class Interface OUT (0x21) --- */
.Lsup_cls_if_out:
    cmp     r6, #0x20               /* SET_LINE_CODING (7-byte OUT data stage) */
    bne     1f
    ldr     r1, =usbd_ep0_out_cmd
    movs    r0, #0x20
    str     r0, [r1]
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EP0DATADONE]
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_EP0RCVOUT]
    b       .Lirq_ep0data
1:
    cmp     r6, #0x22               /* SET_CONTROL_LINE_STATE (DTR = bit 0) */
    bne     2f
    ands    r0, r7, #1              /* new_dtr */
    ldr     r1, =usbd_dtr
    ldr     r2, [r1]                /* old_dtr */
    str     r0, [r1]
    cmp     r0, #0
    beq     10f
    ldr     r1, =usbd_tx_stalled
    movs    r3, #0
    str     r3, [r1]
10:
    /* Status stage first so Windows receives clean ACK */
    movs    r3, #1
    str     r3, [r4, #USBD_TASKS_EP0STATUS]
    /* 1200-baud touch: falling edge of DTR while dwDTERate == 1200 -> UF2 bootloader! */
    cmp     r2, #0
    beq     .Lirq_ep0data
    cmp     r0, #0
    bne     .Lirq_ep0data
    ldr     r1, =usbd_line_coding
    ldr     r2, [r1]
    movw    r3, #1200
    cmp     r2, r3
    bne     .Lirq_ep0data
    ldr     r1, =usbd_boot_req
    movs    r0, #1
    str     r0, [r1]
    b       .Lirq_ep0data
2:
    cmp     r6, #0x23               /* SEND_BREAK */
    beq     .Lsup_status_ok
    cmp     r6, #0x00               /* SEND_ENCAPSULATED_COMMAND */
    bne     .Lsup_stall
    cmp     r9, #0
    beq     .Lsup_status_ok
    ldr     r1, =usbd_ep0_out_cmd
    movs    r0, #0xFF
    str     r0, [r1]
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EP0DATADONE]
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_EP0RCVOUT]
    b       .Lirq_ep0data

/* --- CDC Class Interface IN (0xA1) --- */
.Lsup_cls_if_in:
    cmp     r6, #0x21               /* GET_LINE_CODING */
    bne     .Lsup_stall
    ldr     r0, =usbd_line_coding
    movs    r1, #7
    mov     r2, r9
    bl      _usbd_ep0_start_in
    b       .Lirq_ep0data

.Lsup_status_ok:
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_EP0STATUS]
    b       .Lirq_ep0data

.Lsup_stall:
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_EP0STALL]

.Lirq_ep0data:
    /* 4. EVENTS_EP0DATADONE */
    ldr     r0, [r4, #USBD_EVENTS_EP0DATADONE]
    cmp     r0, #0
    beq     .Lirq_epdata
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EP0DATADONE]

    /* Check if completing an EP0 OUT data stage (SET_LINE_CODING) */
    ldr     r5, =usbd_ep0_out_cmd
    ldr     r6, [r5]
    cmp     r6, #0
    beq     .Lirq_ep0_in_cont
    movs    r0, #0
    str     r0, [r5]

    ldr     r7, [r4, #USBD_SIZE_EPOUT0]
    cmp     r7, #64
    it      hi
    movhi   r7, #64
    ldr     r8, =usbd_ep0_buf
    str     r8, [r4, #USBD_EPOUT0_PTR]
    str     r7, [r4, #USBD_EPOUT0_MAXCNT]
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_ENDEPOUT0]
    movs    r0, #0x82
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_STARTEPOUT0]
    ldr     r3, =50000
1:
    ldr     r0, [r4, #USBD_EVENTS_ENDEPOUT0]
    cmp     r0, #0
    bne     2f
    subs    r3, r3, #1
    bne     1b
2:
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_ENDEPOUT0]
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb

    cmp     r6, #0x20
    bne     3f
    cmp     r7, #7
    blo     3f
    ldr     r9, =usbd_line_coding
    movs    r1, #0
4:
    ldrb    r2, [r8, r1]
    strb    r2, [r9, r1]
    adds    r1, r1, #1
    cmp     r1, #7
    blo     4b
3:
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_EP0STATUS]
    b       .Lirq_epdata

.Lirq_ep0_in_cont:
    /* Continue multi-packet EP0 IN if remaining bytes or trailing ZLP */
    ldr     r0, =usbd_ep0_in_rem; ldr r0, [r0]
    ldr     r1, =usbd_ep0_in_zlp; ldr r1, [r1]
    orrs    r0, r0, r1
    beq     1f
    bl      _usbd_ep0_send_next
    b       .Lirq_epdata
1:
    movs    r0, #0
    str     r0, [r4, #USBD_SHORTS]

.Lirq_epdata:
    /* 5. EVENTS_EPDATA (EP2IN completed / EP2OUT packet received) */
    ldr     r0, [r4, #USBD_EVENTS_EPDATA]
    cmp     r0, #0
    beq     .Lirq_done
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_EPDATA]
    ldr     r5, [r4, #USBD_EPDATASTATUS]
    str     r5, [r4, #USBD_EPDATASTATUS]   /* W1C */

    /* Bit 2 = EP2IN sent to host -> mark TX ready & clear stall flag */
    tst     r5, #(1 << 2)
    beq     .Lirq_chk_out2
    ldr     r0, =usbd_ep2in_ready
    movs    r1, #1
    str     r1, [r0]
    ldr     r0, =usbd_tx_stalled
    movs    r1, #0
    str     r1, [r0]

.Lirq_chk_out2:
    /* Bit 18 (16 + 2) = EP2OUT received from host */
    tst     r5, #(1 << 18)
    beq     .Lirq_done

    ldr     r6, [r4, #USBD_SIZE_EPOUT2]
    cmp     r6, #64
    it      hi
    movhi   r6, #64
    ldr     r7, =usbd_ep2_rx_buf
    str     r7, [r4, #USBD_EPOUT2_PTR]
    str     r6, [r4, #USBD_EPOUT2_MAXCNT]
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_ENDEPOUT2]
    movs    r0, #0x82
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb
    movs    r0, #1
    str     r0, [r4, #USBD_TASKS_STARTEPOUT2]
    ldr     r3, =50000
1:
    ldr     r0, [r4, #USBD_EVENTS_ENDEPOUT2]
    cmp     r0, #0
    bne     2f
    subs    r3, r3, #1
    bne     1b
2:
    movs    r0, #0
    str     r0, [r4, #USBD_EVENTS_ENDEPOUT2]
    str     r0, [r4, #USBD_ERRATA199_OFF]
    dsb
    /* Note (meshcore-rust patch): do NOT write SIZE.EPOUT[2] here; HW auto-rearms! */

    /* Push received bytes [0..r6) into 512B circular RX ring */
    cmp     r6, #0
    beq     .Lirq_done
    ldr     r8, =usbd_rx_ring
    ldr     r9, =usbd_rx_head
    ldr     r10, [r9]               /* head */
    ldr     r12, =usbd_rx_tail
    ldr     r12, [r12]              /* tail */
    movs    r1, #0
3:
    adds    r2, r10, #1
    ubfx    r2, r2, #0, #9
    cmp     r2, r12
    beq     4f                      /* ring full */
    ldrb    r3, [r7, r1]
    strb    r3, [r8, r10]
    mov     r10, r2
    adds    r1, r1, #1
    cmp     r1, r6
    blo     3b
4:
    str     r10, [r9]

.Lirq_done:
    dsb
    pop     {r4-r10, pc}
    .size USBD_IRQHandler, . - USBD_IRQHandler
    .ltorg


/* ============================================================================
 * Public HAL API: hal_serial_init, hal_usbd_poll, hal_enter_uf2_bootloader,
 *                 hal_serial_write, hal_serial_read_byte
 * ============================================================================ */

    .global hal_enter_uf2_bootloader
    .type hal_enter_uf2_bootloader, %function
    .thumb_func
hal_enter_uf2_bootloader:
    push    {r4, lr}
    movs    r0, #50
    bl      hal_delay_ms
    ldr     r4, =NRF_USBD_BASE
    movs    r0, #0
    str     r0, [r4, #USBD_USBPULLUP]
    str     r0, [r4, #USBD_ENABLE]
    /* Gracefully disconnect active BLE link & disable SoftDevice before GPREGRET UF2 reset */
    bl      sd_ble_stop
    ldr     r0, =NRF_POWER_BASE
    movs    r1, #DFU_MAGIC_UF2_RESET
    str     r1, [r0, #POWER_GPREGRET]
    dsb
    bl      hal_reboot
    pop     {r4, pc}
    .size hal_enter_uf2_bootloader, . - hal_enter_uf2_bootloader


    .global hal_serial_init
    .type hal_serial_init, %function
    .thumb_func
hal_serial_init:
    push    {lr}
    bl      _usbd_enable
    pop     {pc}
    .size hal_serial_init, . - hal_serial_init


    .global hal_serial_poll
    .type hal_serial_poll, %function
    .thumb_func
hal_serial_poll:
    .global hal_usbd_poll
    .type hal_usbd_poll, %function
    .thumb_func
hal_usbd_poll:
    push    {r4, lr}
    /* Check deferred 1200-baud UF2 bootloader reboot request */
    ldr     r0, =usbd_boot_req
    ldr     r1, [r0]
    cmp     r1, #0
    beq     1f
    movs    r1, #0
    str     r1, [r0]
    bl      hal_enter_uf2_bootloader
1:
    /* Hot-plug & clean unplug support:
     *   - Booted on battery & USB plugged in -> attach USBD + HFXO
     *   - USB unplugged while active -> disable USBD, mask IRQ 39, release HFXO! */
    ldr     r4, =usbd_active
    ldr     r1, [r4]
    cmp     r1, #0
    bne     2f
    bl      sd_usbregstatus_get
    tst     r0, #1
    beq     3f
    bl      _usbd_enable
    b       3f
2:
    bl      sd_usbregstatus_get
    tst     r0, #1
    bne     3f
    ldr     r0, =NRF_USBD_BASE
    ldr     r1, =USBD_INTEN_MASK
    str     r1, [r0, #USBD_INTENCLR]
    movs    r1, #0
    str     r1, [r0, #USBD_USBPULLUP]
    str     r1, [r0, #USBD_ENABLE]
    ldr     r0, =NVIC_ICER1
    movs    r1, #USBD_IRQ_BIT
    str     r1, [r0]
    ldr     r0, =NVIC_ICPR1
    str     r1, [r0]
    movs    r1, #0
    str     r1, [r4]                /* usbd_active = 0 */
    ldr     r0, =usbd_configured; str r1, [r0]
    ldr     r0, =usbd_dtr;        str r1, [r0]
    bl      sd_is_enabled
    cmp     r0, #0
    beq     21f
    bl      sd_release_usb_hfclk
    b       3f
21: ldr     r0, =NRF_POWER_BASE
    movs    r1, #1
    str     r1, [r0, #CLK_TASKS_HFCLKSTOP]
3:
    pop     {r4, pc}
    .size hal_usbd_poll, . - hal_usbd_poll

/* u32 hal_usb_host_active(void) -> 1 if USB CDC-ACM host enumerated, else 0 */
    .section .text.hal_usb_host_active, "ax", %progbits
    .global hal_usb_host_active
    .type hal_usb_host_active, %function
    .thumb_func
hal_usb_host_active:
    ldr     r0, =usbd_configured
    ldr     r0, [r0]
    cmp     r0, #0
    it      ne
    movne   r0, #1
    bx      lr
    .size hal_usb_host_active, . - hal_usb_host_active

/* u32 hal_is_ext_powered(void) -> 1 if VBUS 5V present, else 0 */
    .section .text.hal_is_ext_powered, "ax", %progbits
    .global hal_is_ext_powered
    .type hal_is_ext_powered, %function
    .thumb_func
hal_is_ext_powered:
    push    {lr}
    bl      sd_usbregstatus_get
    ands    r0, r0, #1
    pop     {pc}
    .size hal_is_ext_powered, . - hal_is_ext_powered
    .text


/* ----------------------------------------------------------------------------
 * void hal_serial_write(const u8 *buf, u32 len)
 * Sends bytes over USB CDC-ACM Bulk EP2IN in <=64B packets (+ ZLP on 64B mult).
 * Bounded 250ms timeout per packet so firmware never hangs if host isn't reading.
 * ---------------------------------------------------------------------------- */
    .global hal_serial_try_write
    .type hal_serial_try_write, %function
    .thumb_func
hal_serial_try_write:
    .global hal_serial_write
    .type hal_serial_write, %function
    .thumb_func
hal_serial_write:
    push    {r4-r10, lr}
    mov     r4, r0                  /* src */
    mov     r5, r1                  /* rem */
    cmp     r5, #0
    beq     .Lsw_ok
    ldr     r0, =usbd_configured
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsw_fail

    /* Remember whether exact non-zero multiple of 64 needs trailing ZLP */
    movs    r9, #0
    tst     r5, #63
    it      eq
    moveq   r9, #1

    ldr     r6, =NRF_USBD_BASE

.Lsw_next:
    cmp     r5, #0
    bne     .Lsw_has_data
    cmp     r9, #0
    beq     .Lsw_ok
    movs    r9, #0                  /* send single ZLP */
    movs    r7, #0
    b       .Lsw_wait_ready

.Lsw_has_data:
    mov     r7, r5
    cmp     r7, #64
    it      hi
    movhi   r7, #64                 /* chunk = min(rem, 64) */

    /* Copy chunk into RAM bounce buffer (handles Flash or RAM src) */
    ldr     r2, =usbd_ep2_tx_buf
    movs    r0, #0
1:
    ldrb    r1, [r4, r0]
    strb    r1, [r2, r0]
    adds    r0, r0, #1
    cmp     r0, r7
    blo     1b

.Lsw_wait_ready:
    /* Fast path: if EP2IN is free, send immediately (even if host left DTR=0) */
    ldr     r0, =usbd_ep2in_ready
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lsw_start_dma
    /* If no terminal opened COM port (DTR=0) or previous write stalled, drop in 0 ms
     * so BLE/LoRa loops are NEVER blocked by an unread USB CDC endpoint! */
    ldr     r0, =usbd_dtr
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsw_fail
    ldr     r0, =usbd_tx_stalled
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lsw_fail
    bl      hal_millis
    mov     r8, r0                  /* start_ms */
2:
    ldr     r0, =usbd_configured
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsw_fail
    ldr     r0, =usbd_ep2in_ready
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lsw_start_dma
    bl      hal_wdt_feed
    bl      hal_millis
    subs    r0, r0, r8
    cmp     r0, #50
    blo     2b
    /* Timed out waiting for host IN read -> latch stall until host drains EP2IN */
    ldr     r0, =usbd_tx_stalled
    movs    r1, #1
    str     r1, [r0]
    b       .Lsw_fail

.Lsw_start_dma:
    /* Critical section (~2 us) masks app IRQs (P2+ via BASEPRI=0x40) without
     * masking SoftDevice radio/timer IRQs (P0/P1)! */
    movs    r0, #0x40
    msr     basepri, r0
    isb
    ldr     r0, =usbd_ep2in_ready
    movs    r1, #0
    str     r1, [r0]
    ldr     r2, =usbd_ep2_tx_buf
    str     r2, [r6, #USBD_EPIN2_PTR]
    str     r7, [r6, #USBD_EPIN2_MAXCNT]
    str     r1, [r6, #USBD_EVENTS_ENDEPIN2]
    movs    r0, #0x82
    str     r0, [r6, #USBD_ERRATA199_OFF]
    dsb
    movs    r0, #1
    str     r0, [r6, #USBD_TASKS_STARTEPIN2]
    ldr     r3, =50000
3:
    ldr     r0, [r6, #USBD_EVENTS_ENDEPIN2]
    cmp     r0, #0
    bne     4f
    subs    r3, r3, #1
    bne     3b
4:
    movs    r0, #0
    str     r0, [r6, #USBD_EVENTS_ENDEPIN2]
    str     r0, [r6, #USBD_ERRATA199_OFF]
    dsb
    msr     basepri, r0

    add     r4, r4, r7
    sub     r5, r5, r7
    b       .Lsw_next

.Lsw_ok:
    movs    r0, #1
    pop     {r4-r10, pc}
.Lsw_fail:
    movs    r0, #0
    pop     {r4-r10, pc}
    .size hal_serial_write, . - hal_serial_write


/* ----------------------------------------------------------------------------
 * i32 hal_serial_read_byte()
 * Non-blocking pop from USB CDC-ACM RX ring buffer: 0..255 or -1 if empty.
 * ---------------------------------------------------------------------------- */
    .global hal_serial_read_byte
    .type hal_serial_read_byte, %function
    .thumb_func
hal_serial_read_byte:
    ldr     r1, =usbd_rx_head
    ldr     r2, =usbd_rx_tail
    ldr     r0, [r1]
    ldr     r3, [r2]
    cmp     r0, r3
    beq     1f
    ldr     r1, =usbd_rx_ring
    ldrb    r0, [r1, r3]
    adds    r3, r3, #1
    ubfx    r3, r3, #0, #9
    str     r3, [r2]
    bx      lr
1:
    mov     r0, #-1
    bx      lr
    .size hal_serial_read_byte, . - hal_serial_read_byte


/* ============================================================================
 * USB 2.0 CDC-ACM Descriptors (Read-Only Flash; copied to RAM by EP0 DMA)
 * ============================================================================ */
    .section .rodata
    .align 2

.Lusb_zero2:
    .byte 0x00, 0x00

/* Device Descriptor (18 bytes) */
.Lusb_desc_dev:
    .byte 18, 1                     /* bLength=18, DEVICE */
    .byte 0x00, 0x02                /* bcdUSB = 2.00 */
    .byte 0xEF, 0x02, 0x01          /* Misc / Common / IAD */
    .byte 64                        /* bMaxPacketSize0 = 64 */
    .byte 0x9A, 0x23                /* idVendor  = 0x239A */
    .byte 0x29, 0x80                /* idProduct = 0x8029 */
    .byte 0x00, 0x01                /* bcdDevice = 1.00 */
    .byte 1, 2, 3                   /* Manufacturer, Product, Serial strings */
    .byte 1                         /* bNumConfigurations = 1 */

/* Configuration Descriptor + IAD + CDC Comm + CDC Data (70 bytes total) */
.Lusb_desc_cfg:
    /* Configuration (9B) */
    .byte 9, 2, 70, 0, 2, 1, 0, 0x80, 250
    /* IAD (8B): interfaces 0..1 = CDC-ACM */
    .byte 8, 0x0B, 0, 2, 0x02, 0x02, 0x00, 0
    /* Interface 0: CDC Control (9B) */
    .byte 9, 4, 0, 0, 1, 0x02, 0x02, 0x00, 0
    /* CDC Header Functional (5B): CDC 1.10 */
    .byte 5, 0x24, 0x00, 0x10, 0x01
    /* CDC ACM Functional (4B): Line Coding + Control Line State */
    .byte 4, 0x24, 0x02, 0x02
    /* CDC Union Functional (5B): master=0, slave=1 */
    .byte 5, 0x24, 0x06, 0x00, 0x01
    /* EP1 IN Interrupt (7B): 0x81, MPS=8, interval=255 */
    .byte 7, 5, 0x81, 0x03, 0x08, 0x00, 0xFF
    /* Interface 1: CDC Data (9B) */
    .byte 9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0
    /* EP2 OUT Bulk (7B): 0x02, MPS=64 */
    .byte 7, 5, 0x02, 0x02, 0x40, 0x00, 0x00
    /* EP2 IN Bulk (7B): 0x82, MPS=64 */
    .byte 7, 5, 0x82, 0x02, 0x40, 0x00, 0x00

/* String 0: English US (4B) */
.Lusb_str0:
    .byte 4, 3, 0x09, 0x04

/* String 1: "Heltec T096" (24B) */
.Lusb_str1:
    .byte 24, 3
    .hword 'H','e','l','t','e','c',' ','T','0','9','6'

/* String 2: "ommesh-fw" (20B) */
.Lusb_str2:
    .byte 20, 3
    .hword 'o','m','m','e','s','h','-','f','w'

/* String 3: "OMFW-T096" (20B) */
.Lusb_str3:
    .byte 20, 3
    .hword 'O','M','F','W','-','T','0','9','6'
