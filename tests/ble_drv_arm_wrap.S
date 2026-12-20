/* ============================================================================
 * QEMU Test Wrapper for ARM nRF52840 SoftDevice S140 Driver (softdevice_svc.S)
 *
 * Intercepts `svc #imm` ONLY in this test translation unit via an assembler
 * macro, preserving r1-r3, r12, lr (matching real Cortex-M4 SVC semantics)
 * and dispatching to C `qemu_sd_svc_handler(svc_num, r0, r1, r2, r3)`.
 * Firmware builds NEVER compile this file — real firmware binaries stay
 * bit-for-bit identical.
 * ============================================================================ */
    .syntax unified
    .cpu cortex-m4
    .thumb

    .macro svc imm
    push    {r1, r2, r3, r12, lr}
    sub     sp, sp, #12             /* keep sp 8-byte aligned; sp+0 = 5th arg (r3) */
    str     r3, [sp, #0]
    mov     r3, r2                  /* arg3 = orig r2 */
    mov     r2, r1                  /* arg2 = orig r1 */
    mov     r1, r0                  /* arg1 = orig r0 */
    movs    r0, \imm                /* arg0 = svc_num */
    bl      qemu_sd_svc_handler
    add     sp, sp, #12
    pop     {r1, r2, r3, r12, lr}
    .endm

#include "../arch/arm/hal/softdevice_svc.S"

    .purgem svc

    /* Exercise the wait in isolation. Only the test reboot stub returns. */
    .global qemu_sd_wait_flash_done
    .thumb_set qemu_sd_wait_flash_done, _sd_wait_flash_done

    .section .text.qemu_sd_helpers, "ax", %progbits
    .balign 4
    .global qemu_sd_set_enabled
    .type qemu_sd_set_enabled, %function
    .thumb_func
qemu_sd_set_enabled:
    ldr     r1, =sd_enabled_flag
    str     r0, [r1]
    bx      lr

    .global qemu_sd_get_sh_own_enc
    .type qemu_sd_get_sh_own_enc, %function
    .thumb_func
qemu_sd_get_sh_own_enc:
    ldr     r0, =sh_own_enc
    bx      lr

    .global qemu_sd_get_sh_peer_id
    .type qemu_sd_get_sh_peer_id, %function
    .thumb_func
qemu_sd_get_sh_peer_id:
    ldr     r0, =sh_peer_id
    bx      lr

    .global qemu_sd_get_sh_own_pk
    .type qemu_sd_get_sh_own_pk, %function
    .thumb_func
qemu_sd_get_sh_own_pk:
    ldr     r0, =sh_own_pk
    bx      lr

    .global qemu_sd_get_ble_priv_be
    .type qemu_sd_get_ble_priv_be, %function
    .thumb_func
qemu_sd_get_ble_priv_be:
    ldr     r0, =ble_priv_be
    bx      lr

    .global qemu_sd_reset_state
    .type qemu_sd_reset_state, %function
    .thumb_func
qemu_sd_reset_state:
    movs    r0, #0
    ldr     r1, =sd_ble_running;         str r0, [r1]
    ldr     r1, =g_ble_connected;        str r0, [r1]
    ldr     r1, =g_ui_ble_pin;           str r0, [r1]
    ldr     r1, =g_ui_ble_pin_active;    str r0, [r1]
    ldr     r1, =g_ui_ble_redraw;        str r0, [r1]
    ldr     r1, =g_sd_bond_cnt;          str r0, [r1]
    ldr     r1, =g_sd_bonds_dirty;       str r0, [r1]
    ldr     r1, =ble_pair_failures;      str r0, [r1]
    ldr     r1, =ble_pair_lock_until_ms; str r0, [r1]
    ldr     r1, =ble_rxq_head;           str r0, [r1]
    ldr     r1, =ble_rxq_tail;           str r0, [r1]
    ldr     r1, =ble_rxq_count;          str r0, [r1]
    ldr     r1, =ble_txq_head;           str r0, [r1]
    ldr     r1, =ble_txq_tail;           str r0, [r1]
    ldr     r1, =ble_txq_count;          str r0, [r1]
    ldr     r1, =ble_authenticated;      strb r0, [r1]
    ldr     r1, =ble_pairing_started;    strb r0, [r1]
    movw    r0, #0xFFFF
    ldr     r1, =ble_conn_handle;        strh r0, [r1]
    movs    r0, #0xFF
    ldr     r1, =ble_adv_handle;         strb r0, [r1]
    bx      lr
