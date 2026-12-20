/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — SRAM-Resident nRF52840 NVMC OTA Apply Routines
 *
 * Placed in .data.sram_ota_apply ("awx") so Reset_Handler copies both routines
 * into executable SRAM before any flash page at 0x26000.. is erased/written.
 * Extracted from src/app/app_common.c so src/app/ stays 100% pure C.
 * ============================================================================ */
    .syntax unified
    .cpu cortex-m4
    .thumb

    .section .data.sram_ota_apply, "awx", %progbits
    .balign 4

/* ----------------------------------------------------------------------------
 * void _sram_switch_to_installer(u32 app_start=r0, u32 inst_sp=r1, u32 inst_reset=r2)
 * Erases page 0 (0x26000), writes installer vector (reset, then SP last), resets.
 * ---------------------------------------------------------------------------- */
    .global _sram_switch_to_installer
    .type _sram_switch_to_installer, %function
    .thumb_func
_sram_switch_to_installer:
    cpsid   i
    movw    r3, #0x0600
    movt    r3, #0x4001             /* NRF_WDT->RR[0] */
    movw    r4, #0x4635
    movt    r4, #0x6E52             /* WDT_RR_RELOAD = 0x6E524635 */
    str     r4, [r3, #0]
    movw    r3, #0xE000
    movt    r3, #0x4001             /* NRF_NVMC */
1:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 1b
    movs    r4, #2; str r4, [r3, #0x504]    /* EEN */
2:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 2b
    str     r0, [r3, #0x508]                /* ERASEPAGE */
3:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 3b
    movs    r4, #1; str r4, [r3, #0x504]    /* WEN */
4:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 4b
    str     r2, [r0, #4]                    /* Reset_Handler first */
5:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 5b
    str     r1, [r0, #0]                    /* Initial SP last (atomic commit) */
6:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 6b
    movs    r4, #0; str r4, [r3, #0x504]    /* REN */
    movw    r3, #0x051C
    movt    r3, #0x4000             /* NRF_POWER->GPREGRET = 0 */
    str     r4, [r3, #0]
    dsb
    movw    r3, #0xED0C
    movt    r3, #0xE000             /* SCB->AIRCR */
    movw    r4, #0x0004
    movt    r4, #0x05FA             /* VECTKEY | SYSRESETREQ */
    str     r4, [r3, #0]
    dsb
7:  b       7b
    .size _sram_switch_to_installer, . - _sram_switch_to_installer

/* ----------------------------------------------------------------------------
 * void _sram_nvmc_apply_app(u32 len_aligned=r0, u32 stage_base=r1)
 * Copies pages 1..N-1 from stage_base -> 0x26000.., then page 0 LAST with word 0
 * (SP) written last for power-loss safety, then triggers SYSRESETREQ.
 * Precondition: len_aligned <= stage_base - 0x26000 (src and dst disjoint).
 * ---------------------------------------------------------------------------- */
    .balign 4
    .global _sram_nvmc_apply_app
    .type _sram_nvmc_apply_app, %function
    .thumb_func
_sram_nvmc_apply_app:
    cpsid   i
    mov     r8, r1                  /* stage_base */
    movw    r1, #0x0600
    movt    r1, #0x4001             /* NRF_WDT->RR[0] */
    movw    r2, #0x4635
    movt    r2, #0x6E52             /* WDT_RR_RELOAD */
    str     r2, [r1, #0]
    movw    r7, #4095
    adds    r0, r0, r7
    bic     r0, r0, r7
    cmp     r0, #4096
    blo     30f
    movw    r3, #0xE000
    movt    r3, #0x4001             /* NRF_NVMC */
    movw    r4, #0x7000
    movt    r4, #0x0002             /* dst = 0x27000 (page 1) */
    add.w   r5, r8, #4096           /* src = stage_base + 4096 */
    movw    r6, #0x6000
    movt    r6, #0x0002
    adds    r6, r6, r0              /* end = 0x26000 + len_aligned */
10:
    cmp     r4, r6
    bhs     20f
    str     r2, [r1, #0]            /* WDT feed per page */
11: ldr     r7, [r3, #0x400]; tst r7, #1; beq 11b
    movs    r7, #2; str r7, [r3, #0x504]    /* EEN */
12: ldr     r7, [r3, #0x400]; tst r7, #1; beq 12b
    str     r4, [r3, #0x508]                /* ERASEPAGE */
13: ldr     r7, [r3, #0x400]; tst r7, #1; beq 13b
    movs    r7, #1; str r7, [r3, #0x504]    /* WEN */
14: ldr     r7, [r3, #0x400]; tst r7, #1; beq 14b
    movw    r12, #1024
15:
    ldr     r7, [r5], #4
    str     r7, [r4], #4
16: ldr     r7, [r3, #0x400]; tst r7, #1; beq 16b
    subs    r12, r12, #1
    bne     15b
    movs    r7, #0; str r7, [r3, #0x504]    /* REN */
    b       10b
20:
    /* Page 0 (0x26000) LAST, words descending so word 0 (SP) commits last */
    movw    r4, #0x6000
    movt    r4, #0x0002
    mov     r5, r8
    str     r2, [r1, #0]
21: ldr     r7, [r3, #0x400]; tst r7, #1; beq 21b
    movs    r7, #2; str r7, [r3, #0x504]
22: ldr     r7, [r3, #0x400]; tst r7, #1; beq 22b
    str     r4, [r3, #0x508]
23: ldr     r7, [r3, #0x400]; tst r7, #1; beq 23b
    movs    r7, #1; str r7, [r3, #0x504]
24: ldr     r7, [r3, #0x400]; tst r7, #1; beq 24b
    movw    r12, #4096
25:
    subs    r12, r12, #4
    ldr     r7, [r5, r12]
    str     r7, [r4, r12]
26: ldr     r7, [r3, #0x400]; tst r7, #1; beq 26b
    cmp     r12, #0
    bne     25b
    movs    r7, #0; str r7, [r3, #0x504]
30:
    dsb
    movw    r1, #0xED0C
    movt    r1, #0xE000             /* SCB->AIRCR */
    movw    r2, #0x0004
    movt    r2, #0x05FA             /* VECTKEY | SYSRESETREQ */
    str     r2, [r1, #0]
    dsb
31: b       31b
    .size _sram_nvmc_apply_app, . - _sram_nvmc_apply_app
