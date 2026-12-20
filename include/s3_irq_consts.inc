/* ============================================================================
 * ESP32-S3 (Xtensa LX7) CPU Interrupt Assignments (shared by startup.S & wdt_clk.S)
 *
 * Verified against Espressif esp32s3/include/xtensa/config/core-isa.h:
 *   XCHAL_INTLEVEL1_MASK            = 0x000637FF (bits 0..10, 12, 13, 17, 18)
 *   XCHAL_INTTYPE_MASK_EXTERN_LEVEL = 0x8FBE333F
 *   IRQ 6  = Level 1, TIMER0 (internal CCOMPARE0)
 *   IRQ 9  = Level 1, EXTERN_LEVEL (free external level-triggered IRQ)
 *   IRQ 12 = Level 1, EXTERN_LEVEL (BT_BB source 5)
 *   IRQ 13 = Level 1, EXTERN_LEVEL (RWBLE source 8)
 *   IRQ 14 = Level 7, NMI (NEVER route level-1 peripherals to IRQ 14!)
 * ============================================================================ */

.equ S3_TIMER0_CPU_IRQ,         6
.equ S3_WAKE_CPU_IRQ,           9
.equ S3_BLE_BTBB_CPU_IRQ,       12
.equ S3_BLE_RWBLE_CPU_IRQ,      13
.equ S3_WAKE_INTENABLE_MASK,    ((1 << S3_TIMER0_CPU_IRQ) | (1 << S3_WAKE_CPU_IRQ))
