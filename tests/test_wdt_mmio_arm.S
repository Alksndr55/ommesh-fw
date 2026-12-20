/* Run through tools/test_arm_wdt.sh. QEMU user-mode loads ordinary RAM at
 * the watchdog address. Checks the production assembly's register writes;
 * does not simulate countdown, CPU halt or hardware resets. */
.syntax unified
.thumb
.bss
.align 2
.global g_board_desc
g_board_desc: .space 80  /* unused, referenced by other routines in clock_rtc.S */
.section .wdt_mock,"aw",%nobits
.align 2
.global mock_wdt
mock_wdt: .space 0x1000
.text
.global test_main
.type test_main, %function
.thumb_func
test_main:
    push {r6, lr}
    ldr r6, =mock_wdt
    bl hal_wdt_arm_20s
    ldr r0, [r6, #0x504]      /* CRV */
    ldr r1, =655360
    cmp r0, r1
    bne .Lbad
    ldr r0, [r6, #0x508]      /* RREN */
    cmp r0, #1
    bne .Lbad
    ldr r0, [r6, #0x50c]      /* CONFIG: HALT[3] and SLEEP[0], no reserved bits */
    cmp r0, #9
    bne .Lbad
    ldr r0, [r6, #0]          /* TASKS_START */
    cmp r0, #1
    bne .Lbad
    ldr r0, [r6, #0x600]      /* RR[0] */
    ldr r1, =0x6e524635
    cmp r0, r1
    bne .Lbad
    movs r0, #0
    b .Lout
.Lbad:
    movs r0, #1
.Lout:
    pop {r6, pc}
