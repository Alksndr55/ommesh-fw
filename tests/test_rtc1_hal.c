#include "test_harness.h"
#include "mc_board.h"

extern u32 hal_millis(void);
extern void RTC1_IRQHandler(void);
extern volatile u32 rtc1_test_regs[], rtc1_test_epoch;
const McBoardDesc g_board_desc = {0}; /* referenced by unused hal_clock_init */
#define COUNTER rtc1_test_regs[0x504u / 4u]
#define OVERFLOW rtc1_test_regs[0x104u / 4u]
#define WRAP_MS 16384000u

int test_main(void) {
    COUNTER = 0xffffffu;
    CHECK_EQ(hal_millis(), WRAP_MS - 1u, "tick before wrap");
    t_pass("tick before wrap");

    /* Peripheral has already wrapped, but RTC1 IRQ has not run yet. */
    COUNTER = 0;
    OVERFLOW = 1;
    CHECK_EQ(hal_millis(), WRAP_MS, "pending overflow");
    CHECK_EQ(OVERFLOW, 1, "read must not acknowledge IRQ");
    t_pass("pending overflow");

    COUNTER = 1024;
    RTC1_IRQHandler();
    CHECK_EQ(OVERFLOW, 0, "IRQ acknowledged");
    CHECK_EQ(hal_millis(), WRAP_MS + 1000u, "serviced overflow");
    RTC1_IRQHandler();
    CHECK_EQ(hal_millis(), WRAP_MS + 1000u, "no double count");
    t_pass("overflow handled once");

    /* Higher-priority reader preempts RTC1 while its epoch handoff is in flight. */
    rtc1_test_epoch = WRAP_MS | 1u;
    OVERFLOW = 1;
    CHECK_EQ(hal_millis(), 2u * WRAP_MS + 1000u, "handoff before clear");
    OVERFLOW = 0;
    CHECK_EQ(hal_millis(), 2u * WRAP_MS + 1000u, "handoff after clear");
    t_pass("IRQ handoff before and after event clear");

    /* After 262 overflows the regular 32-bit millisecond wrap is inside this period. */
    rtc1_test_epoch = 262u * WRAP_MS;
    COUNTER = 2415919u;
    u32 before = hal_millis();
    COUNTER++;
    CHECK_EQ(before, 0xffffffffu, "last millisecond");
    CHECK_EQ(hal_millis(), 0u, "first wrapped millisecond");
    CHECK_EQ(hal_millis() - before, 1u, "modular millisecond increment");
    t_pass("natural millisecond wrap");
    return 0;
}
