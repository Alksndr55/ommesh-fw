/* Nominal formatter/retention checks only: no CPU exceptions or reset injection. */
#include "mc_fault_marker.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

extern volatile u32 g_fault_marker[4];
static char received[120];
static size_t used;
static bool listening;

void hal_serial_write(const u8 *buf, u32 len) {
    if (!listening) return;
    assert(len < sizeof(received));
    memcpy(received, buf, len);
    received[len] = '\0';
    used = len;
}

u32 hal_serial_try_write(const u8 *buf, u32 len) {
    hal_serial_write(buf, len);
    return 1u;
}

int main(void) {
#if defined(ARCH_ARM)
    const char *want = "[BOOT] last fault pc=12345678 lr=abcdef01 exc_return=00000004\r\n";
#elif defined(ARCH_RV32)
    const char *want = "[BOOT] last fault mepc=12345678 mcause=abcdef01 mtval=00000004\r\n";
#else
    const char *want = "[BOOT] last fault epc1=12345678 exccause=abcdef01 excvaddr=00000004\r\n";
#endif
#define COMMAND(s) mc_fault_marker_local_command((const u8 *)(s), sizeof(s) - 1)
    g_fault_marker[0] = 0;
    listening = true;
    mc_fault_marker_report();
    assert(used == 0);
    /* A synthetic, structurally valid saved record; the real handlers are not called. */
    g_fault_marker[1] = 0x12345678; g_fault_marker[2] = 0xabcdef01; g_fault_marker[3] = 4;
    g_fault_marker[0] = 0x46554c54;
    listening = false;
    mc_fault_marker_report();
    assert(used == 0);
    listening = true;
    assert(!COMMAND("$GPGGA,"));
    assert(COMMAND("$OMMESH,FAULT"));
    assert(used == strlen(want) && !strcmp(received, want));
    used = 0;
    mc_fault_marker_report();
    assert(used == strlen(want) && !strcmp(received, want));
    assert(COMMAND("$OMMESH,CLEARFAULT"));
    assert(COMMAND("$OMMESH,FAULT") && !strcmp(received, "[BOOT] no retained fault\r\n"));
    puts("PASS nominal report / local read / explicit clear");
}
