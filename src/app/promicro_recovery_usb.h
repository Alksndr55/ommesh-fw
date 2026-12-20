/* Minimal USB recovery step shared with the ARM test fixture. The caller
 * supplies the stock USB poll (which also services explicit 1200-baud UF2
 * touch) and an optional wipe callback invoked ONLY on an exact "reset"
 * line so dirty/re-purposed flash never becomes an unrecoverable brick. */
typedef struct {
    u8 buf[8];
    u8 len;
    u8 overflow;
} PromicroRecoveryUsb;

static inline i32 promicro_recovery_usb_poll_ex(PromicroRecoveryUsb *st,
                                                void (*poll_usb)(void),
                                                i32 (*read_byte)(void),
                                                void (*write_bytes)(const u8 *, u32),
                                                void (*on_reset)(void)) {
    static const u8 status[] =
        "Pro Micro identity unresolved. Radio/BLE off. Type 'reset' to wipe & start fresh, or 1200-baud touch for UF2.\r\n";
    static const u8 wiping[] = "Wiping Pro Micro storage and rebooting...\r\n";
    poll_usb();
    i32 ch = read_byte();
    if (ch < 0) return ch;
    if (ch == '\n' || ch == '\r') {
        u32 do_reset = (st && !st->overflow && st->len == 5u &&
                        st->buf[0] == 'r' && st->buf[1] == 'e' &&
                        st->buf[2] == 's' && st->buf[3] == 'e' &&
                        st->buf[4] == 't') ? 1u : 0u;
        if (st) {
            st->len = 0u;
            st->overflow = 0u;
        }
        if (do_reset && on_reset) {
            write_bytes(wiping, sizeof(wiping) - 1u);
            on_reset();
            return ch;
        }
        write_bytes(status, sizeof(status) - 1u);
    } else if (st) {
        if (ch == '\b' || ch == 0x7F) {
            if (st->len > 0u) st->len--;
        } else if (st->len < sizeof(st->buf)) {
            st->buf[st->len++] = (u8)ch;
        } else {
            st->overflow = 1u;
        }
    }
    return ch;
}

static inline i32 promicro_recovery_usb_poll(void (*poll_usb)(void),
                                             i32 (*read_byte)(void),
                                             void (*write_bytes)(const u8 *, u32)) {
    return promicro_recovery_usb_poll_ex(NULL, poll_usb, read_byte, write_bytes, NULL);
}
