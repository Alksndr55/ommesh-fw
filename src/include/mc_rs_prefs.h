#ifndef MC_RS_PREFS_H
#define MC_RS_PREFS_H

#include "mc_core.h"

/* r291 always emits both spellings. Do not reinterpret existing FW records. */
static inline bool mc_rs_pref_has(const u8 *record, u32 len, const char *key, u32 klen) {
    for (u32 i = 0u; i + klen <= len; ++i) {
        if ((i == 0u || record[i - 1u] == '\n' || record[i - 1u] == '\r') &&
            memcmp(record + i, key, klen) == 0) return true;
    }
    return false;
}

static inline bool mc_rs_prefs_record(const u8 *record, u32 len) {
    return mc_rs_pref_has(record, len, "f_txdelay=", 10u) &&
           mc_rs_pref_has(record, len, "d_txdelay=", 10u);
}

/* Decode the RS representation of backslashes. Never insert a line separator
 * into fields currently persisted by FW as single-line strings. */
static inline void mc_rs_copy_wifi(u8 *out, u32 cap, const u8 *src, bool rs) {
    u32 count = 0u;
    while (*src && count < cap) {
        u8 c = *src++;
        if (rs && c == '\\' && *src == '\\') ++src;
        out[count++] = c;
    }
    out[count] = 0u;
}

static inline u32 mc_rs_adc_divider(u32 board, u32 saved_x1000, bool rs, bool companion) {
    if (!rs || saved_x1000 == 0u || saved_x1000 > 10000u) return saved_x1000;
    u32 converted = saved_x1000;
    if (board == BOARD_HELTEC_V4 || board == BOARD_HELTEC_V3) {
        converted = mc_udiv32(saved_x1000 * 490u + 271u, 542u);
    } else if (board == BOARD_T096 || board == BOARD_T114 ||
               board == BOARD_MESHPOCKET || board == BOARD_PROMICRO) {
        converted = mc_udiv32(saved_x1000 * 4096u + 1800u, 3600u);
    } else if (board == BOARD_TECHO && !companion) {
        /* The T-Echo SAADC full scale is 3.0 V, not 3.6 V. */
        converted = mc_udiv32(saved_x1000 * 4096u + 1500u, 3000u);
    } else if (board == BOARD_T3S3 || board == BOARD_XIAO_C6 || board == BOARD_TECHO) {
        /* The RS profile does not apply custom ADC on these roles. */
        return 0u;
    }
    return converted <= 10000u ? converted : 0u;
}
static inline u32 mc_rs_s3_bond_len(u32 len) {
    return len >= 50u && len <= 200u && mc_umod32(len, 50u) == 0u ? len : 0u;
}
#endif
