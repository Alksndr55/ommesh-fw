/* ============================================================================
 * Interactive Pure-ASM Firmware Emulator — Shared Host-Bus & Virtual HAL
 * Runs identically across ARM (qemu-arm-static), RV32 (qemu-riscv32-static),
 * and Xtensa (qemu-xtensa-static -cpu dc232b). Zero libc/libgcc dependencies.
 * ============================================================================ */
#include "emu_hal.h"

u32 emu_now_ms  = 1000u;
u32 emu_batt_mv = 3920u;
i32 emu_temp_dc = 245; /* 24.5 C */
u8  emu_board_id = EMU_DEFAULT_BOARD;

/* Shared UI/GPS/Board globals referenced by pure-ASM core/proto/hal modules */
u8 g_ui_gps_valid = 0;

#if defined(ARCH_ARM)
ALIGN4 u8 g_board_desc[BDESC_SIZE] = {
    [BDESC_BOARD_ID]      = BOARD_PROMICRO,
    [BDESC_MCEP_BOARD_ID] = MCEP_BOARD_PROMICRO,
    [BDESC_DISP_TYPE]     = DISP_TYPE_SSD1306,
    [BDESC_HW_CAPS + 0]   = (u8)((HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_ADC_MULT) & 0xFFu),
    [BDESC_HW_CAPS + 1]   = (u8)((HW_CAP_DEFAULT_PIN_123456) >> 8),
    [BDESC_I2C_SDA]       = 14u,
    [BDESC_I2C_SCL]       = 15u,
};
#elif defined(ARCH_XTENSA)
ALIGN4 u8 g_board_desc[BDESC_SIZE] = {
    [BDESC_BOARD_ID]      = BOARD_HELTEC_V4,
    [BDESC_MCEP_BOARD_ID] = MCEP_BOARD_HELTEC_V4,
    [BDESC_DISP_TYPE]     = DISP_TYPE_SSD1306,
    [BDESC_HW_CAPS + 0]   = (u8)((HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT) & 0xFFu),
    [BDESC_HW_CAPS + 1]   = (u8)((HW_CAP_OTA_ROLLBACK | HW_CAP_DEFAULT_PIN_123456) >> 8),
    [BDESC_I2C_SDA]       = 17u,
    [BDESC_I2C_SCL]       = 18u,
};
u32 g_esp_sim_flash_ptr = 0;
#elif defined(ARCH_RV32)
ALIGN4 u8 g_board_desc[BDESC_SIZE] = {
    [BDESC_BOARD_ID]      = BOARD_XIAO_C6,
    [BDESC_MCEP_BOARD_ID] = MCEP_BOARD_XIAO_C6,
    [BDESC_DISP_TYPE]     = DISP_TYPE_NONE,
    [BDESC_HW_CAPS + 0]   = (u8)((HW_CAP_LED | HW_CAP_WIFI) & 0xFFu),
    [BDESC_HW_CAPS + 1]   = (u8)((HW_CAP_OTA_ROLLBACK | HW_CAP_DEFAULT_PIN_123456) >> 8),
    [BDESC_I2C_SDA]       = 22u,
    [BDESC_I2C_SCL]       = 23u,
};
u32 g_esp_sim_flash_ptr = 0;
#endif

/* ---------- Deterministic PRNG ---------- */
static u32 g_prng_state = 0x13579BDFu;

void emu_prng_seed(const u8 *seed32) {
    u32 s = 0x2468ACE1u;
    if (seed32) {
        for (u32 i = 0; i < 32; i++) {
            s = (s * 16777619u) ^ seed32[i];
        }
    }
    if (s == 0) s = 0x13579BDFu;
    g_prng_state = s;
}

void hal_rng_fill(u8 *dst, u32 len) {
    for (u32 i = 0; i < len; i++) {
        u32 x = g_prng_state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        g_prng_state = x ? x : 1u;
        dst[i] = (u8)(x & 0xFFu);
    }
}

/* ---------- Virtual Timing & ADC HAL ---------- */
u32 hal_millis(void) { return emu_now_ms; }
void hal_delay_ms(u32 ms) { emu_now_ms += ms; }
u32 hal_is_sim(void) { return 0u; }
u32 hal_read_batt_mv(void) { return emu_batt_mv; }
i32 hal_read_temp_dC(void) { return emu_temp_dc; }
void hal_wdt_feed(void) {}

/* ---------- Virtual I2C Bus (BME280 @ 0x76 + INA219 @ 0x40) ---------- */
static const u8 k_bme_cal_88[26] = {
    0x70, 0x6B, 0x43, 0x67, 0x18, 0xFC,
    0x7D, 0x8E, 0x43, 0xD6, 0xD0, 0x0B,
    0x27, 0x0B, 0x8C, 0x00, 0xF9, 0xFF,
    0x8C, 0x3C, 0xF8, 0xC6, 0x70, 0x17,
    0x00, 0x4B
};
static const u8 k_bme_cal_e1[7] = { 0x6A, 0x01, 0x00, 0x14, 0x25, 0x03, 0x1E };
static const u8 k_bme_raw8[8]   = { 0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x80, 0x00 };
static u16 g_ina219_cfg = 0x399Fu;

static u32 emu_i2c_present(u32 addr) {
    return (addr == 0x76u || addr == 0x40u) ? 1u : 0u;
}

static u32 emu_i2c_write(u32 addr, const u8 *tx, u32 len) {
    if (!emu_i2c_present(addr) || len == 0) return 1u;
    if (addr == 0x40u && len >= 3 && tx[0] == 0x00u) {
        g_ina219_cfg = (u16)(((u16)tx[1] << 8) | tx[2]);
        return 0u;
    }
    return 0u;
}

static u32 emu_i2c_read(u32 addr, u8 *rx, u32 len) {
    (void)addr; (void)rx; (void)len;
    return 1u;
}

static u32 emu_i2c_wr_rd(u32 addr, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len) {
    if (!emu_i2c_present(addr) || tx_len == 0 || rx_len == 0) return 1u;
    memset(rx, 0, rx_len);
    u8 reg = tx[0];
    if (addr == 0x76u) {
        if (reg == 0xD0u) { rx[0] = 0x60u; return 0u; } /* BME280 chip_id */
        if (reg == 0x88u) { memcpy(rx, k_bme_cal_88, rx_len < 26u ? rx_len : 26u); return 0u; }
        if (reg == 0xE1u) { memcpy(rx, k_bme_cal_e1, rx_len < 7u ? rx_len : 7u); return 0u; }
        if (reg == 0xF3u) { rx[0] = 0x00u; return 0u; } /* measurement ready */
        if (reg == 0xF7u) { memcpy(rx, k_bme_raw8, rx_len < 8u ? rx_len : 8u); return 0u; }
        return 1u;
    }
    if (addr == 0x40u) {
        if (rx_len < 2u) return 1u;
        if (reg == 0xFFu) { rx[0] = 0x00u; rx[1] = 0x00u; return 0u; } /* not INA226 */
        if (reg == 0x00u) { rx[0] = (u8)(g_ina219_cfg >> 8); rx[1] = (u8)g_ina219_cfg; return 0u; }
        if (reg == 0x02u) {
            /* Encode emu_batt_mv as INA219 bus voltage (4mV LSB shifted left 3) + CNVR */
            u32 steps = t_udivmod(emu_batt_mv, 4u, 0);
            u16 bv = (u16)(((steps & 0x1FFFu) << 3) | 0x0002u);
            rx[0] = (u8)(bv >> 8); rx[1] = (u8)bv;
            return 0u;
        }
        if (reg == 0x04u) { rx[0] = 0x00u; rx[1] = 0xFAu; return 0u; } /* 25.0 mA */
        if (reg == 0x03u) { rx[0] = 0x00u; rx[1] = 0x32u; return 0u; } /* 100 mW */
        return 1u;
    }
    return 1u;
}

/* ---------- Unified I2C HAL Mock (all 3 ISAs) ---------- */
void hal_i2c_init(void) {}
u32  hal_i2c_probe(u32 addr) { return emu_i2c_present(addr) ? 0u : 1u; }
u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len) { return emu_i2c_write(addr, tx, len); }
u32  hal_i2c_read(u32 addr, u8 *rx, u32 len) { return emu_i2c_read(addr, rx, len); }
u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl) { return emu_i2c_wr_rd(addr, tx, tl, rx, rl); }

/* ---------- Reliable Pipe I/O & Host-Bus Framing ---------- */
static int read_exact(int fd, u8 *buf, u32 len) {
    u32 got = 0;
    while (got < len) {
        int n = sys_read(fd, buf + got, len - got);
        if (n <= 0) return -1;
        got += (u32)n;
    }
    return 0;
}

static void write_exact(int fd, const u8 *buf, u32 len) {
    u32 sent = 0;
    while (sent < len) {
        int n = sys_write_fd(fd, buf + sent, len - sent);
        if (n <= 0) return;
        sent += (u32)n;
    }
}

int emu_bus_recv(u8 *out_type, u8 *out_buf, u32 max_len, u32 *out_len) {
    u8 hdr[4];
    for (;;) {
        if (read_exact(0, &hdr[0], 1) < 0) return -1;
        if (hdr[0] != EMU_MAGIC) continue;
        if (read_exact(0, &hdr[1], 3) < 0) return -1;
        u8 mtype = hdr[1];
        u32 plen = (u32)hdr[2] | ((u32)hdr[3] << 8);
        if (plen > max_len) {
            /* Drain oversized frame safely */
            u8 sink[64];
            u32 rem = plen;
            while (rem > 0) {
                u32 chunk = rem > sizeof(sink) ? sizeof(sink) : rem;
                if (read_exact(0, sink, chunk) < 0) return -1;
                rem -= chunk;
            }
            continue;
        }
        if (plen > 0 && read_exact(0, out_buf, plen) < 0) return -1;
        *out_type = mtype;
        *out_len = plen;
        return 0;
    }
}

void emu_bus_send(u8 msg_type, const u8 *payload, u32 len) {
    u8 hdr[4];
    hdr[0] = EMU_MAGIC;
    hdr[1] = msg_type;
    hdr[2] = (u8)(len & 0xFFu);
    hdr[3] = (u8)((len >> 8) & 0xFFu);
    write_exact(1, hdr, 4u);
    if (len > 0 && payload) {
        write_exact(1, payload, len);
    }
}

void emu_send_serial(const u8 *data, u32 len) {
    if (len == 0) return;
    emu_bus_send(EMU_MSG_SER_OUT, data, len);
}

void emu_send_log(const char *msg) {
    emu_bus_send(EMU_MSG_LOG, (const u8 *)msg, (u32)strlen(msg));
}

void emu_send_ready(const u8 *node, u8 role, u8 board_id) {
    u8 buf[96];
    memcpy(buf, node + NODE_OFF_PUB_KEY, 32u);
    buf[32] = role;
    buf[33] = board_id;
    buf[34] = EMU_ARCH_ID;
    const char *name = (const char *)(node + NODE_OFF_NAME);
    u32 nlen = (u32)strlen(name);
    if (nlen > 31u) nlen = 31u;
    buf[35] = (u8)nlen;
    memcpy(buf + 36, name, nlen);
    emu_bus_send(EMU_MSG_READY, buf, 36u + nlen);
}

void emu_send_radio_tx(const u8 *node, const u8 *raw_pkt, u32 pkt_len) {
    u8 buf[280];
    if (pkt_len > 255u) pkt_len = 255u;
    const u8 *rc = node + NODE_OFF_RADIO;
    wr_le32(buf + 0, rd_le32(rc + RCFG_OFF_FREQ_HZ));
    wr_le32(buf + 4, rd_le32(rc + RCFG_OFF_BW_HZ));
    buf[8]  = rc[RCFG_OFF_SF];
    buf[9]  = rc[RCFG_OFF_CR];
    buf[10] = rc[RCFG_OFF_TX_POWER];
    buf[11] = (u8)pkt_len;
    memcpy(buf + 12, raw_pkt, pkt_len);
    emu_bus_send(EMU_MSG_RADIO_TX, buf, 12u + pkt_len);
}

void emu_send_pong(u32 now_ms, u32 rtc_sec) {
    u8 buf[8];
    wr_le32(buf + 0, now_ms);
    wr_le32(buf + 4, rtc_sec);
    emu_bus_send(EMU_MSG_PONG, buf, 8u);
}

/* ---------- Node Initialization & Dynamic Reconfig ---------- */
void emu_node_init_defaults(u8 *node, const u8 *seed32, const char *name, u8 role) {
    memset(node, 0, NODE_STRUCT_SIZE);
    emu_prng_seed(seed32);
    mc_ed25519_from_seed(seed32, node + NODE_OFF_PRV_KEY, node + NODE_OFF_PUB_KEY);
    u32 nlen = (u32)strlen(name);
    if (nlen > 31u) nlen = 31u;
    memcpy(node + NODE_OFF_NAME, name, nlen);
    node[NODE_OFF_NAME + nlen] = 0;

    node[NODE_OFF_ROLE] = role;
    wr_le16(node + NODE_OFF_FLAGS,
            (u16)(((role == MC_ADV_TYPE_REPEATER) ? 1u : 0u) |
                  ((u16)MC_DEFAULT_PATH_HASH_MODE << NODE_FLAG_HASH_MODE_SHIFT)));
    node[NODE_OFF_MAX_HOPS] = 16u;
    wr_le16(node + NODE_OFF_BATT_MV, (u16)emu_batt_mv);
    wr_le16(node + NODE_OFF_TEMP_DC, (u16)(i16)emu_temp_dc);
    node[NODE_OFF_TEMP_VALID] = 1u;
    wr_le32(node + NODE_OFF_RTC_SEC, 1740000000u);
    wr_le32(node + NODE_OFF_UPTIME_MS, emu_now_ms);
    strcpy((char *)(node + NODE_OFF_ADMIN_PASS), "meshcore");

    /* Default EU/RU MeshCore radio params: 869.618 MHz, BW 62.5 kHz, SF8, CR5, 22 dBm */
    u8 *rc = node + NODE_OFF_RADIO;
    wr_le32(rc + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(rc + RCFG_OFF_BW_HZ, 62500u);
    rc[RCFG_OFF_SF] = 8u;
    rc[RCFG_OFF_CR] = 5u;
    rc[RCFG_OFF_TX_POWER] = 22u;
    rc[RCFG_OFF_FLAGS] = 0x0Bu;
    wr_le16(rc + RCFG_OFF_PREAMBLE, 16u);
    rc[RCFG_OFF_SW_HI] = 0x14u;
    rc[RCFG_OFF_SW_LO] = 0x24u;
}

void emu_apply_config(u8 *node, u8 role, const u8 *cfg, u32 cfg_len) {
    /* [board_id:1][batt_mv:2][seed_len:1][seed:seed_len][name_len:1][name:name_len] */
    if (cfg_len < 5u) return;
    u8 bid = cfg[0];
    if (bid != 0) {
        emu_board_id = bid;
        g_board_desc[BDESC_BOARD_ID] = bid;
    }
    u16 bmv = rd_le16(cfg + 1);
    if (bmv != 0) emu_batt_mv = bmv;

    u32 pos = 3u;
    u8 seed_len = cfg[pos++];
    u8 seed32[32];
    memset(seed32, 0x42, 32u);
    if (seed_len > 0 && pos + seed_len <= cfg_len) {
        u32 n = seed_len < 32u ? seed_len : 32u;
        memcpy(seed32, cfg + pos, n);
        pos += seed_len;
    }
    char name[32];
    strcpy(name, (role == MC_ADV_TYPE_REPEATER) ? "EmuRepeater" : "EmuCompanion");
    if (pos < cfg_len) {
        u8 nlen = cfg[pos++];
        if (nlen > 0 && pos + nlen <= cfg_len) {
            if (nlen > 31u) nlen = 31u;
            memcpy(name, cfg + pos, nlen);
            name[nlen] = 0;
        }
    }
    emu_node_init_defaults(node, seed32, name, role);
}

/* ---------- Shared Virtual OTA Flash Vtable (matches mc_ota_init ABI) ---------- */
static ALIGN4 u8 g_emu_ota_slot[16384];
static u32 emu_ota_cap(void *c) { (void)c; return sizeof(g_emu_ota_slot); }
static u32 emu_ota_erase(void *c, u32 off, u32 len) {
    if (off + len > sizeof(g_emu_ota_slot)) return 0u;
    memset((u8 *)c + off, 0xFF, len);
    return 1u;
}
static u32 emu_ota_write(void *c, u32 off, const u8 *src, u32 len) {
    if (off + len > sizeof(g_emu_ota_slot)) return 0u;
    memcpy((u8 *)c + off, src, len);
    return 1u;
}
static u32 emu_ota_read(void *c, u32 off, u8 *dst, u32 len) {
    if (off + len > sizeof(g_emu_ota_slot)) return 0u;
    memcpy(dst, (u8 *)c + off, len);
    return 1u;
}
static u32 emu_ota_act(void *c, u32 sz, u32 allow_no_rb) {
    (void)c; (void)sz; (void)allow_no_rb;
    return OTA_ERR_OK;
}
typedef struct {
    u32 (*cap)(void *);
    u32 (*erase)(void *, u32, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*activate)(void *, u32, u32);
    u32 (*rcap)(void *);
    u32 (*rread)(void *, u32, u8 *, u32);
    u32 format_type;
    u32 chip_id;
    u32 load_addr;
    const char *fw_ver;
} EmuOtaVt;

static const EmuOtaVt g_emu_ota_vt = {
    emu_ota_cap, emu_ota_erase, emu_ota_write, emu_ota_read, emu_ota_act, 0, 0,
    0u, 0x0009u, 0u, 0
};

void emu_ota_init(void *ota_sess) {
    mc_ota_init(ota_sess, &g_emu_ota_vt, g_emu_ota_slot);
}
