/* ============================================================================
 * Interactive Pure-ASM Repeater Firmware Emulator (ARM, RV32, Xtensa)
 *
 * Links the ACTUAL pure-assembly crypto/, core/, proto/, ota/, ble/, and
 * hal/i2c_sensors.S modules and drives:
 *   - Newline-delimited Repeater CLI (`ver`, `mcrs`, `get/set`, `clock`,
 *     `powersaving`, `sensor scan`, `sensors`, `advert`, ...)
 *   - Binary `<` framing (`CMD_DEVICE_QUERY`, `CMD_MCRS`, `REQ_TYPE_OTA_*`)
 *   - Real LoRa flood/direct forwarding + remote admin (`mc_repeater_rx_admin_pkt`)
 * ============================================================================ */
#include "emu_hal.h"

/* Assembly Repeater & Sensor prototypes */
extern u32  mc_repeater_cli(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *pkt, void *reply_pkt, void *out_ack_pkt);
extern void mc_timesync_rx_packet(void *node, const void *pkt);
extern u32  mc_region_filter_check(const void *rtbl, const void *pkt);
extern void hal_sensors_init(void *node);
extern void mc_ble_init(void *host, const u8 *pub32, u32 passkey);

static ALIGN4 u8 g_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_reply_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_ack_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_rtbl[1024];
static ALIGN4 u8 g_ota_sess[4096];
static ALIGN4 u8 g_ble_host[1024];

/* Multiplexed serial parser: binary '<' frame OR text CLI line */
static u8  g_frm_in[300];
static u8  g_frm_out[300];
static u32 g_frm_state = 0;
static u32 g_frm_need  = 0;
static u32 g_frm_pos   = 0;

static u8  g_cli_line[160];
static u32 g_cli_len   = 0;
static u8  g_cli_out[300];

static const u8 DEFAULT_SEED[32] = {
    0x71,0x72,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x7B,0x7C,0x7D,0x7E,0x7F,0x80,
    0x81,0x82,0x83,0x84,0x85,0x86,0x87,0x88,0x89,0x8A,0x8B,0x8C,0x8D,0x8E,0x8F,0x90
};

static void rptr_tx_packet(const u8 *pkt) {
    u8 raw[260];
    i32 n = mc_packet_encode(pkt, raw);
    if (n > 0) {
        emu_send_radio_tx(g_node, raw, (u32)n);
    }
}

static void rptr_flush_advert(void) {
    u16 fl = rd_le16(g_node + NODE_OFF_FLAGS);
    if (fl & NODE_FLAG_ADVERT) {
        fl &= (u16)~NODE_FLAG_ADVERT;
        wr_le16(g_node + NODE_OFF_FLAGS, fl);
        if (mc_advert_build_packet(g_node, g_pkt)) {
            u8 h8[8];
            mc_packet_hash(g_pkt, h8);
            mc_seen_check_add(g_node + NODE_OFF_SEEN, h8);
            rptr_tx_packet(g_pkt);
        }
    }
}

static void rptr_send_bin(const u8 *payload, u32 plen) {
    if (plen == 0 || plen > 290u) return;
    g_frm_out[0] = COMP_FRAME_OUT;
    g_frm_out[1] = (u8)(plen & 0xFFu);
    g_frm_out[2] = (u8)((plen >> 8) & 0xFFu);
    if (payload != g_frm_out + 3) {
        memcpy(g_frm_out + 3, payload, plen);
    }
    emu_send_serial(g_frm_out, plen + 3u);
}

static void rptr_dispatch_frame(void) {
    u32 plen = g_frm_need;
    u8  cmd  = g_frm_in[3];

    if (cmd >= REQ_TYPE_OTA_BEGIN && cmd <= REQ_TYPE_OTA_MANIFEST) {
        g_frm_out[3] = cmd;
        u32 n = mc_ota_handle_req(g_ota_sess, cmd, g_frm_in + 4, plen - 1u, g_frm_out + 4, 255u);
        if (n > 0) rptr_send_bin(g_frm_out + 3, n + 1u);
        return;
    }

    if (cmd == CMD_DEVICE_QUERY) {
        /* Mirror app_repeater.S: 82B RESP_CODE_DEVICE_INFO; pull version string
         * dynamically from mc_repeater_cli("ver") so it stays synced with pure-ASM! */
        u8 *p = g_frm_out + 3;
        memset(p, 0, 82u);
        p[0] = RESP_CODE_DEVICE_INFO;
        p[1] = 14u; /* firmware_ver_code */
        p[2] = 8u;  /* max_contacts / 2 */
        memcpy(p + 20, "ommesh-fw Repeater", 18u);

        u8 ver_tmp[64];
        u32 vn = mc_repeater_cli(g_node, (const u8 *)"ver", 3u, ver_tmp, sizeof(ver_tmp) - 1u);
        if (vn > 0) {
            /* Strip optional leading "> " if present */
            u32 off = 0;
            if (vn >= 2u && ver_tmp[0] == '>' && ver_tmp[1] == ' ') off = 2u;
            u32 clen = vn - off;
            if (clen > 19u) clen = 19u;
            memcpy(p + 60, ver_tmp + off, clen);
        }
        p[80] = (u8)(rd_le16(g_node + NODE_OFF_FLAGS) & 1u);
        p[81] = (u8)((rd_le16(g_node + NODE_OFF_FLAGS) >> NODE_FLAG_HASH_MODE_SHIFT) & 3u);
        rptr_send_bin(p, 82u);
        return;
    }

    if (cmd == MCEP_OPCODE) {
        u32 n = mc_mcep_handle_cmd(g_node, g_frm_in + 3, plen, g_frm_out + 3, 256u);
        if (n > 0) rptr_send_bin(g_frm_out + 3, n);
        return;
    }
}

static void rptr_exec_cli(void) {
    if (g_cli_len == 0) return;
    u32 len = g_cli_len;
    g_cli_len = 0;
    g_cli_line[len] = 0;

    u32 n = mc_repeater_cli(g_node, g_cli_line, len, g_cli_out, sizeof(g_cli_out) - 4u);
    if (n > 0) {
        g_cli_out[n++] = '\r';
        g_cli_out[n++] = '\n';
        emu_send_serial(g_cli_out, n);
    }
    rptr_flush_advert();
}

static void rptr_feed_serial(const u8 *data, u32 len) {
    for (u32 i = 0; i < len; i++) {
        u8 b = data[i];
        if (g_frm_state != 0) {
            if (g_frm_state == 1) {
                g_frm_in[1] = b;
                g_frm_need = b;
                g_frm_state = 2;
            } else if (g_frm_state == 2) {
                g_frm_in[2] = b;
                g_frm_need |= ((u32)b << 8);
                if (g_frm_need == 0 || g_frm_need > COMP_MAX_FRAME_SIZE) {
                    g_frm_state = 0;
                } else {
                    g_frm_pos = 3;
                    g_frm_state = 3;
                }
            } else {
                g_frm_in[g_frm_pos++] = b;
                if (g_frm_pos >= g_frm_need + 3u) {
                    g_frm_state = 0;
                    rptr_dispatch_frame();
                }
            }
            continue;
        }

        if (g_cli_len == 0 && b == COMP_FRAME_IN) {
            g_frm_in[0] = b;
            g_frm_state = 1;
            continue;
        }

        if (b == '\r' || b == '\n') {
            rptr_exec_cli();
        } else if (g_cli_len + 1u < sizeof(g_cli_line)) {
            g_cli_line[g_cli_len++] = b;
        }
    }
}

static void rptr_handle_radio_rx(const u8 *buf, u32 len) {
    /* [rssi_i8][snr_x4_i8][pkt_len][raw_pkt...] */
    if (len < 3u) return;
    i8 rssi_dbm = (i8)buf[0];
    i8 snr_x4   = (i8)buf[1];
    u32 pkt_len = buf[2];
    if (pkt_len == 0 || 3u + pkt_len > len) return;
    const u8 *raw = buf + 3u;

    if (!mc_packet_parse(raw, pkt_len, g_pkt)) return;
    g_pkt[PKT_OFF_SNR]  = (u8)snr_x4;
    g_pkt[PKT_OFF_RSSI] = (u8)(-(int)rssi_dbm);

    if (!mc_region_filter_check(g_rtbl, g_pkt)) return;

    u8 orig_plen = g_pkt[PKT_OFF_PATH_LEN];
    u32 route = mc_mesh_route_rx(g_node, g_pkt);
    if (route == ROUTE_DROP) return;
    u8 post_plen = g_pkt[PKT_OFF_PATH_LEN];
    g_pkt[PKT_OFF_PATH_LEN] = orig_plen;

    /* 1. TimeSync */
    mc_timesync_rx_packet(g_node, g_pkt);

    /* 2. Remote Admin (Login, CLI, Status, Telemetry, REQ_TYPE_MCRS) */
    memset(g_reply_pkt, 0, PKT_STRUCT_SIZE);
    memset(g_ack_pkt, 0, PKT_STRUCT_SIZE);
    if (mc_repeater_rx_admin_pkt(g_node, g_pkt, g_reply_pkt, g_ack_pkt)) {
        if (rd_le16(g_ack_pkt + PKT_OFF_PAYLOAD_LEN) > 0) {
            rptr_tx_packet(g_ack_pkt);
        }
        if (rd_le16(g_reply_pkt + PKT_OFF_PAYLOAD_LEN) > 0) {
            rptr_tx_packet(g_reply_pkt);
        }
    }

    /* 3. Flood / Direct Relay Forwarding */
    g_pkt[PKT_OFF_PATH_LEN] = post_plen;
    if (route >= ROUTE_FORWARD_FLOOD) {
        rptr_tx_packet(g_pkt);
        wr_le32(g_node + NODE_OFF_FWD_COUNT, rd_le32(g_node + NODE_OFF_FWD_COUNT) + 1u);
    }
}

int emu_main(void) {
    memset(g_rtbl, 0, sizeof(g_rtbl));
    emu_node_init_defaults(g_node, DEFAULT_SEED, "EmuRepeater", MC_ADV_TYPE_REPEATER);
    hal_sensors_init(g_node);
    emu_ota_init(g_ota_sess);
    mc_ble_init(g_ble_host, g_node + NODE_OFF_PUB_KEY, 123456u);

    emu_send_ready(g_node, MC_ADV_TYPE_REPEATER, emu_board_id);

    static u8 msg_buf[EMU_MAX_PAYLOAD];
    u8 mtype = 0;
    u32 mlen = 0;
    while (emu_bus_recv(&mtype, msg_buf, sizeof(msg_buf), &mlen) == 0) {
        switch (mtype) {
        case EMU_MSG_SER_IN:
            rptr_feed_serial(msg_buf, mlen);
            break;
        case EMU_MSG_RADIO_RX:
            rptr_handle_radio_rx(msg_buf, mlen);
            break;
        case EMU_MSG_TICK:
            if (mlen >= 8u) {
                emu_now_ms = rd_le32(msg_buf + 0);
                wr_le32(g_node + NODE_OFF_UPTIME_MS, emu_now_ms);
                wr_le32(g_node + NODE_OFF_RTC_SEC, rd_le32(msg_buf + 4));
            }
            emu_send_pong(emu_now_ms, rd_le32(g_node + NODE_OFF_RTC_SEC));
            break;
        case EMU_MSG_CONFIG:
            emu_apply_config(g_node, MC_ADV_TYPE_REPEATER, msg_buf, mlen);
            hal_sensors_init(g_node);
            mc_ble_init(g_ble_host, g_node + NODE_OFF_PUB_KEY, 123456u);
            g_frm_state = 0;
            g_cli_len = 0;
            emu_send_ready(g_node, MC_ADV_TYPE_REPEATER, emu_board_id);
            break;
        case EMU_MSG_QUIT:
            return 0;
        default:
            break;
        }
    }
    return 0;
}
