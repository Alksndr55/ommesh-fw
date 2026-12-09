/* ============================================================================
 * Unified Freestanding C Protocol + Radio Driver Test Suite (ARM/RV32/Xtensa)
 * Links real crypto + core/{packet,advert,radio_math,mesh,repeater,companion}
 * + proto/mcrs_ext + radio/{sx1262|lr2021} + tests/mock_hal.c
 * ============================================================================ */
#include "test_harness.h"

/* Core protocol & crypto prototypes */
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_packet_parse(const u8 *raw, u32 raw_len, void *pkt);
extern i32  mc_packet_encode(const void *pkt, u8 *raw255);
extern void mc_packet_hash(const void *pkt, u8 *hash8);
extern u32  mc_seen_check_add(void *tbl, const u8 *hash8);
extern u32  mc_advert_encode_data(u8 adv_type, i32 lat_udeg, i32 lon_udeg, u32 has_loc,
                                  const u8 *name, u32 name_len, u8 *out32);
extern u32  mc_advert_build_packet(const void *node, void *pkt);
extern u32  mc_advert_verify_packet(const void *pkt);
extern u32  mc_radio_airtime_ms(const void *cfg, u32 pkt_len);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_repeater_cli(void *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_companion_handle_frame(void *node, const u8 *in_frame, u32 in_len, u8 *out_frame, u32 out_cap);

/* Mock HAL + Radio driver prototypes */
extern void mock_hal_reset_state(void);
#if defined(ARCH_RV32)
extern void mock_hal_reset(void);
extern void mock_hal_inject_rx(const u8 *data, u32 len, i8 snr, u8 rssi, u32 irq);
extern void mock_hal_set_cad_irq(u32 irq_val);
extern u32  mock_cmd_count, mock_reset_count, mock_cal_seen, mock_tx_len, mock_last_sync, mock_rx_has_crc;
extern u8   mock_tx_fifo[260], mock_xosc_trim[4];
extern u32  lr2021_init(const void *cfg);
extern u32  lr2021_tx(const u8 *buf, u32 len);
extern i32  lr2021_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
extern u32  lr2021_cad(void);
#else
extern u32  mock_cmd_count, mock_reset_count, mock_last_fem, mock_next_irq;
extern u32  mock_rf_freq, mock_reg_rxgain, mock_reg_ocp, mock_tx_len, mock_rx_len;
extern u32  mock_pkt_rssi, mock_pkt_snr, mock_reg_rx_crc;
extern u8   mock_tx_buf[256], mock_rx_buf[256], mock_reg_sw[4];
extern u32  sx1262_init(const void *cfg);
extern u32  sx1262_set_rx(void);
extern u32  sx1262_tx(const u8 *buf, u32 len);
extern i32  sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
extern u32  sx1262_cad(void);
#endif

static ALIGN4 u8 g_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_pkt2[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_seen[SEEN_STRUCT_SIZE];

static const u8 V_TXT_HASH8[8]   = { 0x00,0xf0,0xb1,0x4a,0x29,0x47,0xcc,0x38 };
static const u8 V_TRACE_HASH8[8] = { 0x16,0xad,0xbe,0x49,0x5c,0x1c,0x46,0x7c };
static const u8 V_SEED_A[32] = {
    0x01,0x08,0x0f,0x16,0x1d,0x24,0x2b,0x32,0x39,0x40,0x47,0x4e,0x55,0x5c,0x63,0x6a,
    0x71,0x78,0x7f,0x86,0x8d,0x94,0x9b,0xa2,0xa9,0xb0,0xb7,0xbe,0xc5,0xcc,0xd3,0xda
};

static void init_test_node(u8 role) {
    memset(g_node, 0, sizeof(g_node));
    mc_ed25519_from_seed(V_SEED_A, g_node + NODE_OFF_PRV_KEY, g_node + NODE_OFF_PUB_KEY);
    g_node[NODE_OFF_ROLE] = role;
    wr_le16(g_node + NODE_OFF_FLAGS, (role == MC_ADV_TYPE_REPEATER) ? 1 : 0);
    g_node[NODE_OFF_MAX_HOPS] = 16;
    wr_le32(g_node + NODE_OFF_RTC_SEC, 1700000100u);
    strcpy((char *)(g_node + NODE_OFF_NAME), "AsmTestNode");
    /* RadioParams @ NODE_OFF_RADIO */
    u8 *rc = g_node + NODE_OFF_RADIO;
    wr_le32(rc + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(rc + RCFG_OFF_BW_HZ, 62500u);
    rc[RCFG_OFF_SF] = 8;
    rc[RCFG_OFF_CR] = 5;
    rc[RCFG_OFF_TX_POWER] = 22;
    rc[RCFG_OFF_FLAGS] = 0x0B; /* rx_boost | use_tcxo | has_fem */
    wr_le16(rc + RCFG_OFF_PREAMBLE, 32);
    rc[RCFG_OFF_SW_HI] = 0x14;
    rc[RCFG_OFF_SW_LO] = 0x24;
}

int test_main(void) {
    u8 raw[256], raw2[256], hash8[8], out[256];

    /* 1. Packet parse & encode FLOOD */
    const u8 wire_flood[] = {
        (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, /* header = 0x09 */
        0x02,                                   /* 2 hops x 1B */
        0xAA, 0xBB,
        'H','e','l','l','o'
    };
    CHECK_EQ(mc_packet_parse(wire_flood, sizeof(wire_flood), g_pkt), 1, "pkt_parse_flood");
    CHECK_EQ(g_pkt[PKT_OFF_HEADER], 0x09, "pkt_hdr");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x02, "pkt_pathlen");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_PAYLOAD_LEN), 5, "pkt_paylen");
    CHECK_MEM(g_pkt + PKT_OFF_PAYLOAD, "Hello", 5, "pkt_payload");
    i32 enc_len = mc_packet_encode(g_pkt, raw);
    CHECK_EQ(enc_len, (i32)sizeof(wire_flood), "pkt_encode_flood_len");
    CHECK_MEM(raw, wire_flood, sizeof(wire_flood), "pkt_encode_flood_bytes");
    t_pass("packet_parse_encode_flood");

    /* 2. Packet transport codes + 2B hop mode */
    const u8 wire_tc[] = {
        (MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD, /* 0x14 */
        0x34, 0x12, 0x78, 0x56,                           /* tc0=0x1234, tc1=0x5678 */
        0x41,                                             /* hash_size=2 (bit6), count=1 => 2B path */
        0xDE, 0xAD,
        0x11, 0x22, 0x33
    };
    CHECK_EQ(mc_packet_parse(wire_tc, sizeof(wire_tc), g_pkt), 1, "pkt_parse_tc");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_TC0), 0x1234, "pkt_tc0");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_TC1), 0x5678, "pkt_tc1");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_PAYLOAD_LEN), 3, "pkt_tc_paylen");
    CHECK_EQ(mc_packet_encode(g_pkt, raw), (i32)sizeof(wire_tc), "pkt_encode_tc");
    CHECK_MEM(raw, wire_tc, sizeof(wire_tc), "pkt_encode_tc_bytes");
    t_pass("packet_transport_codes_2b_hop");

    /* 3. Packet reject invalid version & hash_size==4 (0xC0) & truncated */
    const u8 bad_ver[]  = { 0x41, 0x00, 0xAA }; /* ver=1 */
    const u8 bad_hs4[]  = { 0x09, 0xC1, 1,2,3,4, 0xAA }; /* hash_size=4 */
    const u8 bad_trunc[]= { 0x09, 0x05, 1, 2 }; /* path claims 5B, only 2B left */
    CHECK_EQ(mc_packet_parse(bad_ver, sizeof(bad_ver), g_pkt), 0, "pkt_reject_ver");
    CHECK_EQ(mc_packet_parse(bad_hs4, sizeof(bad_hs4), g_pkt), 0, "pkt_reject_hs4");
    CHECK_EQ(mc_packet_parse(bad_trunc, sizeof(bad_trunc), g_pkt), 0, "pkt_reject_trunc");
    t_pass("packet_reject_invalid");

    /* 4. Packet hash (normal TXT_MSG + TRACE golden vectors from tools/vectors.json) */
    const u8 w_txt[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, 0x00, 'h','e','l','l','o',' ','w','o','r','l','d' };
    CHECK_EQ(mc_packet_parse(w_txt, sizeof(w_txt), g_pkt), 1, "hash_txt_parse");
    mc_packet_hash(g_pkt, hash8);
    CHECK_MEM(hash8, V_TXT_HASH8, 8, "hash_txt_golden");

    const u8 w_trc[] = { (MC_PT_TRACE << 2) | MC_ROUTE_DIRECT, 0x03, 0x01, 0x02, 0x03, 'h','e','l','l','o',' ','w','o','r','l','d' };
    CHECK_EQ(mc_packet_parse(w_trc, sizeof(w_trc), g_pkt), 1, "hash_trace_parse");
    mc_packet_hash(g_pkt, hash8);
    CHECK_MEM(hash8, V_TRACE_HASH8, 8, "hash_trace_golden");
    t_pass("packet_hash_normal_and_trace");

    /* 5. SeenTable ring dedup & wrap */
    memset(g_seen, 0, sizeof(g_seen));
    u8 h0[8] = { 1,2,3,4,5,6,7,8 };
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 0, "seen_first_new");
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 1, "seen_second_dup");
    for (u32 i = 1; i <= SEEN_CAPACITY; i++) {
        u8 hx[8] = { (u8)i, (u8)(i >> 8), 0x55, 0xAA, 0, 0, 0, 1 };
        CHECK_EQ(mc_seen_check_add(g_seen, hx), 0, "seen_fill_ring");
    }
    /* After SEEN_CAPACITY new entries, h0 was evicted */
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 0, "seen_evicted_after_wrap");
    t_pass("seen_table_dedup_and_wrap");

    /* 6. Advert encode UTF-8 safe truncation + signed build & verify + tamper reject */
    u32 alen = mc_advert_encode_data(MC_ADV_TYPE_CHAT, 54987650, 73368800, 1,
                                     (const u8 *)"ПриветМир1234567890ПриветМир", 36, out);
    CHECK(alen > 9 && alen <= 32, "adv_utf8_len_le_32");
    CHECK_EQ(out[0], MC_ADV_TYPE_CHAT | MC_ADV_LATLON_MASK | MC_ADV_NAME_MASK, "adv_flags");

    init_test_node(MC_ADV_TYPE_REPEATER);
    const u8 *app = g_pkt + PKT_OFF_PAYLOAD + 100u;
    wr_le32(g_node + NODE_OFF_LON, 42u);
    g_node[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_NONE;
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1, "adv_build");
    CHECK_EQ(app[0], MC_ADV_TYPE_REPEATER | MC_ADV_NAME_MASK, "adv_none_flags");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_PAYLOAD_LEN), 101u + strlen("AsmTestNode"), "adv_none_len");
    CHECK_MEM(app + 1, "AsmTestNode", strlen("AsmTestNode"), "adv_none_name");

    const u8 policies[] = { ADVERT_LOC_SHARE, ADVERT_LOC_PREFS };
    for (u32 i = 0u; i < sizeof(policies); i++) {
        g_node[NODE_OFF_ADVERT_LOC_POLICY] = policies[i];
        CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1, "adv_location_build");
        CHECK(app[0] & MC_ADV_LATLON_MASK, "adv_location_flag");
        CHECK_EQ(rd_le32(app + 1), 0u, "adv_location_lat");
        CHECK_EQ(rd_le32(app + 5), 42u, "adv_location_lon");
    }
    wr_le32(g_node + NODE_OFF_LON, 0u);
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1, "adv_empty_location_build");
    CHECK_EQ(app[0] & MC_ADV_LATLON_MASK, 0u, "adv_empty_location_flag");
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 1, "adv_verify_ok");
    g_pkt[PKT_OFF_PAYLOAD + 40] ^= 0x01;
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 0, "adv_verify_tamper_reject");
    t_pass("advert_encode_build_verify");

    /* 7. Radio airtime math (869.618 MHz, BW 62.5kHz, SF8, CR5, preamble 32, 32B pkt) */
    u32 at = mc_radio_airtime_ms(g_node + NODE_OFF_RADIO, 32);
    CHECK(at >= 200 && at <= 450, "airtime_sf8_bw62k5_range");
    t_pass("radio_airtime_math");

    /* 8. Mesh routing: FLOOD forward, duplicate drop, loop reject, DIRECT match/strip, TRACE */
    init_test_node(MC_ADV_TYPE_REPEATER);
    u8 own_h = g_node[NODE_OFF_PUB_KEY];
    u8 other_h = (u8)(own_h ^ 0x55);

    const u8 wf[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, 0x01, other_h, 0x11, 0x22, 0x33 };
    CHECK_EQ(mc_packet_parse(wf, sizeof(wf), g_pkt), 1, "rt_flood_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_FORWARD_FLOOD, "rt_flood_fwd");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x02, "rt_flood_appended_hop");
    CHECK_EQ(g_pkt[PKT_OFF_PATH + 1], own_h, "rt_flood_own_hash");

    /* Same packet again -> duplicate drop */
    CHECK_EQ(mc_packet_parse(wf, sizeof(wf), g_pkt2), 1, "rt_dup_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt2), ROUTE_DROP, "rt_dup_drop");

    /* DIRECT with own hash as first hop -> strip hop & forward */
    const u8 wd[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT, 0x02, own_h, other_h, 0x44, 0x55, 0x66 };
    CHECK_EQ(mc_packet_parse(wd, sizeof(wd), g_pkt), 1, "rt_direct_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_FORWARD_DIRECT, "rt_direct_fwd");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x01, "rt_direct_stripped");
    CHECK_EQ(g_pkt[PKT_OFF_PATH], other_h, "rt_direct_next_hop");

    /* DIRECT with 0 hops remaining -> deliver locally */
    const u8 wl[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT, 0x00, 0x77, 0x88, 0x99 };
    CHECK_EQ(mc_packet_parse(wl, sizeof(wl), g_pkt), 1, "rt_local_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_LOCAL, "rt_local_deliver");
    t_pass("mesh_routing_flood_direct_dedup");

    /* 9. Repeater CLI commands */
    init_test_node(MC_ADV_TYPE_REPEATER);
    u32 rlen = mc_repeater_cli(g_node, (const u8 *)"ver", 3, out, sizeof(out));
    CHECK(rlen > 0 && t_strfind((const char *)out, rlen, "ommesh-fw 1") >= 0, "cli_ver");

    rlen = mc_repeater_cli(g_node, (const u8 *)"set name NewRepeater", 20, out, sizeof(out));
    CHECK(rlen > 0, "cli_set_name");
    rlen = mc_repeater_cli(g_node, (const u8 *)"get name", 8, out, sizeof(out));
    CHECK(t_strfind((const char *)out, rlen, "NewRepeater") >= 0, "cli_get_name");

    rlen = mc_repeater_cli(g_node, (const u8 *)"set tx 14", 9, out, sizeof(out));
    CHECK(rlen > 0, "cli_set_tx");
    CHECK_EQ((u8)g_node[NODE_OFF_RADIO + RCFG_OFF_TX_POWER], 14, "cli_tx_updated");
    t_pass("repeater_cli_commands");

    /* 10. Companion v14 binary frames */
    init_test_node(MC_ADV_TYPE_CHAT);
    /* Frame: '<' len_lo len_hi CMD_DEVICE_QUERY (0x16) */
    const u8 f_dq[] = { '<', 0x02, 0x00, CMD_DEVICE_QUERY, 0x03 };
    rlen = mc_companion_handle_frame(g_node, f_dq, sizeof(f_dq), out, sizeof(out));
    CHECK(rlen >= 5 && out[0] == '>' && out[3] == RESP_CODE_DEVICE_INFO, "comp_device_query");

    /* CMD_APP_START -> RESP_CODE_SELF_INFO */
    const u8 f_as[] = { '<', 0x08, 0x00, CMD_APP_START, 0x01, 0,0,0,0,0,0 };
    rlen = mc_companion_handle_frame(g_node, f_as, sizeof(f_as), out, sizeof(out));
    CHECK(rlen >= 38 && out[0] == '>' && out[3] == RESP_CODE_SELF_INFO, "comp_app_start");
    CHECK_MEM(out + 7, g_node + NODE_OFF_PUB_KEY, 32, "comp_self_info_pub");

    /* CMD_SET_DEVICE_TIME + CMD_GET_DEVICE_TIME */
    u8 f_st[] = { '<', 0x05, 0x00, CMD_SET_DEVICE_TIME, 0,0,0,0 };
    wr_le32(f_st + 4, 1735000000u);
    rlen = mc_companion_handle_frame(g_node, f_st, sizeof(f_st), out, sizeof(out));
    CHECK(rlen >= 4 && out[3] == RESP_CODE_OK, "comp_set_time");

    const u8 f_gt[] = { '<', 0x01, 0x00, CMD_GET_DEVICE_TIME };
    rlen = mc_companion_handle_frame(g_node, f_gt, sizeof(f_gt), out, sizeof(out));
    CHECK(rlen >= 8 && out[3] == RESP_CODE_CURR_TIME, "comp_get_time");
    CHECK_EQ(rd_le32(out + 4), 1735000000u, "comp_time_val");
    t_pass("companion_v14_binary_frames");

    /* 11. Radio Driver (SX1262 on ARM/Xtensa, LR2021 on RV32) via Mock HAL */
#if defined(ARCH_RV32)
    mock_hal_reset();
    g_node[NODE_OFF_RADIO + RCFG_OFF_FLAGS] = 0x01u; /* XTAL mode (no TCXO) */
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 0, "lr2021_init");
    CHECK(mock_reset_count >= 1, "lr2021_reset_called");
    CHECK_EQ(mock_cal_seen, 3, "lr2021_cal_and_fe");
    CHECK_EQ(mock_xosc_trim[3], 1, "lr2021_xosc_trim_sent");
    CHECK_EQ(mock_xosc_trim[0], 0x02, "lr2021_xosc_trim_xta");
    CHECK_EQ(mock_xosc_trim[1], 0x02, "lr2021_xosc_trim_xtb");
    CHECK_EQ(mock_last_sync, 0x12, "lr2021_syncword");

    const u8 tx_msg[] = { 0x09, 0x00, 'L', 'R', '2', '0', '2', '1' };
    CHECK_EQ(lr2021_tx(tx_msg, sizeof(tx_msg)), 0, "lr2021_tx");
    CHECK_EQ(mock_tx_len, sizeof(tx_msg), "lr2021_tx_len");
    CHECK_MEM(mock_tx_fifo, tx_msg, sizeof(tx_msg), "lr2021_tx_bytes");

    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 24, 90, (1u << 18) | (1u << 6)); /* RX_DONE | HEADER_VALID */
    i8 rx_snr = 0; u8 rx_rssi = 0;
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), &rx_snr, &rx_rssi), (i32)sizeof(tx_msg), "lr2021_rx");
    CHECK_MEM(raw2, tx_msg, sizeof(tx_msg), "lr2021_rx_bytes");
    CHECK_EQ(rx_snr, 24, "lr2021_rx_snr");
    CHECK_EQ(rx_rssi, 90, "lr2021_rx_rssi");

    /* CRC error & RX_DONE+HDR_CRC_ERR return -1; spurious HDR_CRC_ERR alone does not abort RX */
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 18) | (1u << 6) | (1u << 22));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_crc_err");
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 18) | (1u << 9));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_hdr_err");
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 9));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "lr2021_rx_spurious_hdr_err_ignored");

    /* v1.19 (#3739): LoRa explicit header without CRC (has_crc=0) returns -1 */
    mock_rx_has_crc = 0;
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 24, 90, (1u << 18) | (1u << 6));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_no_crc_drop");
    mock_rx_has_crc = 1;

    mock_hal_set_cad_irq(1u << 20); /* LR_IRQ_CAD_DONE */
    CHECK_EQ(lr2021_cad(), 0, "lr2021_cad_clear");
    mock_hal_set_cad_irq((1u << 20) | (1u << 7)); /* CAD_DONE | CAD_DETECTED */
    CHECK_EQ(lr2021_cad(), 1, "lr2021_cad_busy");
    t_pass("radio_lr2021_mock_init_tx_rx_cad");
#else
    mock_hal_reset_state();
    CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0, "sx1262_init");
    CHECK(mock_reset_count >= 1, "sx1262_reset_called");
    CHECK_EQ(mock_reg_rxgain, 0x96, "sx1262_rx_boost");
    CHECK_EQ(mock_reg_ocp, 0x38, "sx1262_ocp");
    CHECK_EQ(mock_reg_sw[0], 0x14, "sx1262_sw_hi");
    CHECK_EQ(mock_reg_sw[1], 0x24, "sx1262_sw_lo");

    const u8 tx_msg[] = { 0x09, 0x00, 'S', 'X', '1', '2', '6', '2' };
    mock_next_irq = SX1262_IRQ_TX_DONE;
    CHECK_EQ(sx1262_tx(tx_msg, sizeof(tx_msg)), 0, "sx1262_tx");
    CHECK_EQ(mock_tx_len, sizeof(tx_msg), "sx1262_tx_len");
    CHECK_MEM(mock_tx_buf, tx_msg, sizeof(tx_msg), "sx1262_tx_bytes");

    CHECK_EQ(sx1262_set_rx(), 0, "sx1262_set_rx");
    memcpy(mock_rx_buf, tx_msg, sizeof(tx_msg));
    mock_rx_len = sizeof(tx_msg);
    mock_pkt_rssi = 180; /* -90 dBm */
    mock_pkt_snr = 40;   /* +10 dB */
    mock_next_irq = SX1262_IRQ_RX_DONE;
    i8 rx_snr = 0; u8 rx_rssi = 0;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), &rx_snr, &rx_rssi), (i32)sizeof(tx_msg), "sx1262_rx");
    CHECK_MEM(raw2, tx_msg, sizeof(tx_msg), "sx1262_rx_bytes");

    /* Header error without RX_DONE and CRC error return -1 */
    mock_next_irq = SX1262_IRQ_HEADER_ERR;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_hdr_err");
    mock_next_irq = SX1262_IRQ_RX_DONE | SX1262_IRQ_CRC_ERR;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_crc_err");

    /* v1.19 (#3739): LoRa explicit header without CRC (reg 0x076B bit 4 == 0) returns -1 */
    mock_reg_rx_crc = 0x00;
    mock_next_irq = SX1262_IRQ_RX_DONE;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_no_crc_drop");
    mock_reg_rx_crc = 0x10;

    mock_next_irq = SX1262_IRQ_CAD_DONE;
    CHECK_EQ(sx1262_cad(), 0, "sx1262_cad_clear");
    mock_next_irq = SX1262_IRQ_CAD_DONE | SX1262_IRQ_CAD_DETECTED;
    CHECK_EQ(sx1262_cad(), 1, "sx1262_cad_busy");
    t_pass("radio_sx1262_mock_init_tx_rx_cad");
#endif

    t_puts("=== ALL PROTOCOL & RADIO TESTS PASSED ===\n");
    return 0;
}
