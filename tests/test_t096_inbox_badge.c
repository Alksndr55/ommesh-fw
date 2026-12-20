#include "mc_comp.h"
#include "mc_alerts.h"
#include "mc_ui.h"
#include "test_harness.h"

const McBoardDesc g_board_desc = {
    .board_id = BOARD_T096, .mcep_board_id = MCEP_BOARD_HELTEC_T096,
    .disp_type = DISP_TYPE_ST7735,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT | HW_CAP_ALERT_EXT_LED,
    .piezo_a_pin = 31u, .piezo_b_pin = 29u, .ext_led_pin = 45u, .alert_outputs = 7u,
};

static NodeState node, peer;
static McUiState ui;
static u8 fb[25600], shared[32], notify_buf[COMP_MAX_FRAME_SIZE];
static u32 accept, notify_len;
volatile u32 mc_alert_test_regs[0x580u/4u], mc_alert_test_ext_regs[0x580u/4u];
volatile u32 mc_alert_test_ext_cnf=2u;
void mc_alert_board_led(u32 on) { (void)on; }
u32 mc_alert_board_light_allowed(void) { return 1u; }
u32 mc_alert_board_now(void) { return node.uptime_ms; }
void mc_alert_test_gpio(u32 pin, u32 level) { (void)pin; (void)level; }

static u32 notify(const u8 *body, u32 len) {
    notify_len = len;
    memcpy(notify_buf, body, len);
    return accept;
}

static void badge(u32 expected, const char *why) {
    u8 state[256];
    if (ui.mode != 2u) {
        (void)mc_ui_render(&ui, &node, 4000, fb);
        CHECK_EQ(mc_ui_render_surface(&ui, &node, 4000, fb, 1u), 1, "T096 TFT surface renderer");
    } else {
        CHECK_EQ(mc_ui_render(&ui, &node, 4000, fb), 0, "sync does not wake screen");
    }
    u32 len = mc_ui_format_state(&node, state, sizeof(state));
    if (expected) {
        char needle[] = " msg=0";
        needle[5] = (char)('0' + expected);
        CHECK(t_strfind((const char *)state, len, needle) >= 0, why);
    } else {
        CHECK(t_strfind((const char *)state, len, " msg=") < 0, why);
    }
    CHECK_EQ(mc_companion_ui_pending_messages(), expected, why);
}

static u32 frame(const u8 *body, u32 len, u8 *out) {
    u8 wire[260] = {COMP_FRAME_IN, 0, 0};
    mc_wr_le16(wire + 1, (u16)len);
    memcpy(wire + 3, body, len);
    return mc_companion_handle_frame(&node, wire, len + 3u, out, 260);
}

static void rx(u8 type, u8 serial) {
    const u8 text[] = {serial, 3, 1, 0, (u8)(type << 2), 'h', 'i', 0};
    Packet pkt = {0}, ack;
    u8 out[260];
    pkt.header = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    pkt.payload[0] = node.pub_key[0];
    pkt.payload[1] = peer.pub_key[0];
    pkt.payload_len = (u16)(2u + mc_encrypt_then_mac(shared, pkt.payload + 2, text, sizeof(text)));
    CHECK_EQ(mc_companion_rx_packet(&node, &pkt, out, &ack), 4, "encrypted RF text admitted");
}

int test_main(void) {
    u8 seed[32] = {6}, contact[148] = {CMD_ADD_UPDATE_CONTACT}, out[260];
    mc_ed25519_from_seed(seed, node.prv_key, node.pub_key);
    seed[0] = 23;
    mc_ed25519_from_seed(seed, peer.prv_key, peer.pub_key);
    memcpy(contact + 1, peer.pub_key, 32);
    contact[33] = MC_ADV_TYPE_CHAT;
    contact[35] = OUT_PATH_UNKNOWN;
    node.role = MC_ADV_TYPE_CHAT;
    node.uptime_ms = 4000;
    ui.mode = 1u; /* MANUAL on, home */
    g_comp_app_ver = 3;
    CHECK_EQ(frame(contact, sizeof(contact), out), 4, "known peer");
    CHECK(mc_ed25519_key_exchange(peer.prv_key, node.pub_key, shared), "shared key");
    const u8 sync[] = {CMD_SYNC_NEXT_MESSAGE};
    rx(MC_TXT_TYPE_PLAIN, 1);
    rx(MC_TXT_TYPE_CLI_DATA, 2);
    rx(MC_TXT_TYPE_PLAIN, 3);
    badge(2, "queued text counts, CLI does not");
    accept = 0;
    CHECK_EQ(mc_companion_send_legacy_next(notify), 0, "failed BLE enqueue");
    badge(2, "failed BLE enqueue retains unchanged counter");
    CHECK_EQ(g_msgq_count, 3, "no pop when enqueue fails");
    accept = 1;
    CHECK_EQ(mc_companion_send_legacy_next(notify), 1, "legacy BLE accepts one");
    CHECK_EQ(notify_buf[0], RESP_CODE_CONTACT_MSG_V3, "stock wire body unchanged");
    badge(1, "partial BLE sync clears exactly one");
    CHECK(frame(sync, sizeof(sync), out) > 4, "stock USB CLI response");
    badge(1, "syncing CLI does not decrement visible count");
    rx(MC_TXT_TYPE_PLAIN, 4);
    badge(2, "fresh arrival during drain counted");
    CHECK(frame(sync, sizeof(sync), out) > 4, "stock USB message response");
    badge(1, "fresh arrival remains while older one is drained");
    ui.page_idx = 1u; /* Messages page */
    badge(0, "local Messages page marks visible backlog seen");
    CHECK_EQ(g_msgq_count, 1, "local viewing never removes phone backlog");
    ui.page_idx = 0u;
    ui.mode = 2u; /* Off */
    rx(MC_TXT_TYPE_PLAIN, 5);
    badge(1, "new record counted but display stays off");
    CHECK(frame(sync, sizeof(sync), out) > 4, "locally seen message still transfers");
    badge(1, "old viewed message does not hide newer count");
    CHECK(frame(sync, sizeof(sync), out) > 4, "last message transfers");
    badge(0, "final sync clears badge without waking display");
    CHECK_EQ(g_ui_msg_count, 4, "local history not erased by transfer or opening list");
    CHECK_EQ(mc_companion_send_legacy_next(notify), 1, "stock empty reply accepted");
    CHECK_EQ(notify_len, 1, "stock empty response length");
    CHECK_EQ(notify_buf[0], RESP_CODE_NO_MORE_MSGS, "stock empty response opcode");
    t_pass("T096 TFT badge updates only drained text, retains history and local seen state");
    return 0;
}
