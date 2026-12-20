/* ============================================================================
 * Interactive Pure-ASM Firmware Emulator — Shared Host-Bus & Virtual HAL
 *
 * Host <-> QEMU Emulator framing over stdin (fd 0) / stdout (fd 1):
 *   [0xA5][msg_type:u8][len_lo:u8][len_hi:u8][payload:len]
 *
 * Host -> Emu:
 *   0x01 EMU_MSG_SER_IN    : raw virtual USB/UART bytes
 *   0x02 EMU_MSG_RADIO_RX  : [rssi_i8][snr_x4_i8][pkt_len][raw_air_pkt...]
 *   0x03 EMU_MSG_TICK      : [now_ms:u32_le][rtc_sec:u32_le]
 *   0x04 EMU_MSG_CONFIG    : [board_id:1][batt_mv:u16_le][seed_len:1][seed...][name_len:1][name...]
 *   0x05 EMU_MSG_QUIT      : graceful exit
 *
 * Emu -> Host:
 *   0x81 EMU_MSG_SER_OUT   : raw virtual USB/UART bytes
 *   0x82 EMU_MSG_RADIO_TX  : [freq_hz:u32_le][bw_hz:u32_le][sf:1][cr:1][tx_pwr:i8][pkt_len:1][raw...]
 *   0x83 EMU_MSG_READY     : [pub_key:32][role:1][board_id:1][arch_id:1][name_len:1][name...]
 *   0x84 EMU_MSG_LOG       : UTF-8 diagnostic log text
 *   0x85 EMU_MSG_PONG      : [now_ms:u32_le][rtc_sec:u32_le]
 * ============================================================================ */
#ifndef EMU_HAL_H
#define EMU_HAL_H

#include "test_harness.h"

#define EMU_MAGIC           0xA5u
#define EMU_MAX_PAYLOAD     512u

/* Host -> Emu */
#define EMU_MSG_SER_IN      0x01u
#define EMU_MSG_RADIO_RX    0x02u
#define EMU_MSG_TICK        0x03u
#define EMU_MSG_CONFIG      0x04u
#define EMU_MSG_QUIT        0x05u

/* Emu -> Host */
#define EMU_MSG_SER_OUT     0x81u
#define EMU_MSG_RADIO_TX    0x82u
#define EMU_MSG_READY       0x83u
#define EMU_MSG_LOG         0x84u
#define EMU_MSG_PONG        0x85u

/* Arch IDs reported in EMU_MSG_READY */
#if defined(ARCH_ARM)
#define EMU_ARCH_ID         1u
#define EMU_DEFAULT_BOARD   5u /* BOARD_PRO_MICRO */
#elif defined(ARCH_RV32)
#define EMU_ARCH_ID         2u
#define EMU_DEFAULT_BOARD   3u /* BOARD_XIAO_C6 */
#elif defined(ARCH_XTENSA)
#define EMU_ARCH_ID         3u
#define EMU_DEFAULT_BOARD   1u /* BOARD_HELTEC_V4 */
#else
#define EMU_ARCH_ID         0u
#define EMU_DEFAULT_BOARD   1u
#endif

/* CRT0 Linux syscalls */
extern int sys_read(int fd, void *buf, u32 len);
extern int sys_write_fd(int fd, const void *buf, u32 len);

/* Shared host-bus framing */
int  emu_bus_recv(u8 *out_type, u8 *out_buf, u32 max_len, u32 *out_len);
void emu_bus_send(u8 msg_type, const u8 *payload, u32 len);
void emu_send_serial(const u8 *data, u32 len);
void emu_send_log(const char *msg);
void emu_send_ready(const u8 *node, u8 role, u8 board_id);
void emu_send_radio_tx(const u8 *node, const u8 *raw_pkt, u32 pkt_len);
void emu_send_pong(u32 now_ms, u32 rtc_sec);

/* Virtual HAL state & node initializer */
extern u32 emu_now_ms;
extern u32 emu_batt_mv;
extern i32 emu_temp_dc;
extern u8  emu_board_id;

void emu_prng_seed(const u8 *seed32);
void emu_node_init_defaults(u8 *node, const u8 *seed32, const char *name, u8 role);
void emu_apply_config(u8 *node, u8 role, const u8 *cfg, u32 cfg_len);
void emu_ota_init(void *ota_sess);

/* Common assembly prototypes */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_packet_parse(const u8 *raw, u32 raw_len, void *pkt);
extern i32  mc_packet_encode(const void *pkt, u8 *raw255);
extern void mc_packet_hash(const void *pkt, u8 *hash8);
extern u32  mc_seen_check_add(void *seen_tbl, const u8 *hash8);
extern u32  mc_advert_build_packet(void *node, void *out_pkt);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_mcep_handle_cmd(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern void mc_ota_init(void *s, const void *vt, void *ctx);
extern u32  mc_ota_handle_req(void *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);

#endif /* EMU_HAL_H */
