/* ============================================================================
 * MeshCore Freestanding C — Regions & Room Server
 * Replaces arch/{arm,rv32,xtensa}/proto/region_room.S.
 * ============================================================================ */
#include "mc_core.h"

extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32) __attribute__((weak));

/* ============================================================================
 * 1. Regions
 * ============================================================================ */
static void region_hash_name(const u8 *name, u32 len, u8 *out32) {
    u8 buf[32];
    u32 pos = 0;
    if (len == 0u) {
        memset(out32, 0, 32u);
        return;
    }
    if (name[0] != '#') buf[pos++] = '#';
    for (u32 i = 0; i < len && pos < 32u; i++) buf[pos++] = name[i];
    mc_sha256(buf, pos, out32);
}

void mc_region_transport_key(const u8 *name, u32 len, u8 *key16) {
    u8 digest[32];
    if (len == 0u) {
        memset(key16, 0, 16u);
        return;
    }
    region_hash_name(name, len, digest);
    memcpy(key16, digest, 16u);
}

u16 mc_region_transport_code(const u8 *name, u32 len) {
    if (len == 0u) return 0u;
    u8 digest[32];
    region_hash_name(name, len, digest);
    u16 code = mc_rd_le16(digest);
    if (code == 0u) code = 1u;
    else if (code == 0xFFFFu) code = 0xFFFEu;
    return code;
}

static u16 region_pkt_code_impl(const u8 *key16, const Packet *pkt) {
    if (!key16 || !pkt) return 0u;
    u32 plen = pkt->payload_len;
    if (plen > MC_MAX_PACKET_PAYLOAD) plen = MC_MAX_PACKET_PAYLOAD;
    u8 msg[1u + MC_MAX_PACKET_PAYLOAD];
    msg[0] = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (plen > 0u) memcpy(msg + 1u, pkt->payload, plen);
    u8 mac[2];
    mc_hmac_sha256(key16, 16u, msg, plen + 1u, mac, 2u);
    u16 code = mc_rd_le16(mac);
    if (code == 0u) code = 1u;
    else if (code == 0xFFFFu) code = 0xFFFEu;
    return code;
}

u16 mc_region_pkt_code(const u8 *key16, const Packet *pkt) {
    return region_pkt_code_impl(key16, pkt);
}
extern u16 mc_region_packet_code(const u8 *key16, const Packet *pkt)
    __attribute__((alias("mc_region_pkt_code")));

u32 mc_region_table_add(McRegionTable *tbl, const u8 *name, u32 len, u8 flags) {
    if (!tbl || !name || len == 0u || tbl->count >= 16u) return 0u;
    u8 digest[32];
    region_hash_name(name, len, digest);
    u32 idx = tbl->count;
    memcpy(tbl->slots[idx].key16, digest, 16u);
    tbl->slots[idx].code   = mc_rd_le16(digest);
    tbl->slots[idx].flags  = flags;
    tbl->slots[idx].active = 1u;
    tbl->count = (u8)(idx + 1u);
    return 1u;
}

u32 mc_region_filter_check(const McRegionTable *tbl, const Packet *pkt) {
    if (!tbl) return 1u;
    if (!pkt) return 0u;
    if ((pkt->header & MC_PH_ROUTE_MASK) == MC_ROUTE_TRANSPORT_FLOOD && pkt->tc0 != 0u) {
        u32 cnt = tbl->count;
        if (cnt > 16u) cnt = 16u;
        for (u32 i = 0; i < cnt; i++) {
            if (!tbl->slots[i].active || (tbl->slots[i].flags & 1u)) continue;
            if (tbl->slots[i].code == pkt->tc0 ||
                region_pkt_code_impl(tbl->slots[i].key16, pkt) == pkt->tc0) {
                return 1u;
            }
        }
        return 0u;
    }
    return (tbl->wildcard_flags & 1u) ? 0u : 1u;
}

/* ============================================================================
 * 2. Room Server
 * ============================================================================ */
static u32 room_copy_cstr(const char *s, u8 *dst, u32 cap) {
    u32 i = 0;
    while (i < cap && s[i] != '\0') { dst[i] = (u8)s[i]; i++; }
    return i;
}

static u32 room_cli_common_tail(const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    if (mc_str_starts(cmd, cmd_len, "discover.neighbors")) return room_copy_cstr("Unknown command", resp, resp_cap);
    if (mc_str_starts(cmd, cmd_len, "set repeat on"))      return room_copy_cstr("ERR - repeat now deprecated", resp, resp_cap);
    if (mc_str_starts(cmd, cmd_len, "neighbors"))          return room_copy_cstr("not supported", resp, resp_cap);
    if (mc_str_starts(cmd, cmd_len, "get role"))           return room_copy_cstr("> room_server", resp, resp_cap);
    return 0u;
}

static u32 room_fmt_stats(u32 posts, u32 pushes, u8 *resp, u32 cap) {
    u32 pos = 0;
    mc_buf_puts(resp, cap, &pos, "posts=");
    mc_buf_put_u32(resp, cap, &pos, posts);
    mc_buf_puts(resp, cap, &pos, " pushes=");
    mc_buf_put_u32(resp, cap, &pos, pushes);
    return pos;
}

void mc_room_init(McRoomState *r, const u8 *seed32) {
    (void)seed32;
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

u32 mc_room_add_sub(McRoomState *r, const u8 *pub32, u8 perm) {
    if (!r || !pub32 || r->sub_count >= 8u) return 0u;
    McRoomSub *s = &r->subs[r->sub_count];
    memset(s, 0, sizeof(*s));
    memcpy(s->pub_key, pub32, 32u);
    s->perm = perm;
    r->sub_count++;
    return 1u;
}

u32 mc_room_handle_post(McRoomState *r, const u8 *author32, u32 ts, const u8 *text, u32 text_len) {
    if (!r || !text || text_len == 0u) return 0u;
    if (text_len > 151u) text_len = 151u;

    u32 idx = r->next_post & 15u;
    McRoomPost *p = &r->posts[idx];
    p->author_pub4 = author32 ? mc_rd_le32(author32) : 0u;
    p->timestamp   = ts;
    p->text_len    = text_len;
    memcpy(p->text, text, text_len);
    p->text[text_len] = 0u;

    r->next_post = (idx + 1u) & 15u;
    r->post_count++;
    if (ts > r->clock_sec) r->clock_sec = ts;
    return 1u;
}

u32 mc_room_push_next(McRoomState *r, u32 sub_idx, u8 *out, u32 out_cap) {
    if (!r || !out || sub_idx >= r->sub_count) return 0u;
    McRoomSub *s = &r->subs[sub_idx];
    if (s->pending_ack != 0u || s->failures >= 3u) return 0u;

    u32 total = r->post_count;
    if (total == 0u) return 0u;
    u32 avail = (total > 16u) ? 16u : total;
    u32 oldest = (r->next_post - avail) & 15u;
    u32 sub_pfx4 = mc_rd_le32(s->pub_key);
    for (u32 k = 0; k < avail; k++) {
        const McRoomPost *p = &r->posts[(oldest + k) & 15u];
        if (p->timestamp <= s->sync_since) continue;
        if (p->author_pub4 == sub_pfx4) continue;
        u32 plen = 9u + p->text_len;
        if (plen > out_cap) return 0u;
        mc_wr_le32(out, p->timestamp);
        out[4] = 0x08u;
        mc_wr_le32(out + 5u, p->author_pub4);
        memcpy(out + 9u, p->text, p->text_len);
        u8 hbuf[196], digest[32];
        memcpy(hbuf, out, plen);
        memcpy(hbuf + plen, s->pub_key, 32u);
        mc_sha256(hbuf, plen + 32u, digest);
        u32 ack = mc_rd_le32(digest);
        s->pending_ack = ack ? ack : 1u;
        s->push_ts     = p->timestamp;
        r->push_count++;
        return plen;
    }
    return 0u;
}

u32 mc_room_ack_push(McRoomState *r, u32 ack) {
    if (!r || ack == 0u) return 0u;
    u32 scnt = r->sub_count;
    if (scnt > 8u) scnt = 8u;
    for (u32 i = 0; i < scnt; i++) {
        if (r->subs[i].pending_ack == ack) {
            r->subs[i].pending_ack = 0u;
            r->subs[i].failures    = 0u;
            r->subs[i].sync_since  = r->subs[i].push_ts;
            return 1u;
        }
    }
    return 0u;
}

u32 mc_room_cli(McRoomState *r, u32 now_sec, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    if (!r || !cmd || !resp || resp_cap == 0u) return 0u;
    u32 pfx = mc_str_starts(cmd, cmd_len, "room.post");
    if (pfx) {
        const u8 *s = cmd + pfx;
        u32 n = cmd_len - pfx;
        while (n > 0u && *s == ' ') { s++; n--; }
        if (n == 0u) return room_copy_cstr("ERR empty message", resp, resp_cap);
        u32 ts = now_sec ? now_sec : (r->clock_sec + 1u);
        mc_room_handle_post(r, 0, ts, s, n);
        return room_copy_cstr("OK", resp, resp_cap);
    }
    if (mc_str_starts(cmd, cmd_len, "room.stats")) {
        return room_fmt_stats(r->post_count, r->push_count, resp, resp_cap);
    }
    if (mc_str_starts(cmd, cmd_len, "room.clear")) {
        r->next_post  = 0u;
        r->post_count = 0u;
        memset(r->posts, 0, sizeof(r->posts));
        return room_copy_cstr("OK", resp, resp_cap);
    }
    return room_cli_common_tail(cmd, cmd_len, resp, resp_cap);
}
