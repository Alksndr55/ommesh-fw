/* ============================================================================
 * MeshCore Core — Advertisement AppData & Signed Packet Build / Verify
 * ============================================================================ */
#include "mc_core.h"

__attribute__((weak)) extern u32 mc_timeserve_is_serving(void);

static u32 utf8_prefix_len(const u8 *s, u32 len, u32 max_bytes) {
    u32 off = 0u;
    while (off < len) {
        u8 b0 = s[off];
        if (b0 == 0u) break;

        u32 seq;
        if (b0 < 0x80u)      seq = 1u;
        else if (b0 < 0xC2u) break;
        else if (b0 <= 0xDFu) seq = 2u;
        else if (b0 <= 0xEFu) seq = 3u;
        else if (b0 <= 0xF4u) seq = 4u;
        else break;

        if (off + seq > max_bytes || off + seq > len) {
            break;
        }
        bool ok = true;
        for (u32 k = 1u; k < seq; k++) {
            if ((s[off + k] & 0xC0u) != 0x80u) {
                ok = false;
                break;
            }
        }
        if (!ok) break;

        if (seq == 3u) {
            u8 b1 = s[off + 1u];
            if ((b0 == 0xE0u && b1 < 0xA0u) || (b0 == 0xEDu && b1 > 0x9Fu)) {
                break;
            }
        } else if (seq == 4u) {
            u8 b1 = s[off + 1u];
            if ((b0 == 0xF0u && b1 < 0x90u) || (b0 == 0xF4u && b1 > 0x8Fu)) {
                break;
            }
        }
        off += seq;
    }
    return off;
}

u32 mc_advert_encode_data(u8 adv_type, i32 lat_udeg, i32 lon_udeg, u32 has_loc,
                          const u8 *name, u32 name_len, u8 *out32) {
    u8 flags = (u8)(adv_type & 0x0Fu);
    u32 i = 1u;

    if (has_loc) {
        flags |= MC_ADV_LATLON_MASK;
        mc_wr_le32(&out32[1], (u32)lat_udeg);
        mc_wr_le32(&out32[5], (u32)lon_udeg);
        i = 9u;
    }

    if (name && name_len > 0u) {
        u32 n = utf8_prefix_len(name, name_len, MC_MAX_ADVERT_DATA_SIZE - i);
        if (n > 0u) {
            flags |= MC_ADV_NAME_MASK;
            memcpy(&out32[i], name, n);
            i += n;
        }
    }

    out32[0] = flags;
    return i;
}

u32 mc_advert_build_packet(const NodeState *node, Packet *pkt) {
    if (!node || !pkt) {
        return 0u;
    }

    memset(pkt, 0, PKT_OFF_PATH);
    pkt->header = (u8)((MC_PT_ADVERT << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD);

    u32 hash_mode = (node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hash_mode > 2u) {
        hash_mode = 0u;
    }
    pkt->path_len = (u8)(hash_mode << 6);

    u32 name_len = 0u;
    while (name_len < 31u && node->node_name[name_len] != 0u) {
        name_len++;
    }

    bool include_location = (node->advert_loc_policy == ADVERT_LOC_SHARE ||
                             node->advert_loc_policy == ADVERT_LOC_PREFS) &&
                            (node->lat_udeg != 0 || node->lon_udeg != 0);

    /* sign_msg = pub_key(32) || rtc_sec(4 LE) || app_data(1..32) */
    u8 sign_msg[36u + MC_MAX_ADVERT_DATA_SIZE];
    u8 *app = &sign_msg[36];

    u32 app_len = mc_advert_encode_data(
        node->role, node->lat_udeg, node->lon_udeg, include_location,
        node->node_name, name_len, app
    );

    /* If repeater is serving network time, splice FEAT1_TIME_SERVER (0x4000 LE) */
    if (node->role == MC_ADV_TYPE_REPEATER && mc_timeserve_is_serving && mc_timeserve_is_serving()) {
        u8 flags = app[0];
        u32 ins = (flags & MC_ADV_LATLON_MASK) ? 9u : 1u;
        u32 tail_len = app_len - ins;
        u32 max_tail = 30u - ins; /* 32 - (ins + 2) */
        if (tail_len > max_tail) {
            tail_len = max_tail;
            /* Avoid splitting a UTF-8 continuation sequence */
            while (tail_len > 0u && (app[ins + tail_len] & 0xC0u) == 0x80u) {
                tail_len--;
            }
        }
        if (tail_len > 0u) {
            memmove(&app[ins + 2u], &app[ins], tail_len);
        }
        app[ins]      = 0x00u;
        app[ins + 1u] = 0x40u; /* FEAT1_TIME_SERVER = 0x4000 LE */
        flags |= MC_ADV_FEAT1_MASK;
        if (tail_len == 0u) {
            flags &= (u8)~MC_ADV_NAME_MASK;
        }
        app[0] = flags;
        app_len = ins + tail_len + 2u;
    }

    memcpy(&sign_msg[0], node->pub_key, MC_PUB_KEY_SIZE);
    mc_wr_le32(&sign_msg[32], node->rtc_sec);

    memcpy(&pkt->payload[0], sign_msg, 36u);
    if (app_len > 0u) {
        memcpy(&pkt->payload[100], app, app_len);
    }

    mc_ed25519_sign(node->prv_key, node->pub_key, sign_msg, 36u + app_len, &pkt->payload[36]);
    pkt->payload_len = (u16)(100u + app_len);
    return 1u;
}

u32 mc_advert_verify_packet(const Packet *pkt) {
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype != MC_PT_ADVERT) {
        return 0u;
    }

    u32 plen = pkt->payload_len;
    if (plen < 100u || plen > 100u + MC_MAX_ADVERT_DATA_SIZE) {
        return 0u;
    }

    u32 app_len = plen - 100u;
    u8 msg[36u + MC_MAX_ADVERT_DATA_SIZE];
    memcpy(&msg[0], &pkt->payload[0], 36u);
    if (app_len > 0u) {
        memcpy(&msg[36], &pkt->payload[100], app_len);
    }
    return mc_ed25519_verify(&pkt->payload[0], msg, 36u + app_len, &pkt->payload[36]);
}
