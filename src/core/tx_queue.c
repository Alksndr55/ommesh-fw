/* ============================================================================
 * MeshCore Core — Repeater TX Queue, Delay/CAD Retry, Scheduler & Radio Logger
 * Freestanding C (zero libc/heap/FPU, Xtensa dc232b safe via mc_udiv32).
 * Addresses:
 *   - #4:  Unified dutycycle / af lookup across ARM, RV32, Xtensa
 *   - #6:  flood.advert.interval (0 disables scheduled flood; 3..168h honored)
 *   - #7:  Separate txdelay (flood) and direct.txdelay (direct/trace)
 *   - #8:  cad_enabled respected when transmitting/forwarding
 *   - #10: Non-blocking TX queue with CAD busy retry + deadline, fwd_count on
 *          TX_DONE only, and seen-table rollback on drop/failure
 *   - #12: Live USB console radio event logging gated by g_cli_prefs.logging
 * ============================================================================ */
#include "mc_core.h"

extern u32 mc_dutycycle_allow(void *d_ptr, u32 now_ms, u32 airtime_ms, u32 factor) __attribute__((weak));
extern u32 mc_ack_table_touch(void *tbl_ptr, u32 ack, u32 now_ms) __attribute__((weak));

u32 g_rptr_txq_len;

#define MC_TXQ_MAX_DELAY_MS     4000u
#define MC_TXQ_CAD_MIN_WAIT_MS  3000u
#define MC_TXQ_CAD_MAX_WAIT_MS  6000u
#define MC_TXQ_CAD_MAX_RETRIES  20u
#define MC_COMP_CAD_WINDOW_MS   4000u
#define MC_COMP_CAD_BACKOFF_MS  40u
#define MC_COMP_DUTY_RETRIES    25u

/* Internal deferral reason; the public executor reports either wait as 1. */
#define COMP_TX_WAIT_CAD        3u

/* ============================================================================
 * Radio Event Logger (Issue #12)
 * Emits single-line events to USB serial when g_cli_prefs.logging != 0.
 * ============================================================================ */
static void log_emit(void (*log_write)(const u8 *buf, u32 len), const u8 *buf, u32 len) {
    if (!log_write || len == 0u || g_cli_prefs.logging == 0u) return;
    log_write(buf, len);
}

static void log_put_snr_x4(u8 *buf, u32 cap, u32 *pos, i8 snr_x4) {
    static const char *const k_q2[4] = { ".00", ".25", ".50", ".75" };
    i32 v = (i32)snr_x4;
    if (v < 0) {
        mc_buf_putc(buf, cap, pos, '-');
        v = -v;
    }
    mc_buf_put_u32(buf, cap, pos, (u32)v >> 2);
    mc_buf_puts(buf, cap, pos, k_q2[(u32)v & 3u]);
}

void mc_rptr_log_rx(void (*log_write)(const u8 *buf, u32 len),
                    const Packet *pkt, u32 raw_len, i16 rssi_dbm) {
    if (!log_write || !pkt || g_cli_prefs.logging == 0u) return;
    u8 line[128];
    u32 pos = 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = (u8)(pkt->header & MC_PH_ROUTE_MASK);
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] RX len=");
    mc_buf_put_u32(line, sizeof(line), &pos, raw_len);
    mc_buf_puts(line, sizeof(line), &pos, " type=");
    mc_buf_put_u32(line, sizeof(line), &pos, ptype);
    mc_buf_puts(line, sizeof(line), &pos, " route=");
    mc_buf_put_u32(line, sizeof(line), &pos, route);
    mc_buf_puts(line, sizeof(line), &pos, " rssi=");
    mc_buf_put_i32(line, sizeof(line), &pos, (i32)rssi_dbm);
    mc_buf_puts(line, sizeof(line), &pos, " snr=");
    log_put_snr_x4(line, sizeof(line), &pos, pkt->snr);
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_rx_err(void (*log_write)(const u8 *buf, u32 len), i32 code) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[64];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] RX ERR code=");
    mc_buf_put_i32(line, sizeof(line), &pos, code);
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_ok(void (*log_write)(const u8 *buf, u32 len),
                       const Packet *pkt, u32 raw_len, u32 air_ms, u32 is_fwd) {
    if (!log_write || !pkt || g_cli_prefs.logging == 0u) return;
    u8 line[128];
    u32 pos = 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = (u8)(pkt->header & MC_PH_ROUTE_MASK);
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX OK len=");
    mc_buf_put_u32(line, sizeof(line), &pos, raw_len);
    mc_buf_puts(line, sizeof(line), &pos, " air=");
    mc_buf_put_u32(line, sizeof(line), &pos, air_ms);
    mc_buf_puts(line, sizeof(line), &pos, "ms type=");
    mc_buf_put_u32(line, sizeof(line), &pos, ptype);
    mc_buf_puts(line, sizeof(line), &pos, " route=");
    mc_buf_put_u32(line, sizeof(line), &pos, route);
    mc_buf_puts(line, sizeof(line), &pos, is_fwd ? " fwd=1\r\n" : " fwd=0\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_fail(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 detail) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[96];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX FAIL ");
    mc_buf_puts(line, sizeof(line), &pos, reason ? reason : "err");
    if (detail != 0u) {
        mc_buf_puts(line, sizeof(line), &pos, " code=");
        mc_buf_put_u32(line, sizeof(line), &pos, detail);
    }
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_skip(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 wait_ms) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[96];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX SKIP ");
    mc_buf_puts(line, sizeof(line), &pos, reason ? reason : "skip");
    if (wait_ms != 0u) {
        mc_buf_puts(line, sizeof(line), &pos, " wait=");
        mc_buf_put_u32(line, sizeof(line), &pos, wait_ms);
        mc_buf_puts(line, sizeof(line), &pos, "ms");
    }
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

/* ============================================================================
 * Duty Cycle & Flood Advert Helpers (Issues #4 & #6)
 * ============================================================================ */
u32 mc_rptr_get_af(void) {
    mc_cli_prefs_ensure_init();
    if (g_rptr_af_set != 0u) {
        return (g_rptr_af > 99u) ? 99u : g_rptr_af;
    }
    u32 af = mc_udiv32(g_cli_prefs.af_x1000 + 500u, 1000u);
    return (af > 99u) ? 99u : af;
}

u32 mc_rptr_flood_advert_due(u32 now_ms, u32 last_adv_ms, u8 flood_interval_h) {
    if (flood_interval_h == 0u) return 0u;
    u32 hrs = flood_interval_h;
    if (hrs > 168u) hrs = 168u;
    u32 period_ms = hrs * 3600000u;
    return ((now_ms - last_adv_ms) >= period_ms) ? 1u : 0u;
}

/* ============================================================================
 * TX Queue, Forwarding Delays & CAD Retry (Issues #7, #8, #10)
 * ============================================================================ */
void mc_txq_init(McTxQueue *q) {
    if (!q) return;
    memset(q, 0, sizeof(*q));
    g_rptr_txq_len = 0u;
}

u32 mc_txq_calc_delay_ms(const NodeState *node, const Packet *pkt, u32 route_act, u32 enc_len) {
    if (!node || !pkt) return 0u;
    mc_cli_prefs_ensure_init();
    u32 air_ms = mc_radio_airtime_ms(&node->radio, (enc_len > 0u) ? enc_len : ((u32)pkt->payload_len + 8u));
    if (air_ms == 0u) air_ms = 50u;

    if (route_act == ROUTE_FORWARD_DIRECT || route_act == ROUTE_FORWARD_TRACE) {
        u32 df = (u32)g_cli_prefs.direct_tx_delay_x1000;
        if (df == 0u) return 0u;
        u32 d = mc_udiv32(air_ms * df, 1000u);
        if (d == 0u) d = 1u;
        if (d > MC_TXQ_MAX_DELAY_MS) d = MC_TXQ_MAX_DELAY_MS;
        return d;
    }

    /* Flood forwarding delay: scales with airtime * txdelay and SNR score */
    u32 ff = (u32)g_cli_prefs.tx_delay_x1000;
    if (ff == 0u) return 0u;

    u32 base = mc_udiv32(air_ms * ff, 1000u);
    if (base < 4u) base = 4u;

    /* Higher SNR (closer to sender) waits slightly longer so distant edge
     * repeaters forward first (score 1..5, mapped to 0.5x..1.5x of base). */
    i32 snr_db = (i32)pkt->snr >> 2;
    u32 mult_q4; /* in quarter-steps: 2=0.5x .. 6=1.5x */
    if      (snr_db <= -10) mult_q4 = 2u;
    else if (snr_db <= -4)  mult_q4 = 3u;
    else if (snr_db <=  2)  mult_q4 = 4u;
    else if (snr_db <=  8)  mult_q4 = 5u;
    else                    mult_q4 = 6u;

    u32 delay = (base * mult_q4) >> 2;
    /* Small deterministic per-node/packet jitter (0..base/8) to break ties */
    u32 jspan = (base >> 3);
    if (jspan > 0u) {
        u8 mix = (u8)(node->pub_key[0] ^ pkt->payload[0] ^ pkt->path_len);
        delay += mc_umod32((u32)mix, jspan + 1u);
    }
    if (delay == 0u) delay = 1u;
    if (delay > MC_TXQ_MAX_DELAY_MS) delay = MC_TXQ_MAX_DELAY_MS;
    return delay;
}

static void txq_sync_len(const McTxQueue *q) {
    g_rptr_txq_len = q ? (u32)q->count : 0u;
}

static void txq_drop_item(McTxQueue *q, NodeState *node, McTxItem *it,
                          void (*log_write)(const u8 *buf, u32 len),
                          const char *reason, u32 detail, u32 is_skip) {
    mc_stats_note_err_event();
    if ((it->flags & MC_TXQ_FLAG_FWD) != 0u && node) {
        mc_seen_remove(&node->seen, it->hash8);
    }
    if (is_skip) {
        mc_rptr_log_tx_skip(log_write, reason, detail);
    } else {
        mc_rptr_log_tx_fail(log_write, reason, detail);
    }
    it->active = 0u;
    if (q->count > 0u) q->count--;
    txq_sync_len(q);
}

u32 mc_txq_enqueue(McTxQueue *q, NodeState *node, const Packet *pkt,
                   const u8 *hash8, u32 now_ms, u32 delay_ms, u8 flags,
                   void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || !pkt) return 0u;
    McTxItem *slot = NULL;
    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        if (!q->items[i].active) {
            slot = &q->items[i];
            break;
        }
    }
    if (!slot) {
        mc_stats_note_err_event();
        if ((flags & MC_TXQ_FLAG_FWD) != 0u && node && hash8) {
            mc_seen_remove(&node->seen, hash8);
        }
        mc_rptr_log_tx_fail(log_write, "qfull", 0u);
        return 0u;
    }

    slot->pkt = *pkt;
    if (hash8) {
        memcpy(slot->hash8, hash8, MC_MAX_HASH_SIZE);
    } else {
        memset(slot->hash8, 0, MC_MAX_HASH_SIZE);
    }
    slot->send_at_ms = now_ms + delay_ms;

    u32 wait_budget = MC_TXQ_CAD_MIN_WAIT_MS;
    if (node) {
        u32 est_air = mc_radio_airtime_ms(&node->radio, (u32)pkt->payload_len + 8u);
        u32 scaled = est_air << 2;
        if (scaled > wait_budget) wait_budget = scaled;
        if (wait_budget > MC_TXQ_CAD_MAX_WAIT_MS) wait_budget = MC_TXQ_CAD_MAX_WAIT_MS;
    }
    slot->deadline_ms = slot->send_at_ms + wait_budget;
    slot->flags       = flags;
    slot->cad_retries = 0u;
    slot->active      = 1u;
    q->count++;
    txq_sync_len(q);
    return 1u;
}

u32 mc_txq_enqueue_direct_ack(McTxQueue *q, NodeState *node, const Packet *pkt,
                              const u8 *hash8, u32 now_ms, u32 base_delay_ms,
                              u8 flags, void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || !pkt) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    const u8 *ack_pay = pkt->payload;
    u16 ack_len = pkt->payload_len;
    u32 delay = base_delay_ms;

    if (ptype == MC_PT_MULTIPART) {
        if (pkt->payload_len < 5u || (pkt->payload[0] & 0x0Fu) != MC_PT_ACK) {
            return 0u;
        }
        u32 remaining = (u32)(pkt->payload[0] >> 4);
        /* Upstream PR #3573: preserve direct.txdelay + (remaining + 1) * 300 ms */
        delay += (remaining + 1u) * 300u;
        ack_pay = pkt->payload + 1u;
        ack_len = (u16)(pkt->payload_len - 1u);
    } else if (ptype != MC_PT_ACK || pkt->payload_len < 4u) {
        return mc_txq_enqueue(q, node, pkt, hash8, now_ms, base_delay_ms, flags, log_write);
    }

    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    u32 pbytes = (hsz <= 3u) ? (hcnt * hsz) : 0u;
    if (pbytes > MC_MAX_PATH_SIZE) pbytes = 0u;

    mc_cli_prefs_ensure_init();
    u32 extra = g_cli_prefs.multi_acks;
    if (extra > 3u) extra = 3u;

    u32 queued = 0u;
    Packet tmp;
    while (extra > 0u) {
        if ((u32)ack_len + 1u <= MC_MAX_PACKET_PAYLOAD) {
            memset(&tmp, 0, PKT_OFF_PATH);
            tmp.header = (u8)((MC_PT_MULTIPART << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
            tmp.path_len = pkt->path_len;
            if (pbytes > 0u) memcpy(tmp.path, pkt->path, pbytes);
            tmp.payload[0] = (u8)((extra << 4) | MC_PT_ACK);
            memcpy(tmp.payload + 1u, ack_pay, ack_len);
            tmp.payload_len = (u16)(ack_len + 1u);
            if (mc_txq_enqueue(q, node, &tmp, NULL, now_ms, delay, flags, log_write) != 0u) {
                queued++;
            }
            /* Upstream PR #3573: 300 ms gap after each multi-ACK before final ACK */
            delay += 300u;
        }
        extra--;
    }

    memset(&tmp, 0, PKT_OFF_PATH);
    tmp.header = (u8)((MC_PT_ACK << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    tmp.path_len = pkt->path_len;
    if (pbytes > 0u) memcpy(tmp.path, pkt->path, pbytes);
    memcpy(tmp.payload, ack_pay, ack_len);
    tmp.payload_len = ack_len;
    if (mc_txq_enqueue(q, node, &tmp, hash8, now_ms, delay, flags, log_write) != 0u) {
        queued++;
    }
    return queued;
}

u32 mc_txq_poll(McTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                const McTxOps *ops) {
    if (!q || !node || !ops || !ops->radio_tx || q->count == 0u) return 0u;

    /* Select earliest ready active item */
    McTxItem *best = NULL;
    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        McTxItem *it = &q->items[i];
        if (!it->active) continue;
        if ((i32)(now_ms - it->send_at_ms) < 0) continue;
        if (!best || (i32)(it->send_at_ms - best->send_at_ms) < 0) {
            best = it;
        }
    }
    if (!best) return 0u;

    u8 raw[MC_MAX_TRANS_UNIT];
    i32 n = mc_packet_encode(&best->pkt, raw);
    if (n <= 0) {
        txq_drop_item(q, node, best, ops->log_write, "encode", 0u, 0u);
        return 0u;
    }
    u32 len = (u32)n;
    u32 air = mc_radio_airtime_ms(&node->radio, len);

    mc_cli_prefs_ensure_init();
    u32 do_duty = ((best->flags & MC_TXQ_FLAG_CHECK_DUTY) != 0u &&
                   ops->duty_allow != NULL && duty_st != NULL) ? 1u : 0u;
    u32 do_cad  = ((best->flags & MC_TXQ_FLAG_CHECK_CAD) != 0u &&
                   g_cli_prefs.cad_enabled != 0u && ops->radio_cad != NULL) ? 1u : 0u;
    u32 af = do_duty ? mc_rptr_get_af() : 0u;

    /* 1. Pre-check duty cycle without deducting airtime when CAD will run (#27) */
    if (do_duty && do_cad) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, 0u, af);
        if (wait_ms != 0u) {
            if ((i32)(now_ms + wait_ms - best->deadline_ms) <= 0) {
                best->send_at_ms = now_ms + wait_ms;
                mc_rptr_log_tx_skip(ops->log_write, "duty", wait_ms);
                return 0u;
            }
            txq_drop_item(q, node, best, ops->log_write, "duty", wait_ms, 1u);
            return 0u;
        }
    }

    /* 1b. Software LBT (upstream parity): defer while a packet is arriving or the
     *     channel is above int.thresh. Past the item deadline, fall through and TX
     *     (upstream fail-open after the max busy duration). */
    if (ops->radio_lbt_busy != NULL && ops->radio_lbt_busy() != 0u) {
        u32 backoff = 40u + ((u32)(best->cad_retries & 7u) * 30u);
        if (best->cad_retries < MC_TXQ_CAD_MAX_RETRIES &&
            (i32)(now_ms + backoff - best->deadline_ms) <= 0) {
            best->cad_retries++;
            best->send_at_ms = now_ms + backoff;
            mc_rptr_log_tx_skip(ops->log_write, "lbt_busy", backoff);
            return 0u;
        }
    }

    /* 2. CAD check gated by g_cli_prefs.cad_enabled (#8) with deferred retry (#10).
     *    Busy CAD returns early before duty deduction so no budget is spent (#27). */
    if (do_cad) {
        if (ops->radio_cad() != 0u) {
            u32 backoff = 40u + ((u32)(best->cad_retries & 7u) * 30u);
            if (best->cad_retries < MC_TXQ_CAD_MAX_RETRIES &&
                (i32)(now_ms + backoff - best->deadline_ms) <= 0) {
                best->cad_retries++;
                best->send_at_ms = now_ms + backoff;
                mc_rptr_log_tx_skip(ops->log_write, "cad_busy", backoff);
                return 0u;
            }
            txq_drop_item(q, node, best, ops->log_write, "cad", 0u, 0u);
            return 0u;
        }
    }

    /* 3. Consume duty-cycle budget using active CLI/prefs af setting (#4, #27) */
    if (do_duty) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, air, af);
        if (wait_ms != 0u) {
            if ((i32)(now_ms + wait_ms - best->deadline_ms) <= 0) {
                best->send_at_ms = now_ms + wait_ms;
                mc_rptr_log_tx_skip(ops->log_write, "duty", wait_ms);
                return 0u;
            }
            txq_drop_item(q, node, best, ops->log_write, "duty", wait_ms, 1u);
            return 0u;
        }
    }

    /* 4. Transmit over radio and account TX / FWD only on TX_DONE (#10) */
    if (ops->led_set && (node->flags & NODE_FLAG_LED_OFF) == 0u) ops->led_set(1u);
    u32 rc = ops->radio_tx(raw, len);
    if (ops->radio_set_rx) ops->radio_set_rx();
    if (ops->led_set) ops->led_set(0u);

    if (rc == 0u) {
        u32 is_fwd = ((best->flags & MC_TXQ_FLAG_FWD) != 0u) ? 1u : 0u;
        node->tx_count++;
        if (is_fwd) {
            mc_stats_note_fwd_done(node);
        }
        mc_stats_note_tx_packet(&best->pkt, air);
        mc_rptr_log_tx_ok(ops->log_write, &best->pkt, len, air, is_fwd);
        best->active = 0u;
        if (q->count > 0u) q->count--;
        txq_sync_len(q);
        return 1u;
    }

    txq_drop_item(q, node, best, ops->log_write, "radio", rc, 0u);
    return 0u;
}

/* ============================================================================
 * Companion TX Executor (Issues #19 & #20)
 * Enforces duty-cycle allow check and CAD before invoking radio_tx, and
 * increments node->tx_count + TX radio stats strictly when radio_tx returns 0.
 * Internal result: 0 = TX OK, 1 = duty wait, 2 = encode/radio error, 3 = CAD wait.
 * ============================================================================ */
static u32 comp_tx_attempt(NodeState *node, const Packet *pkt, u32 now_ms, void *duty_st,
                           u32 af, const McTxOps *ops, u32 *out_wait_ms) {
    if (out_wait_ms) *out_wait_ms = 0u;
    if (!node || !pkt || !ops || !ops->radio_tx) return 2u;

    /* CAD/duty cycle can defer a signed self-advert past a user's opt-out.
     * Drop it rather than editing signed bytes or suppressing forwarded contacts. */
    if (node->advert_loc_policy == ADVERT_LOC_NONE &&
        ((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK) == MC_PT_ADVERT &&
        pkt->payload_len > 100u && (pkt->payload[100] & MC_ADV_LATLON_MASK) &&
        memcmp(pkt->payload, node->pub_key, MC_PUB_KEY_SIZE) == 0) return 2u;

    u8 raw[MC_MAX_TRANS_UNIT];
    i32 n = mc_packet_encode(pkt, raw);
    if (n <= 0) {
        mc_stats_note_err_event();
        return 2u;
    }
    u32 len = (u32)n;
    u32 air = mc_radio_airtime_ms(&node->radio, len);

    mc_cli_prefs_ensure_init();
    u32 do_duty = (ops->duty_allow != NULL && duty_st != NULL) ? 1u : 0u;
    u32 do_cad  = (ops->radio_cad != NULL && g_cli_prefs.cad_enabled != 0u) ? 1u : 0u;

    /* 1. Pre-check duty cycle without consuming airtime when CAD will run (#27) */
    if (do_duty && do_cad) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, 0u, af);
        if (wait_ms != 0u) {
            if (out_wait_ms) *out_wait_ms = wait_ms;
            return 1u;
        }
    }

    /* 1b. Software LBT: defer while a packet is being received / channel hot. */
    if (ops->radio_lbt_busy != NULL && ops->radio_lbt_busy() != 0u) {
        if (out_wait_ms) *out_wait_ms = MC_COMP_CAD_BACKOFF_MS;
        return COMP_TX_WAIT_CAD;
    }

    /* CAD cannot distinguish activity from a failed/incomplete scan. Neither
     * admits a transmission or consumes airtime. */
    if (do_cad && ops->radio_cad() != 0u) {
        if (out_wait_ms) *out_wait_ms = MC_COMP_CAD_BACKOFF_MS;
        return COMP_TX_WAIT_CAD;
    }

    /* 3. Consume airtime budget only once ready to transmit (#27) */
    if (do_duty) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, air, af);
        if (wait_ms != 0u) {
            if (out_wait_ms) *out_wait_ms = wait_ms;
            return 1u;
        }
    }

    if (ops->led_set && (node->flags & NODE_FLAG_LED_OFF) == 0u) ops->led_set(1u);
    u32 rc = ops->radio_tx(raw, len);
    if (ops->radio_set_rx) ops->radio_set_rx();
    if (ops->led_set) ops->led_set(0u);

    if (rc == 0u) {
        node->tx_count++;
        mc_stats_note_tx_packet(pkt, air);
        return 0u;
    }

    mc_stats_note_err_event();
    return 2u;
}

u32 mc_comp_tx_exec(NodeState *node, const Packet *pkt, u32 now_ms, void *duty_st,
                    u32 af, const McTxOps *ops, u32 *out_wait_ms) {
    u32 st = comp_tx_attempt(node, pkt, now_ms, duty_st, af, ops, out_wait_ms);
    return st == COMP_TX_WAIT_CAD ? 1u : st;
}

/* ============================================================================
 * Companion TX FIFO Queue (Issues #26, #29 & #33)
 * Preserves deferred packets while accepting new commands, feeds active CLI
 * dutycycle/af setting (mc_rptr_get_af()) into mc_comp_tx_exec(), estimates
 * queued + duty-cycle wait time for RESP_CODE_SENT ACK timeout, and refreshes
 * ACK table sent_ms when the packet actually hits the air.
 * ============================================================================ */
static u32 comp_txq_pkt_wire_len(const Packet *pkt) {
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    u32 has_tc = (route == MC_ROUTE_TRANSPORT_FLOOD || route == MC_ROUTE_TRANSPORT_DIRECT) ? 4u : 0u;
    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    return 2u + has_tc + (hcnt * hsz) + (u32)pkt->payload_len;
}

void mc_comp_txq_init(McCompTxQueue *q) {
    if (!q) return;
    memset(q, 0, sizeof(*q));
}

void mc_comp_txq_bind_duty(McCompTxQueue *q, void *duty_st) {
    if (!q) return;
    q->duty_st = duty_st;
}

u32 mc_comp_txq_est_wait_ms(const McCompTxQueue *q, const NodeState *node, u32 now_ms) {
    if (!q || !node) return 0u;
    u32 sim_now = now_ms;
    u32 af = mc_rptr_get_af();

    u32 (*duty_fn)(void *, u32, u32, u32) =
        (u32 (*)(void *, u32, u32, u32))mc_weak_ptr((void *)mc_dutycycle_allow);
    u32 sim_duty[4];
    u32 has_duty = (q->duty_st != NULL && duty_fn != NULL) ? 1u : 0u;
    if (has_duty) {
        memcpy(sim_duty, q->duty_st, sizeof(sim_duty));
    }

    mc_cli_prefs_ensure_init();
    u32 head_rem = 0u;
    u32 cad_congested = 0u;
    if (q->count > 0u) {
        if (q->duty_retries || q->cad_pending) {
            i32 rem = (i32)(q->retry_at_ms - sim_now);
            if (rem > 0) {
                head_rem = (u32)rem;
                sim_now += head_rem;
            }
        }
        if (q->cad_pending && g_cli_prefs.cad_enabled != 0u) {
            cad_congested = 1u;
            u32 elapsed = now_ms - q->cad_since_ms;
            u32 cad_rem = elapsed < MC_COMP_CAD_WINDOW_MS ? MC_COMP_CAD_WINDOW_MS - elapsed : 0u;
            if (cad_rem > head_rem) sim_now += cad_rem - head_rem;
        }
        for (u32 i = 0u; i < (u32)q->count; i++) {
            u32 s = (q->head + i) & (MC_COMP_TXQ_CAP - 1u);
            if (q->send_at_ms[s] != 0u && (i32)(q->send_at_ms[s] - sim_now) > 0) {
                continue;
            }
            const Packet *p = &q->items[s];
            u32 air = mc_radio_airtime_ms(&node->radio, comp_txq_pkt_wire_len(p));
            if (has_duty) {
                u32 dw = duty_fn(sim_duty, sim_now, 0u, af);
                if (dw > 0u) sim_now += dw;
                (void)duty_fn(sim_duty, sim_now, air, af);
            }
            if (i > 0u && cad_congested != 0u) {
                sim_now += MC_COMP_CAD_WINDOW_MS;
            }
            sim_now += air;
        }
    }

    if (has_duty) {
        u32 dw = duty_fn(sim_duty, sim_now, 0u, af);
        if (dw > 0u) sim_now += dw;
    }

    return sim_now - now_ms;
}

static u32 comp_txq_push_ex(McCompTxQueue *q, const Packet *pkt, u32 ack_crc, u32 send_at_ms) {
    if (!q || !pkt) return 0u;
    if (q->count >= MC_COMP_TXQ_CAP) {
        mc_stats_note_err_event();
        return 0u;
    }
    q->items[q->tail] = *pkt;
    q->ack_crc[q->tail] = ack_crc;
    q->send_at_ms[q->tail] = send_at_ms;
    q->tail = (u8)((q->tail + 1u) & (MC_COMP_TXQ_CAP - 1u));
    q->count++;
    return 1u;
}

u32 mc_comp_txq_push(McCompTxQueue *q, const Packet *pkt) {
    return comp_txq_push_ex(q, pkt, 0u, 0u);
}

u32 mc_comp_txq_push_delayed(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms) {
    u32 at = 0u;
    if (delay_ms != 0u) {
        at = now_ms + delay_ms;
        if (at == 0u) at = 1u; /* 0 means immediate */
    }
    return comp_txq_push_ex(q, pkt, 0u, at);
}

u32 mc_comp_txq_push_ack(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms, u8 multi_acks) {
    if (!q || !pkt) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    u32 d = delay_ms;
    u32 queued = 0u;

    if (multi_acks != 0u && ptype == MC_PT_ACK &&
        (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) &&
        pkt->payload_len >= 4u && (u32)pkt->payload_len + 1u <= MC_MAX_PACKET_PAYLOAD) {
        Packet a1;
        memset(&a1, 0, PKT_OFF_PATH);
        a1.header = (u8)((MC_PT_MULTIPART << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
        a1.path_len = pkt->path_len;
        u32 hcnt = a1.path_len & MC_PATH_HASH_COUNT_MASK;
        u32 hsz  = ((u32)(a1.path_len >> 6) & 3u) + 1u;
        u32 pbytes = (hsz <= 3u) ? (hcnt * hsz) : 0u;
        if (pbytes > 0u && pbytes <= MC_MAX_PATH_SIZE) {
            memcpy(a1.path, pkt->path, pbytes);
        }
        a1.payload[0] = (u8)((1u << 4) | MC_PT_ACK);
        memcpy(a1.payload + 1u, pkt->payload, pkt->payload_len);
        a1.payload_len = (u16)(pkt->payload_len + 1u);
        if (mc_comp_txq_push_delayed(q, &a1, now_ms, d) != 0u) {
            queued++;
        }
        d += 300u; /* Upstream BaseChatMesh::sendAckTo + PR #3573: 300 ms gap */
    }
    if (mc_comp_txq_push_delayed(q, pkt, now_ms, d) != 0u) {
        queued++;
    }
    return queued;
}

u32 mc_comp_txq_capture_pending(McCompTxQueue *q, NodeState *node, const Packet *staged_pkt) {
    if (!q || !node || !staged_pkt) return 0u;
    if ((node->flags & NODE_FLAG_TX_PENDING) == 0u) return 0u;
    node->flags = (u16)(node->flags & (u16)~NODE_FLAG_TX_PENDING);
    u32 ack = q->staged_ack;
    q->staged_ack = 0u;
    return comp_txq_push_ex(q, staged_pkt, ack, 0u);
}

u32 mc_comp_txq_poll(McCompTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                     const McTxOps *ops, const Packet *staged_pkt) {
    if (!q || !node) return 0u;
    if (duty_st) q->duty_st = duty_st;
    if (staged_pkt) {
        (void)mc_comp_txq_capture_pending(q, node, staged_pkt);
    }
    if (!ops || !ops->radio_tx || q->count == 0u) return 0u;
    if ((q->duty_retries || q->cad_pending) && (i32)(now_ms - q->retry_at_ms) < 0) {
        return 0u;
    }

    u32 ready_rel = q->count;
    for (u32 i = 0u; i < (u32)q->count; i++) {
        u32 s = (q->head + i) & (MC_COMP_TXQ_CAP - 1u);
        if (q->send_at_ms[s] == 0u || (i32)(now_ms - q->send_at_ms[s]) >= 0) {
            ready_rel = i;
            break;
        }
    }
    if (ready_rel >= (u32)q->count) {
        return 0u;
    }

    u32 slot = (q->head + ready_rel) & (MC_COMP_TXQ_CAP - 1u);
    u32 wait_ms = 0u;
    u32 af = mc_rptr_get_af();
    u32 st = comp_tx_attempt(node, &q->items[slot], now_ms, duty_st, af, ops, &wait_ms);
    if (st == COMP_TX_WAIT_CAD) {
        if (!q->cad_pending) {
            q->cad_pending = 1u;
            q->cad_since_ms = now_ms;
        }
        if (now_ms - q->cad_since_ms < MC_COMP_CAD_WINDOW_MS) {
            q->retry_at_ms = now_ms + wait_ms;
            return 0u;
        }
        /* Still non-clear at the deadline: expire, never retry without CAD. */
        st = 1u;
    } else if (st == 1u && q->duty_retries < MC_COMP_DUTY_RETRIES) {
        q->duty_retries++;
        q->retry_at_ms = now_ms + wait_ms;
        return 0u;
    }
    if (st == 0u) {
        u32 ack = q->ack_crc[slot];
        if (ack != 0u) {
            u32 (*touch_fn)(void *, u32, u32) =
                (u32 (*)(void *, u32, u32))mc_weak_ptr((void *)mc_ack_table_touch);
            if (touch_fn) (void)touch_fn(0, ack, now_ms);
        }
    } else if (st == 1u) {
        mc_stats_note_err_event();
    }

    if (ready_rel == 0u) {
        q->ack_crc[slot] = 0u;
        q->send_at_ms[slot] = 0u;
        q->head = (u8)((q->head + 1u) & (MC_COMP_TXQ_CAP - 1u));
    } else {
        for (u32 i = ready_rel; i + 1u < (u32)q->count; i++) {
            u32 dst = (q->head + i) & (MC_COMP_TXQ_CAP - 1u);
            u32 src = (q->head + i + 1u) & (MC_COMP_TXQ_CAP - 1u);
            q->items[dst]      = q->items[src];
            q->ack_crc[dst]    = q->ack_crc[src];
            q->send_at_ms[dst] = q->send_at_ms[src];
        }
        q->tail = (u8)((q->tail - 1u) & (MC_COMP_TXQ_CAP - 1u));
        q->ack_crc[q->tail] = 0u;
        q->send_at_ms[q->tail] = 0u;
    }
    q->count--;
    q->duty_retries = 0u;
    q->cad_pending = 0u;
    return (st == 0u) ? 1u : 0u;
}
