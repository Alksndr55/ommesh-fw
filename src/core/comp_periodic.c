/* Opt-in Companion self adverts. Both clocks are monotonic, not the signed
 * wall-clock timestamp. The longest period (168 h) fits in a u32 ms delta. */
#include "mc_comp.h"

#define RETRY_MS 5000u

void mc_companion_periodic_advert_poll(NodeState *node, u32 now, Packet *pkt, u32 inhibit) {
    static u32 local_start, flood_start, attempted;
    static u8 due, retry;
    CliPrefs *p = &g_cli_prefs;
    if (p->comp_advert_rearm) {
        u8 changed = p->comp_advert_rearm;
        mc_comp_txq_cancel_periodic(&g_comp_txq, changed);
        if (changed & MC_COMP_ADV_LOCAL) local_start = now;
        if (changed & MC_COMP_ADV_FLOOD) flood_start = now;
        due &= (u8)~changed;
        p->comp_advert_rearm = 0u;
    }
    if (!p->comp_local_2m && !p->comp_flood_h) {
        due = retry = 0u;
        return;
    }
    if (p->comp_local_2m && now - local_start >= (u32)p->comp_local_2m * 120000u)
        due |= MC_COMP_ADV_LOCAL;
    if (p->comp_flood_h && now - flood_start >= (u32)p->comp_flood_h * 3600000u)
        due |= MC_COMP_ADV_FLOOD;

    if (!due || (retry && now - attempted < RETRY_MS)) return;
    attempted = now;
    retry = 1u;
    /* Background, never pre-empt manual/user traffic or fill a busy queue.
     * Stagger coincident timers: signed adverts in the same RTC second can
     * have the same MeshCore packet hash, even on different route types. */
    if (inhibit || g_comp_txq.count ||
        (node->flags & (NODE_FLAG_TX_PENDING | NODE_FLAG_ADVERT | NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF)))
        return;

    u8 kind = (due & MC_COMP_ADV_FLOOD) ? MC_COMP_ADV_FLOOD : MC_COMP_ADV_LOCAL;
    if (!cmp_build_self_advert(node, pkt, kind == MC_COMP_ADV_FLOOD, 1u)) {
        /* An unusable flood scope must not starve a separately due local advert. */
        if (kind != MC_COMP_ADV_FLOOD || !(due & MC_COMP_ADV_LOCAL) ||
            !cmp_build_self_advert(node, pkt, 0u, 1u)) return;
        kind = MC_COMP_ADV_LOCAL;
    }
    if (!mc_comp_txq_push(&g_comp_txq, pkt)) return;
    g_comp_txq.periodic_head = kind;
    cmp_mark_own_pkt(node, pkt);

    /* From admission, not RF completion or missed deadlines: no catch-up burst,
     * no replay of a frame already owned by the normal duty/CAD executor. */
    if (kind == MC_COMP_ADV_FLOOD) flood_start = now;
    else local_start = now;
    due &= (u8)~kind;
}
