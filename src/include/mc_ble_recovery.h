#ifndef MC_BLE_RECOVERY_H
#define MC_BLE_RECOVERY_H

#define MC_BLE_RECOVERY_NONE    0u
#define MC_BLE_RECOVERY_REARM   1u
#define MC_BLE_RECOVERY_RESTART 2u

typedef struct {
    u32 irq;
    u32 hci;
    u32 last_sample_ms;
    u32 last_progress_ms;
    u32 last_irq_ms;
    u32 supervision_ms; /* 0 if no validated LE connection parameters */
    u32 soft_ms;
    u32 soft_irq;
    u32 hard_ms[3]; /* newest first, valid entries counted by recent */
    u32 epoch;
    u32 restart_epoch;
    u8  sampled;
    u8  saw_progress;
    u8  connected;
    u8  after_soft;
    u8  recent;
    u8  ready_samples;
    u8  live_samples;
    u8  defer_actions; /* A partial USB command must not erase the radio history. */
} McBleRecovery;

/* A silent app can have a healthy link. Only consider interrupt cadence
 * when HCI is quiet. Two consecutive samples with IRQ activity within
 * half a supervision interval (+ sampling slack) indicate a live radio.
 * A few isolated interrupts every ~25 s cannot renew a stale link. */
static inline u32 mc_ble_stall_limit(u32 ms) {
    if (ms < 100u || ms > 32000u) return 40000u;
    return ms < 6000u ? 8000u : ms + 2000u;
}

static inline u32 mc_ble_recovery_tick(McBleRecovery *s, u32 now, u32 irq,
                                       u32 hci, u32 enabled, u32 connected, u32 advertising,
                                       u32 pending, u32 epoch, u32 ready) {
    if (!enabled) {
        /* Pause observation safely through flash/OTA; remember that this
         * controller was live, so a stall inside the guard is recoverable. */
        s->sampled = 0u;
        s->after_soft = 0u;
        return MC_BLE_RECOVERY_NONE;
    }
    u32 gap = now - s->last_sample_ms;
    s->last_sample_ms = now;
    while (s->recent && (u32)(now - s->hard_ms[s->recent - 1u]) >= 120000u)
        --s->recent;
    u32 irq_progress = s->irq != irq;
    u32 hr = s->hci != hci;
    u32 rebaseline = !s->sampled || gap > 5000u || s->connected != connected || s->epoch != epoch;
    s->epoch = epoch;
    if (rebaseline || !connected || !ready) s->ready_samples = 0u;
    if (connected) {
        u32 timeout = s->supervision_ms;
        if (timeout < 100u || timeout > 32000u) timeout = 32000u;
        u32 cadence = (u32)(now - s->last_irq_ms) <= timeout / 2u + 1500u;
        if (rebaseline || irq_progress || hr) s->last_irq_ms = now;
        /* Consume the IRQ counter even if this burst is isolated. The
         * next sample must observe genuinely new activity. */
        if (irq_progress && !cadence && !hr && !rebaseline) {
            s->irq = irq;
            irq_progress = 0u;
        }
    }
    if (rebaseline || irq_progress || (connected && hr)) {
        if (s->sampled && irq_progress) s->saw_progress = 1u;
        if (!rebaseline && irq_progress && s->live_samples < 16u) ++s->live_samples;
        if (!rebaseline && connected && ready && irq_progress && s->ready_samples < 16u)
            ++s->ready_samples;
        s->sampled = 1u;
        s->connected = (u8)connected;
        s->irq = irq;
        s->hci = hci;
        s->last_progress_ms = now;
        if (rebaseline || connected || !s->after_soft || (u32)(irq - s->soft_irq) >= 2u) {
            s->after_soft = 0u;
            return MC_BLE_RECOVERY_NONE;
        }
        /* Ignore an isolated post-rearm IRQ: it does not prove that RF
         * advertising resumed. The escalation timer still runs. */
    }
    if (s->defer_actions) return MC_BLE_RECOVERY_NONE;
    if (s->recent) {
        /* Retain the two-restart budget for advertising and incomplete links.
         * A newly authenticated, subscribed link with sustained IRQ activity
         * may recover once more. Never exceed three restarts in 120 seconds. */
        if (s->live_samples < 16u || (u32)(now - s->hard_ms[0]) < 30000u ||
            s->recent >= 3u || (s->recent == 2u &&
                (!connected || !ready || s->ready_samples < 16u || epoch == s->restart_epoch)))
            return MC_BLE_RECOVERY_NONE;
    }

    u32 silence = now - s->last_progress_ms;
    if (connected) {
        if (silence < mc_ble_stall_limit(s->supervision_ms))
            return MC_BLE_RECOVERY_NONE;
    } else if (s->after_soft) {
        /* Follow through even if a failed rearm left advertising down.
           pending==3 is the idle 30 s cooldown, not an active attempt. */
        if ((u32)(now - s->soft_ms) < 10000u || (pending && pending != 3u))
            return MC_BLE_RECOVERY_NONE;
    } else if (!advertising && pending == 3u) {
        /* Advertising backoff exhausted into 30 s cooldown (S3_ADV_COOLDOWN)
           after disconnect/0x3E. Once silent for >= 8 s, escalate directly to
           hard controller restart instead of deadlocking. */
        if (!s->saw_progress || silence < 8000u)
            return MC_BLE_RECOVERY_NONE;
    } else {
        if (!s->saw_progress || silence < 8000u || !advertising || pending)
            return MC_BLE_RECOVERY_NONE;
        s->soft_ms = now;
        s->soft_irq = irq;
        s->after_soft = 1u;
        return MC_BLE_RECOVERY_REARM;
    }
    s->hard_ms[2] = s->hard_ms[1];
    s->hard_ms[1] = s->hard_ms[0];
    s->hard_ms[0] = now;
    ++s->recent;
    s->restart_epoch = epoch;
    s->live_samples = 0u;
    s->ready_samples = 0u;
    s->last_progress_ms = now;
    s->sampled = 0u;
    s->saw_progress = 0u;
    s->after_soft = 0u;
    return MC_BLE_RECOVERY_RESTART;
}
#endif
