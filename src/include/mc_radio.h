/* ============================================================================
 * MeshCore Shared Freestanding C — LoRa Radio Driver Declarations
 * ============================================================================ */
#ifndef MC_RADIO_H
#define MC_RADIO_H

#include "mc_core.h"

/* HAL callbacks implemented per MCU in arch/<isa>/hal/ (or tests/mock_hal.c) */
extern void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len);
extern void hal_radio_reset(u32 level);
extern u32  hal_radio_busy(void);
extern void hal_radio_fem_mode(u32 mode);
extern void hal_delay_ms(u32 ms);

/* SX1262 Driver (ARM nRF52840 & Xtensa ESP32-S3) */
u32  sx1262_init(const RadioParams *cfg);
u32  sx1262_set_rx(void);
u32  sx1262_tx(const u8 *buf, u32 len);
u32  sx1262_tx_cr(const u8 *buf, u32 len, u8 cr);
i32  sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
u32  sx1262_cad(void);
u32  sx1262_cad_timeout_ms(const RadioParams *cfg);
i32  sx1262_get_rssi_inst(void);
u32  sx1262_is_receiving(u32 now_ms);
u32  sx1262_channel_active(i16 noise_floor_dbm);
void sx1262_agc_reset(void);
u32  sx1262_sleep(void);

/* LR2021 Driver (RV32 ESP32-C6) */
u32  lr2021_init(const RadioParams *cfg);
u32  lr2021_set_rx(void);
u32  lr2021_tx(const u8 *buf, u32 len);
u32  lr2021_tx_cr(const u8 *buf, u32 len, u8 cr);
i32  lr2021_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
u32  lr2021_cad(void);
u32  lr2021_cad_timeout_ms(const RadioParams *cfg);
i32  lr2021_get_rssi_inst(void);
u32  lr2021_is_receiving(u32 now_ms);
u32  lr2021_channel_active(i16 noise_floor_dbm);
void lr2021_agc_reset(void);
u32  lr2021_sleep(void);

/* Uniform Link-Time Radio Facade (0 B overhead; selects chip per target arch) */
#if defined(ARCH_RV32)
#define MC_RADIO_IS_LR2021      1
#define mc_radio_init           lr2021_init
#define mc_radio_set_rx         lr2021_set_rx
#define mc_radio_tx             lr2021_tx
#define mc_radio_tx_cr          lr2021_tx_cr
#define mc_radio_poll_rx        lr2021_poll_rx
#define mc_radio_cad            lr2021_cad
#define mc_radio_cad_timeout_ms lr2021_cad_timeout_ms
#define mc_radio_get_rssi_inst  lr2021_get_rssi_inst
#define mc_radio_is_receiving   lr2021_is_receiving
#define mc_radio_channel_active lr2021_channel_active
#define mc_radio_agc_reset      lr2021_agc_reset
#define mc_radio_sleep          lr2021_sleep
#else
#define MC_RADIO_IS_LR2021      0
#define mc_radio_init           sx1262_init
#define mc_radio_set_rx         sx1262_set_rx
#define mc_radio_tx             sx1262_tx
#define mc_radio_tx_cr          sx1262_tx_cr
#define mc_radio_poll_rx        sx1262_poll_rx
#define mc_radio_cad            sx1262_cad
#define mc_radio_cad_timeout_ms sx1262_cad_timeout_ms
#define mc_radio_get_rssi_inst  sx1262_get_rssi_inst
#define mc_radio_is_receiving   sx1262_is_receiving
#define mc_radio_channel_active sx1262_channel_active
#define mc_radio_agc_reset      sx1262_agc_reset
#define mc_radio_sleep          sx1262_sleep
#endif

#endif /* MC_RADIO_H */
