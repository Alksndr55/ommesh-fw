/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Native 2.4 GHz BLE 5.0 HAL
 *
 * 100% pure assembly (ZERO Espressif .a blobs, ZERO C/C++/Rust).
 * Drives the ESP32-S3 silicon Mask ROM BLE 5.0 Link Layer (0x40002a78..5244)
 * and bridges HCI/L2CAP directly to our pure-ASM ATT/NUS + SMP LESC stack
 * (arch/xtensa/ble/att.S + smp.S).
 *
 * Modular split under arch/xtensa/hal/ble/:
 *   ble_s3_rom_tbl.inc  — Mask ROM function pointer tables (.rodata)
 *   ble_s3_bb.inc       — BT power/clocks, BT_BB v2, RW RF v9, EM MMU, INTC
 *   ble_s3_rom_init.inc — Cooperative OSI shim, ROM init & LLD/HCI wrappers
 *   ble_s3_hci.inc      — HCI/L2CAP <-> mc_ble_* bridge & public hal_ble_* API
 * ============================================================================ */

#include "ble_consts.inc"

    .weak g_s3_wifi_up
    .weak g_s3_wifi_ch
    .weak hal_wifi_rf_wake
    .weak mc_wifi_rt_wake_now
    .weak s3_set_chan_freq_sw_start

#include "ble/ble_s3_rom_tbl.inc"
#include "ble/ble_s3_bb.inc"
#include "ble/ble_s3_rf_freq.inc"
#include "ble/ble_s3_rom_init.inc"
#include "ble/ble_s3_hci.inc"
