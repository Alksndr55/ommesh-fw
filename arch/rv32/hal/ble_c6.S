/* ============================================================================
 * MeshCore Pure Assembly (RISC-V RV32IMAC) — ESP32-C6 Native 2.4 GHz BLE 5.3 HAL
 *
 * 100% pure assembly (ZERO Espressif .a blobs, ZERO C/C++/Rust).
 * Drives the ESP32-C6 silicon BLE 5.3 hardware MAC (0x600A1000), BT_BB v2
 * (0x600A2000), Coex PTI v2 (0x600A0018), BLE_TIMER (0x600AE000), and
 * Mask ROM 2.4 GHz PHY (0x40001xxx) directly, bridging L2CAP to our pure-ASM
 * ATT/NUS + SMP LESC host stack (arch/rv32/ble/att.S + smp.S).
 *
 * Modular split under arch/rv32/hal/ble/:
 *   ble_c6_bb.inc   — Clocks, shared PHY + BT PHY, 85-ch RFPLL LUT, BT_BB, MAC
 *   ble_c6_ll.inc   — Pure-ASM BLE Peripheral Link Layer (ADV, CONN, CSA#1, LLCP, CCM)
 *   ble_c6_host.inc — L2CAP <-> mc_ble_* bridge & public hal_ble_* API
 * ============================================================================ */

#include "ble_consts.inc"

#include "ble/ble_c6_bb.inc"
#include "ble/ble_c6_ll.inc"
#include "ble/ble_c6_host.inc"
