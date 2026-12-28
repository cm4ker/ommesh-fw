/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 Stage-1 BLE Transport Stub
 * Exports the 10 uniform hal_ble_* symbols from src/include/mc_hal.h as safe
 * no-ops (Stage 1: LoRa + Serial + Display + IP5306 + Sensors + OTA; zero-blob
 * ESP32 BLE 4.2 ROM bringup will replace this file in Stage 2).
 * ============================================================================ */

    .section .text.hal_ble_start, "ax", @progbits
    .align 4
    .global hal_ble_start
    .type hal_ble_start, @function
hal_ble_start:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_start, .-hal_ble_start

    .section .text.hal_ble_stop, "ax", @progbits
    .align 4
    .global hal_ble_stop
    .type hal_ble_stop, @function
hal_ble_stop:
    entry   sp, 16
    retw.n
    .size hal_ble_stop, .-hal_ble_stop

    .section .text.hal_ble_poll, "ax", @progbits
    .align 4
    .global hal_ble_poll
    .type hal_ble_poll, @function
hal_ble_poll:
    entry   sp, 16
    retw.n
    .size hal_ble_poll, .-hal_ble_poll

    .section .text.hal_ble_recv_frame, "ax", @progbits
    .align 4
    .global hal_ble_recv_frame
    .type hal_ble_recv_frame, @function
hal_ble_recv_frame:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_recv_frame, .-hal_ble_recv_frame

    .section .text.hal_ble_send_frame, "ax", @progbits
    .align 4
    .global hal_ble_send_frame
    .type hal_ble_send_frame, @function
hal_ble_send_frame:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_send_frame, .-hal_ble_send_frame

    .section .text.hal_ble_tx_has_room, "ax", @progbits
    .align 4
    .global hal_ble_tx_has_room
    .type hal_ble_tx_has_room, @function
hal_ble_tx_has_room:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_tx_has_room, .-hal_ble_tx_has_room

    .section .text.hal_ble_is_connected, "ax", @progbits
    .align 4
    .global hal_ble_is_connected
    .type hal_ble_is_connected, @function
hal_ble_is_connected:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_is_connected, .-hal_ble_is_connected

    .section .text.hal_ble_set_pin, "ax", @progbits
    .align 4
    .global hal_ble_set_pin
    .type hal_ble_set_pin, @function
hal_ble_set_pin:
    entry   sp, 16
    retw.n
    .size hal_ble_set_pin, .-hal_ble_set_pin

    .section .text.hal_ble_update_name, "ax", @progbits
    .align 4
    .global hal_ble_update_name
    .type hal_ble_update_name, @function
hal_ble_update_name:
    entry   sp, 16
    retw.n
    .size hal_ble_update_name, .-hal_ble_update_name

    .section .text.hal_ble_take_bonds_dirty, "ax", @progbits
    .align 4
    .global hal_ble_take_bonds_dirty
    .type hal_ble_take_bonds_dirty, @function
hal_ble_take_bonds_dirty:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_ble_take_bonds_dirty, .-hal_ble_take_bonds_dirty
