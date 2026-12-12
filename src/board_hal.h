#pragma once
// =============================================================================
// board_hal.h - board-specific hardware bring-up and status indicator.
//
// Keeps all board specifics (power enables, contactor/interlock GPIOs, status
// LED, transceiver enables) out of the app. One definition per board in
// board_hal.cpp, gated by -DBOARD_*. Boards with none of this get no-ops.
// CAN pins/transports come from board_config.h kBuses[], not here.
// =============================================================================

enum class BoardStatus {
    Booting,        // powered, not yet running
    NoModules,      // running, no CSC modules seen
    Ok,             // running normally
    BalanceInhibit, // running, balancing inhibited
    Fault           // fault latched
};

// Power rails, transceiver enables, contactor/interlock GPIOs, status LED.
void boardInit();

// Drive the board status indicator (LED). No-op on boards without one.
void boardSetStatus(BoardStatus status);
