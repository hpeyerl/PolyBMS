#pragma once
// =============================================================================
// pool_config.h - module-pool capacity.
//
// BMS_MAX_MODULES is the number of module slots the pool can hold across ALL
// sources. It is a pure allocation bound the implementor sets
// (-DBMS_MAX_MODULES=N); the core imposes no per-bus / per-module geometry
// policy. Slots are allocated dynamically by (sourceId, localIndex), so a pack
// may mix buses and module shapes freely up to this count.
// =============================================================================
#ifndef BMS_MAX_MODULES
#define BMS_MAX_MODULES 16
#endif

// Distinct acquisition sources the pool can label (sourceId -> UI/log label).
// A source is one transport+protocol instance: a CAN bus, a UART daisy-chain, etc.
#ifndef BMS_MAX_SOURCES
#define BMS_MAX_SOURCES 8
#endif
