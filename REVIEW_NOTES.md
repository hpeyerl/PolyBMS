# PolyBMS review notes

Running list from the pre-commit visual review of the Phase 2 refactor
(BMSModuleManager -> PackManager in lib/bms-core + CanI3Source). All work below
is uncommitted.

## Segregation check (2026-11-23)

Context: src/bms_config.h looked un-segregated (BMW i3 + T-CAN485 content).
Verdict: src/bms_config.h is the APP layer and is allowed to hold i3/board
specifics. lib/bms-core was verified clean - no BMW_I3 / MODULE_GINDEX /
EEPROMSettings / bms_config.h references leak into the core. The smell was three
concrete leftovers, now fixed:

- [FIXED] Dead macro `MODULE_GINDEX(bus,addr) = bus*8+addr` in bms_config.h.
  Pre-dynamic-pool global-index scheme; referenced nowhere after the refactor.
  Deleted it and the stale "flat global index" comment block.

- [FIXED] `MAX_MODULES_TOTAL = MAX_CAN_BUSES * BMW_I3_MAX_MODS` was an i3-geometry
  product used as the iteration bound in SdoServer (x4), WiFiManager, and
  SerialConsole, all calling `bms.getModule(g)`. After the refactor `g` is a
  compacted pool handle, not a global index. Worked for single-bus i3 (bound 8 <=
  pool cap 16, and getModule() clamps out-of-range to the sentinel) but would
  silently truncate any pack with more discovered modules than the product - the
  exact layering violation the refactor set out to remove. Replaced all six loop
  bounds with the new `PackManager::getPoolCount()` (returns allocCount).
  Removed the `MAX_MODULES_TOTAL` define.

- [FIXED] `SDO_BUF_MAX` (SdoServer.h) was sized off `MAX_MODULES_TOTAL`; the SDO
  upload buffer capacity was tied to i3 geometry. Re-sized to
  `2 * BMS_MAX_MODULES * BMS_MAX_CELLS` (the pool's real capacity).

- [FIXED] bms_config.h top-of-file comment still said "BMW i3 CSC BMS on LilyGo
  T-CAN485". Rewritten to describe the app layer and both default boards.

New API: `PackManager::getPoolCount()` - allocated-slot count, the correct
iteration bound for getModule(). Distinct from `getNumModules()`, which returns
the ALIVE count from the last recompute pass and must NOT be used as a loop bound
(a stale low slot would truncate the scan).

## board_config.h / board_hal.cpp review (2026-11-23)

board_config.h is hand-maintained (NOT generated). platformio.ini selects the
board via per-env `-DBOARD_*` and sets `-DMAX_CAN_BUSES=N`. The `#if defined(...)`
blocks pick the compiled kBuses[] table. Not legacy - current design.

- [AGREED, not yet applied] Factory-default CSC variant. `defaultVariant` only
  SEEDS busVariant[] on factory reset (runtime-overridable via serial/wifi).
  Currently inconsistent (T-CAN485 via DEFAULT_CSC_VARIANT; both T-2CAN blocks
  hard-code CSC_VARIANT_BMWI3) AND seeds the vehicle bus (bus 0 on T-2CAN) as a
  CSC bus, contradicting the file's own topology comment. DECISION: make every
  board's defaultVariant = CSC_VARIANT_NONE - fail-safe, a human must configure
  CSC buses intentionally. Consequence: a fresh flash / factory reset does no CSC
  polling on any bus until configured. Resolves inconsistency + vehicle-bus seed
  together.

- [TODO, not yet applied] static_assert message in board_config.h says "raise
  MAX_CAN_BUSES in bms_config.h"; it is now set per-env via -DMAX_CAN_BUSES in
  platformio.ini (bms_config.h only holds the #ifndef fallback). Fix wording.
  The assert itself is correct and must stay - it guards the real
  [MAX_CAN_BUSES] staging arrays in CANManager.h (i3data/i3acc, per-bus backends,
  RX tasks, counters) that kBuses[] indexes into.

- [TODO, deferred to S3 hardware] board_hal.cpp implements boardInit() and
  boardSetStatus() only under `#if defined(BOARD_TCAN485)`; on T-2CAN / T-2CAN-FD
  both are no-ops (peripherals board-gated out during S3 bring-up). S3 boards get
  no status LED and no contactor/interlock GPIO init yet. Fill in when the S3
  board peripherals are finalized. Not a defect - a deliberate stub.

## Design note: lib/boards + UI layering (2026-11-23)

Context: should BOARD_* #ifdefs become a lib/boards dir, and do we also want
lib/wifi or lib/ui/{display,wifi}? Goal: group what has >=2 concrete cases;
resist abstracting what has 1.

Current state (verified): lib/ holds only bms-core (can, model, pool, slaves,
source). WiFiManager, SerialConsole, SdoServer are flat in src/. No display /
LVGL / touch code in this repo yet (it is in the unmerged M5Dial-BMS repo).
BOARD_* identity gating is in only 2 files (board_config.h, board_hal.cpp) +
pin_config.h being implicitly T-CAN485-shaped. The 7-file spread is the SEPARATE
MAX_CAN_BUSES>1 capability gate (array sizing + MCP-driver compilation), which a
boards dir does NOT remove.

Decision - lib/boards: DO IT (justified: 3 boards today + m5dial coming).
Compile-time only; no runtime HAL/vtables (you flash one board - vtables would be
gold-plating). Sketch:
    lib/bms-core/board/BoardApi.h   contract (today's board_hal.h):
                                    CanBusDef/CanTransport, boardInit(),
                                    boardSetStatus(), BoardStatus
    lib/boards/board.h              THE funnel: #if defined(BOARD_X) #include ...
    lib/boards/tcan485/board.{h,cpp}   pins + kBuses[] + counts +
                                       #define MAX_CAN_BUSES 1 + init/status
    lib/boards/t2can/board.{h,cpp}
    lib/boards/t2can_fd/board.{h,cpp}
    lib/boards/m5dial/board.{h,cpp}    board HW incl display/touch PANEL bring-up
                                       (SPI pins, backlight, touch I2C, rotation)
Payoffs: (1) everything about one board in one folder (today it is split across
pin_config.h/board_config.h/board_hal.cpp); "add a board" = "add a folder".
(2) collapses the 2-3 BOARD_* ifdef sites to one #include funnel. (3) board
header DEFINES MAX_CAN_BUSES -> kills the flag-vs-table mismatch the static_assert
guards (the #if MAX_CAN_BUSES>1 driver-gating stays - legit capability gate).
Placement: lib/boards (not src/boards) since a board may be shared by >1 src/
front-end once multi-UI lands; coin-flip until a second app exists.
IMPORTANT: m5dial board file holds display/touch HARDWARE (pins, bring-up) only.
UI LOGIC (LVGL screens/widgets/what-to-draw) is NOT board-specific - keep it out
of lib/boards.

Decision - lib/ui / lib/wifi: DO NOT build yet. One web UI + one serial console
here, display not even in-tree. Abstracting now = designing against 1 real
consumer + 1 imagined = premature. Keep WiFiManager/SerialConsole/SdoServer flat
in src/. Revisit at the M5Dial merge: the second real front-end reveals the true
seam. Likely outcome is NOT parallel lib/ui/{display,wifi} driver folders but a
single read-only BmsView over PackManager that every front-end (web, serial,
LVGL) consumes - and that interface belongs in bms-core, shaped at merge time.
Rule to hold: cluster boards by hardware now; abstract UI on the SECOND front-end.

This is a file-reorg across includes, not a one-liner - schedule it, do not slip
it into the current unwind.

### Future UI-axis option: ESPHome front-end

Keep lib/bms-core framework-agnostic (the deferred host-purity audit) so ESPHome
can be ONE front-end on the UI axis, same as the headless web app - a thin
ESPHome external_component that consumes bms-core, not a fork of the domain logic.
Division of labour: roll the core (CAN transport, CSC dialects, pack aggregation,
fault logic, SDO server, contactor control - ESPHome provides none of this and it
is the safety-critical 80%); borrow ESPHome's glue (WiFi, OTA, web, LVGL
display/touch, YAML pin/board config). Caveats: ESPHome's cooperative interval
loop fights the per-bus FreeRTOS RX tasks CAN timing needs, and safety logic
should stay in audited C++ components, not YAML.
Applicability (Herb): probably NOT worth it for a VEHICLE install (hard real-time,
safety, no HA dependency wanted). For a stationary ESS it may be useful - HA
integration + ready-made UI/OTA glue are a real win there, and the timing/safety
constraints are looser. So: a per-deployment front-end choice, enabled by the
framework-agnostic core - not a decision the core should bake in either way.

## Batched fix: CANManager conflates transport + slave protocol (2026-11-23)

CANManager.cpp (632 lines) mixes three responsibilities; ~2:1 slave-protocol to
transport by surface (119 i3/MiniE hits vs 60 transport). Herb flagged "a lot of
i3 stuff in it" during review - correct.

Responsibility split today:
- Generic transport (belongs here): begin() backend bring-up + per-bus RX tasks,
  rxTaskFn, sendFrame, charger/heartbeat detection.
- i3/MiniE PROTOCOL (does NOT belong here): processRxFrame decode (lines 164-340,
  ~176 lines), I3SlaveData / i3data[][] / i3acc[][] staging, getI3SlaveData, the
  five sendI3* enumeration frames, miniEChecksum + sendMiniECommand,
  sendBMWI3Command, miniE_* and bmwI3_counter sequencer state, I3_MAX_MODS.
- Vehicle-facing (also not transport): sendBatterySummary (SimpBMS TX), and it
  OWNS the SdoServer instance (line 136) - a third unrelated concern.

Target (next phase of the PackManager/CanI3Source refactor): the abstraction
already exists unused at lib/bms-core/slaves/CanSlaveProtocol.h. Extract the
dialect decode+TX into I3SlaveProtocol / MiniESlaveProtocol behind that
interface; leave CANManager as a pure multi-bus TRANSPORT that routes each RX
frame to the per-bus protocol and exposes sendFrame. Justified (not speculative):
two concrete dialects (i3 + Mini-E) live in CANManager today. Consider also
lifting the vehicle-facing concerns (sendBatterySummary + owning SdoServer) out of
transport into an app-level vehicle-interface owner.

Scope: PackManager-sized extraction, NOT a quick fix. Its own phase, built in
increments, verified on both boards. Touches CanI3Source + the I3SlaveData
handoff. Only the stale header comment (CANManager.h line 3 still says "BMW i3 CSC
BMS on LilyGo T-CAN485") is trivial enough to batch with the quick fixes.

## Autonomous review pass (2026-11-23, Claude while Herb out)

Reviewed: main.cpp, SerialConsole.cpp, pin_config.h, CanI3Source.cpp (plus
earlier: bms_config, board_config, board_hal, CANManager, SdoServer, PackManager).

- [RESOLVED 2026-11-25] GPIO27 double-assigned (PIN_CAN_TX AND PIN_OUT_AUX).
  Herb confirmed the schematic has GPIO27 = CAN TX, so CAN TX keeps it. AUX purpose
  was unknown ("not sure what AUX is intended to be") -> DROPPED until needed:
  removed PIN_OUT_AUX from pin_config.h + its pinMode/write from board_hal.cpp, with
  a comment warning not to re-add on 27. T-CAN485 only; S3 boards never used it.
  STILL OPEN: the rest of the PIN_OUT_*/PIN_IN_* block is an unverified Teensy
  carry-over - worth validating the whole block against the T-CAN485 schematic.
  DONE: added a compile-time pin-collision static_assert guard at the end of
  pin_config.h (C++11 constexpr recursion over kAssignedPins_TCAN485[]) - any two
  signals sharing a GPIO now fail the build. Add new PIN_* to that array. When
  lib/boards lands, each board's pin header gets its own guard.

- [extends CANManager/CanSlaveProtocol phase] The per-bus CSC command sequencer in
  main.cpp loop() (lines 229-261: Mini-E ~2ms, BMWI3 ~24ms, the bmwReadyToTx
  heartbeat-gate) is slave-protocol TX scheduling living in the app loop. Should
  move into the protocol's own service() when CanSlaveProtocol lands.

- [extends CANManager/CanSlaveProtocol phase] i3 enumeration console commands
  E/A/Z/K/W (SerialConsole.cpp) are hardwired to bus 0 via the sendI3*(bus=0)
  default. On a multi-bus board whose CSCs are on bus 1 they poke the vehicle bus.
  Pre-existing + acknowledged in CANManager.h comment; needs a bus selector.

- [audit-pass candidates] Likely-vestigial EEPROMSettings fields after the
  geometry/multi-bus refactor: settings.numCells (per-module geometry now comes
  from the source via upsertModule; never pushed to the core) and settings.canSpeed
  (baud is per-bus in kBuses[].baud). Verify nothing still reads them meaningfully
  before removing (EEPROM_VERSION bump if the struct changes).

- [minor] main.cpp line 148 comment "CH9102 bridge - no native USB CDC" is
  T-CAN485-specific sitting in board-agnostic main; the S3 (T-2CAN) has native
  USB-CDC. Code is generic; comment misleads.

- [VERIFIED GOOD, no action] Batch-2 NONE default is fully inert: processRxFrame
  gates all CSC decode on busVariant (CANManager.cpp 195/219/290/324) and the TX
  sequencer gates on variant, so an unconfigured bus does neither decode nor poll.

## Ported from bmwi3-bms-tcan485 bench bring-up (2026-12-11)

Validated on the T-2CAN-FD bench (all 10 modules reading, both buses) then synced
here. Builds green on t_2can_fd (2-bus, MCP compiled) and t_can485 (1-bus, no MCP).

1. board_config.h: TWAI tx/rx were SWAPPED (6,7) on both T-2CAN blocks -> fixed to
   tx=7,rx=6. By signal direction at the transceiver (TD501MCAN TXD input=IO7, RXD
   output=IO6); LilyGo net names read backwards. Added a comment so it is not
   "corrected" back. This was the dead-TWAI-bus root cause.
2. CANManager::sendBatterySummary(): early-return on !hasExternalDevice() - do not
   TX SimpBMS/Victron frames onto the vehicle bus with no ACK source (walks to
   bus-off). Also switched its SoC to bms.getSoCPercent() (ns kept only for the
   0x351 voltage-limit math - stays the CONFIGURED series count).
3. Mcp2518fdBackend::poll(): detect bus-off (CiTREC TXBO bit20) and recover by
   cycling Configuration->Normal20B (was a no-op returning Idle).
4. main.cpp BMWI3 sequencer: 0x130 wake at 1Hz on every i3 bus + re-arming
   heard-in-last-3s gate on the 24ms poll (was latch-once, never re-woke).
5. PackManager::getSoCPercent(): divide packV by numFoundModules (detected count),
   not cfg.numSeries, so it is the true per-module average. Falls back to config
   before first discovery.
6. Per-module SOURCE label (NOT hardcoded CAN{bus}, per Herb's constraint): new
   ModulePool::setSourceLabel(sourceId,label) (default no-op) + PackManager registry
   (BMS_MAX_SOURCES) + getSourceLabel(). CanI3Source::begin() registers "CAN<bus>"
   per bus. WiFiManager emits mo["src"] and shows it as a tag. A UART source (Tesla)
   would register "UART0"/"Tesla chain" under its own sourceId - no transport
   hardcoded in the UI.

NOT ported (bmwi3-local): CAN-liveness reboot-suppress (debug hack, restored there)
and the web Log tab (optional).

## UI nits (Herb, 2026-12-12)

- [DONE 2026-12-12] "SimpBMS Battery ID" -> "Battery ID (CAN node)".
- [DONE 2026-12-12] Web title/header "BMW i3 BMS" -> "PolyBMS".
- [DONE 2026-12-12] Per-module card now shows "<source>:<slave>" e.g. "CAN0:CSC5"
  (bare "Module #N" dropped; shown only if a source gives no slave label). Generic:
  BMSModule gained a source-set localLabel (setLocalLabel/getLocalLabel), ModulePool
  setSlaveLabel(handle,label), PackManager override; CanI3Source sets "CSC{addr-1}" -
  the "-1"/"CSC" live in the i3 source, NOT the UI. A Tesla USART source sets its own
  (e.g. "S3"). Web emits mo["slave"], composes "{src}:{slave}".
- [DONE 2026-12-12] "Modules in series" relabeled "Modules in Series (V-limit scaling)".
- [FIXED 2026-12-12, Herb-approved, OTA'd to .209] 0x351 voltage-limit bug. OverVSetpoint
  IS per-cell; 0x351 was scaling by numSeries (modules, clamp 1-20) so CVL came out ~42V
  instead of ~504V. Now derives series-cell count from the detected pool:
  PackManager::getSeriesCellCount() = sum of live modules' getNumCells() / Pstring (holds
  last-good through dropouts). CANManager 0x351 uses it (falls back to numSeries only
  before first discovery). Verified chain 12 cells/mod * 10 = 120 -> 4.2*120*10 = 504.0V.
  numSeries now only a SoC fallback; a future cleanup could drop it from settings (EEPROM
  version bump) once nothing reads it.

## Design want: UI interface + CSC-flavor configuration (Herb, 2026-12-12, for later)

The web UI needs a way to configure (a) what interfaces exist and their transport, and
(b) the CSC flavor(s) running on each interface. Today busVariant[] is ONE variant per
bus, set only via the serial console (the E/A/Z/K/W i3 cmds are even hardwired to bus 0).

Gap #1 [DONE 2026-12-12]: Settings tab now has an "Interfaces" section - a per-bus CSC
variant dropdown (None / BMW i3 / Mini-E) built from the live bus count, plus a vehicle-
bus selector. GET /api/settings emits busVariant[]/vehicleBus/numBuses; POST validates
and persists them; applied LIVE (the loop sequencer + decoder read settings each pass,
no reboot). This makes a fresh/NONE-default board configurable from the web.
Still ONE variant per bus - see the generalization below.

UI SHAPE DECISION (Herb, 2026-12-12): per-INTERFACE rows (one protocol dropdown each
today), NOT a bus x protocol checkbox matrix. Rationale: multi-protocol-per-bus needs a
per-attachment SCOPE (CAN ID range) so two dialects can share a bus; a checkbox can't
carry that parameter, so a matrix would be torn out. The grown-up shape is each interface
row listing its attached protocol(s), each with protocol + scope - the current dropdown is
the single-attachment case of exactly that. When the multi-protocol backend lands, add a
"+ add protocol (ID range)" per row. Matrix/checkboxes = deliberate scope creep, deferred.

Forward generalization (harder, do where feasible): allow MULTIPLE CSC types on a single
CAN or UART - e.g. two different CAN CSC dialects sharing one bus by ID range, or mixed
slaves on a chain. Herb concedes some combos are impractical (Tesla BQ76 serial + a
Modbus slave on one wire won't mix) but wants the config to facilitate it where the
physics allow. Architecturally this breaks "one busVariant per bus": a transport would
fan out to >1 protocol decoder / >1 ModuleSource bound to the same transport, keyed by
frame-ID range (CAN) or chain position (UART). Ties directly into the CANManager
transport-vs-protocol split already noted above (CanSlaveProtocol) and the ModuleSource
abstraction (multiple sources, one pool - here multiple sources, one transport). So the
data model should move from settings.busVariant[bus] toward a per-SOURCE config list
(transport + protocol + address/ID scope), which the UI edits. Pairs with the per-source
label work already done (getSourceLabel). NOT a quick fix - lands with the CANManager
protocol-extraction phase.

## Bringup: polybms reboot loop on T-2CAN (2026-12-12, IN PROGRESS)

polybms flashed to the .209 board (OTA, over bmwi3). Reaches 10 modules then REBOOTS
(CAN frame timestamps reset) - same pre-fix symptom bmwi3 had. polybms shipped WITHOUT
the two bmwi3 bringup aids (deliberately not ported). Added now to diagnose: (a) Log tab
(/api/log + ring buffer in lib/bms-core/Logger) and (b) CAN-liveness watchdog reboot
SUPPRESSED (faultRestart -> throttled Logger::warn) so it stays up. UNKNOWN yet whether
the reboot is the liveness watchdog firing (RX genuinely stalls >20s - a real CAN diff
from bmwi3 to chase) or a panic in the refactored code (PackManager/CanI3Source). Suppress
build will disambiguate: stays up => watchdog was firing; still reboots => panic (check
Reset reason line, now in the ring). RESTORE faultRestart once root-caused.

## Still open / deferred

- [ ] True mixed-geometry SDO object dictionary (per-module cell counts) - needs
  evj55 dashboard coordination on both ends. Current OD is correct-length for
  mixed packs and output-identical for uniform i3 packs.
- [ ] Core host-test purity: PackManager still uses Arduino String / millis /
  Logger. Deferred to the planned code-audit pass.
- [ ] Rotate `bmwpack1` (WiFi/OTA password) - Herb action.

## i3 cell balancing: protocol confirmed + manual bleed test (2026-12-14, Herb-directed)

Goal (Herb): inter-module balancing WITHOUT disassembly, driving the i3 CSCs'
built-in per-cell bleed resistors (no external resistors, no CSC reflash - the CSC
is a sealed CAN peripheral; the master commands it).

Protocol confirmed against references (we LEARNED/USED these - credit kept in source):
- SimpBMS / BMWI3BMS, Tom de Bree (Simp ECO Engineering), MIT (c)2019 -
  https://github.com/Tom-evnut/BMWI3BMS  (the originating master)
- mbuhansen BMW-i3-Balancing-Controller (derived from the above) - confirmed the
  balance encoding and the bit-7 balance-active flag.
- NOT BMWPhevBMS - that is the BMW *PHEV* pack (bq76PL455A over serial), a different
  protocol. The old "BMWPhevBMS" credit comment on the CRC table was wrong; fixed.

Balance mechanism (module-level via target voltage, matches the physics):
- Command 0x080+N bytes[0-1] = bleed target mV LE. CSC bleeds any of its 12 cells
  above that target. Idle target 0x10C7 (4295mV) is above every cell => nothing
  bleeds. Lower it for a module => that module's CSC drains cells above the target.
- SimpBMS uses byte[4]=0x08 to enable; OUR command (reverse-engineered from a real
  SME capture) carries byte[4]=0x20 always. We kept 0x20 and gate purely on the
  target (H2), to be VALIDATED against the module's own reply before trusting it.
- Observation (free): each cell-voltage frame sets bit 7 of the cell's high byte
  while that cell is bleeding. Prior decode used raw 16-bit + <5000 test, which
  silently DROPPED balancing cells - fixed (mask &0x3F, extract bit7 as balMask).

Implemented (manual/guarded, no auto-balancer):
- RX: i3 cell decode masks bit7 -> per-cell balMask (CANManager), fixes the drop bug.
- TX: setI3BalanceTarget(bus,addr,mV); sendBMWI3Command writes it into that slot.
- Console: BALTEST=<bus>,<mod>,<mV>  (mV 0=stop).
- Plumbed balMask -> BMSModule.balanceMask -> /api/data "bal" -> web UI (BAL badge +
  per-cell outline/triangle).

TEST RESULT (2026-12-14, on .209): BALANCING CONFIRMED. Drove CAN1:CSC1 (3.765V).
- byte[4]=0x20 (ours) and 0x28: NO balancing.
- byte[4]=0x08 (SimpBMS exact): ENGAGED - the bled cell's terminal voltage SAGGED
  under the resistor load (3.765 -> 3.724 sustained ~1-2 min), proving the bleed FET
  turned on. At 100mA the net charge removed was negligible, so the cell RECOVERED to
  3.765 when bleeding stopped. So 0x08 is the enable; our captured 0x20 is NOT it.
- STOP: raising the target above all cells (nothing qualifies) or clearing (reverts
  to 0x20, no enable) stops it. Controllable. No CSC floor blocked it at 3.76V.
- NOTE: no CSC reflash, no external resistors - commanded over CAN as predicted.

STILL TO RESOLVE (uncommitted/unbuilt edits already staged for next session):
- The per-cell balance MASK is not decoded correctly: 0x10N bytes[4-5] read 0xFFF
  (constant, false positive); bit7 of cell frames read 0x000 even while bleeding.
  Neither is the real mask on these SME-variant modules. STAGED: log raw 0x10N/0x1CN
  frames to /api/can to find the true bitmask; dropped the 0xFFF decode.
- Add a proper per-bus balance-reset endpoint (0x0B0 only reaches bus 0 today;
  CSC1 is bus 1) for an explicit stop, plus auto-reset on "Stop".
- Then: auto-balancer + "Balance Pack" button.
FLASHED on .209 = the enable-byte-adjustable build (en configurable via /api/baltest
"en" field or BALTEST=bus,mod,mv,en). Working tree has further UNBUILT edits.

Open / deferred:
- [ ] Validate byte[4]: is 0x20 sufficient, or is 0x08 the real enable? (empirical)
- [ ] Auto-balancer: at top-of-charge, target = packLowCell + hyst, duty-cycled,
  inhibited in drive / on charger-heartbeat loss (balanceInhibit already exists).
      Only earns its keep on SMALL drift; big gaps still need manual top-up.
      UI affordance (Herb): a single "Balance Pack" button = arm the per-module
      bleed (already built) across ALL modules to the common target, wrapped in the
      auto-logic above. The per-module BALTEST/bleed is the primitive it calls.
- [ ] CM3 dashboard BMS page + SDO object: surface per-cell balancing (Herb, later).
- [ ] balanceVoltage/balancingEnabled settings still vestigial until the auto path
  uses them.

## Design: balancing in a MIXED-SOURCE pack (i3 + Tesla etc.)

Split POLICY (pack-level, source-agnostic) from MECHANISM (per-source):
- Policy: the auto-balancer computes ONE global target (pack-low-cell + hyst) from
  ALL cells in the pool - i3, Tesla, whatever. PackManager is already geometry-/
  source-neutral (low/high cell, SoC span every source). "When to balance" (top of
  charge, inhibit in drive / on charger-heartbeat loss) is also global. Written once.
- Mechanism: balancing becomes a method on the ModuleSource interface, e.g.
  setBalanceTarget(handle, mV). CanI3Source implements it with the 0x080/0x08 command
  (done). A future TeslaSource implements it with Tesla's BMB balance protocol on its
  own interface. The pack-level balancer calls the method on each module's owning
  source and never knows the difference.
- Refactor it motivates: today's CANManager::setI3BalanceTarget is i3-specific.
  Generalize to a pool/source-dispatched call (pack says "balance handle H to T",
  pool routes to H's source). Same multi-protocol-per-interface design as the UI
  config want above - balancing is another axis of it. "Balance Pack" button and the
  auto-balancer then work unchanged across sources.
- Valid because a per-CELL voltage target works across chemistries: i3 (NMC) and
  Tesla (NCA) both ~3.0-4.2V. Balancing protects the extremes (cell-voltage based),
  so chemistry/capacity differences don't break the target (the lowest-capacity
  module still defines usable range - a pack-design reality, not a balancer problem).
  Different bleed currents per source are fine; the balancer only gates on the target.
- The real unknown is physical, not architectural: HOW Tesla modules are read/commanded
  (isoSPI to their BMBs, or a Tesla-module-to-CAN board) and Tesla's exact balance
  command - needs its own reverse-engineering/reference, like the i3 did. The clean
  part is the abstraction; the work is one more source driver.

## Considered + parked: Pylontech ESS output flavor (2026-12-20)

Idea: besides the current Victron/SMA BMS-CAN TX, speak Pylontech so ESS inverters
(Deye/Sol-Ark/Growatt etc. that expect a Pylontech battery) accept the pack.

Decision: PARKED, likely out of scope. Translating battery protocols to arbitrary
inverter protocols is exactly what dalathegreat/Battery-Emulator already does, across
many of each - PolyBMS should not reproduce it. Revisit only for a specific, concrete
inverter need, and prefer pointing at Battery-Emulator otherwise. Feasibility notes below
are kept only so a future revisit does not re-derive them.

Feasibility (if ever revisited): small-to-moderate. The two are the same CAN-BMS frame
family, so there is heavy overlap with what sendBatterySummary() already emits:
- Already sent, reusable as-is: 0x351 (V/I limits), 0x355 (SoC/SoH), 0x356 (V/I/T).
- Deltas for a Pylontech flavor:
  - 0x359 protection/alarm bitfield (Pylontech layout; differs from today's 0x35A).
  - 0x35C charge/discharge enable request flags (not currently sent).
  - 0x35E manufacturer ASCII = "PYLON".
Mechanism: a settings.essProtocol flavor (VICTRON | PYLONTECH); the TX path branches on
it for the handful of differing frames, pack math unchanged.

Provenance: do NOT hand-write 0x359/0x35C layouts from memory - pin them to the published
Pylontech low-voltage CAN spec and verify against a real target inverter before shipping
(same hardwareConfirmed discipline as the CSC decoders). The abstraction is trivial; the
risk is an inverter rejecting a wrong bitfield.
