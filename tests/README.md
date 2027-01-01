# OpenAmber Automated Testing Framework

This test suite provides end-to-end automated testing for OpenAmber, combining real LVGL UI interactions (button clicks, navigation, widget visibility, labels) with ESPHome sensor/switch/number/select simulation, virtual time progression, and workflow verification (such as external thermostat heat demand, PID controllers, and safety shutoff flows).

---

## Architecture Overview

```
┌────────────────────────────────────────────────────────┐
│                   Pytest Test Runner                   │
│   (tests/test_external_thermostat.py, test_pid, …)     │
└──────────────────────────┬─────────────────────────────┘
                           │ JSON over TCP (Port 8888)
                           ▼
┌────────────────────────────────────────────────────────┐
│         OpenAmber Host Simulator (ESPHome SDL)        │
│                                                        │
│  ┌──────────────────────────────────────────────────┐  │
│  │     test_bridge External Component (C++)         │  │
│  │  - Dispatches LVGL events (clicks, gestures)    │  │
│  │  - Inspects LVGL widget tree (text, hidden, etc)│  │
│  │  - Injects entity states (sensor, number, etc.)  │  │
│  │  - Warps virtual time (millis / micros wraps)    │  │
│  │  - Queries entity states                         │  │
│  └──────────────────────────────────────────────────┘  │
│  ┌─────────────────────────┐  ┌─────────────────────┐  │
│  │      LVGL UI Engine     │  │  ESPHome Component  │  │
│  │  (Screens, Widgets)     │  │  (Automation/Logic) │  │
│  └─────────────────────────┘  └─────────────────────┘  │
└────────────────────────────────────────────────────────┘
```

1. **`test_bridge` (ESPHome Component in `src/openamber/test_bridge/`)**:
   - A non-blocking TCP server running on port 8888 (override with `OPENAMBER_TEST_PORT`) inside the ESPHome host application.
   - Automatically registers all ~1,400 declared LVGL widgets (`lv_obj_t*`) alongside all ESPHome entities (`sensor`, `number`, `switch`, `binary_sensor`, `select`, `climate`).
   - Dispatches real LVGL events (e.g. `LV_EVENT_CLICKED`) via `lv_obj_send_event(obj, ...)`.
   - Returns widget metadata (`visible`, `hidden`, `text`, `checked`, `disabled`).
   - Injects states (`publish_state()`, `turn_on()`, `turn_off()`, `set_option()`, `make_call()`).
   - **Virtual Time Engine**: Uses GNU ld symbol wrapping (`-Wl,--wrap=_ZN7esphome6millisEv`, `_ZN7esphome9millis_64Ev`, `_ZN7esphome6microsEv`) to advance simulation time instantaneously without sleeping, allowing PID integral windup, delayed automations, and settle timers to be tested in milliseconds.

2. **`OpenAmberClient` (`tests/openamber_client.py`)**:
   - High-level Python client library providing synchronous methods to control and inspect the application.

3. **Pytest Harness (`tests/conftest.py`)**:
   - Automatically starts the OpenAmber host binary in headless mode (`SDL_VIDEODRIVER=dummy`) and manages lifecycle during tests.
   - Terminates existing simulator program processes before a new simulator instance is started.

---

## Test Directory Structure

The tests are organized into modular, domain-specific test suites:

| File | Scope & Tested Functionality |
| :--- | :--- |
| [`test_external_thermostat.py`](test_external_thermostat.py) | External thermostat happy flow (wired contact `external_heat_demand_wired` $\rightarrow$ `heat_demand_active_sensor` $\rightarrow$ UI flame icon), manual heat switch flow, and `Intern` vs `Extern` mode switching. |
| [`test_heat_demand_flow.py`](test_heat_demand_flow.py) | Heat demand expectation to heat, SG Ready block mode suppression, system fault (`error_active`) suppression, stop delta cutoffs, and post-compressor pump cycle timing. |
| [`test_frost_protection_flow.py`](test_frost_protection_flow.py) | Frost protection stage 1 & 2 detection, instant pump interval reset (`reset_pump_interval`), immediate pump start in IDLE without waiting for interval, and secondary pump P1 only running together with the P0 interval cycles (not continuously) on frost protection alone. |
| [`test_flow_switch_slow_drop_out.py`](test_flow_switch_slow_drop_out.py) | Flow switch that keeps reporting flow after the pump stop (`mock_flow_switch_stuck`): after the 120 s pump stop timeout TO03 is raised as a warning (not in `error_active`), heating starts again on new demand, and the warning clears itself once the flow switch drops out. |
| [`test_frost_protection_always_on.py`](test_frost_protection_always_on.py) | Frost protection keeps pump P0 cycling with an active error (pump only: no compressor or backup heater, also on stage 2) and when the flow switch reports no flow (`mock_pump_flow_missing`: TO01 is raised but the pump stays commanded on for the pump duration); a controlled stop (standby) still ends frost protection. |
| [`test_defrost_flow.py`](test_defrost_flow.py) | Defrost cycle entry & exit, secondary pump P1 stop/start, pump P0 defrost PWM speed (`pump_p0_pid_defrost_pwm`), post-defrost settle period (`COMPRESSOR_SETTLE_TIME_AFTER_DEFROST_S = 300s`), compressor recovery boost mode (+3 steps), low ambient backup heater boost ($T_a \le -3^\circ\text{C}$), and DHW defrost flow. |
| [`test_defrost_from_dhw_tank.py`](test_defrost_from_dhw_tank.py) | "Ontdooien via tapwatervat" (`defrost_from_dhw_tank_switch`, default off): when the heating circuit is too cold to defrost on (Tuo at the start at or below 22.5 °C) the 3-way valve and the DHW pump relay switch to the tank while the compressor and pump P0 keep running, and switch back when the defrost ends; not with the switch off, a warm heating circuit, "Tapwater aanwezig" off or a tank at or below 30 °C or above 60 °C; a tank that gives no heat (Tui does not rise) is dropped during the defrost and skipped until a DHW run has brought it to its setpoint (a run stopped early does not count); zone pump P1 waits for the full valve travel time back to CV (plus one update of margin), also after a cold-tank fallback; missing valve relay feedback raises TO04; display toggle under Instellingen > Tapwater > Ontdooien. |
| [`test_defrost_backup_heater_boost.py`](test_defrost_backup_heater_boost.py) | Backup heater boost after a defrost ends once the control temperature is back at its defrost start value or after 15 min, and the compressor steps up to its maximum allowed mode while the backup heater runs. |
| [`test_power_meter_simulator.py`](test_power_meter_simulator.py) | External energy meter as power source (`power_source_select`, "Vermogensbron"): the estimate as default, searching (other Shellies such as dimmers and relays are not listed) and pairing the three mock meters (Shelly Gen2+, Shelly Gen1, HomeWizard) on Settings > Connectiviteit > Energiemeter, total and L1-L3 channels per meter type (channel row on Algemeen > Meetbronnen only with the meter as power source; the page shows the power in use), fallback to the estimate after a minute without an answer and recovery, a meter with a password, unpairing moves the source back to Geschat, `Extern` from Home Assistant (`external_power_usage`), all rows within the page in every language, an address entered by hand drops the paired meter's mDNS identity, and invalid answers from a meter on localhost (a channel without a value, bad chunk sizes). |
| [`test_outside_temperature_average.py`](test_outside_temperature_average.py) | Averaged outside temperature for the heating curves (exponential_moving_average sensor): 60 minute time constant, hold during and 5 minutes after a defrost with the gap counted at the Ta before it, and at most one published value per minute. |
| [`test_compressor_limits_flow.py`](test_compressor_limits_flow.py) | Compressor mode limiting settings across DHW base modes (`dhw_compressor_mode`: Beperkt..Maximaal $\rightarrow$ modes 4..10), DHW winter modes (`dhw_compressor_mode_max`: Gemiddeld..Maximaal $\rightarrow$ modes 7..10 when $T_a \le$ threshold), dynamic ambient temperature threshold crossings and adjustments, Space Heating compressor mode limits (`heat_compressor_mode`: 4..10) & soft-start capping, and Space Cooling compressor mode limits (`cool_compressor_mode`: 1..7). |
| [`test_compressor_demand_guard.py`](test_compressor_demand_guard.py) | Regression: compressor never starts from `PUMP_RUNNING` without compressor demand (frost protection stage 1 pump-only demand with a pump cycle longer than the pump settle time). |
| [`test_pump_p2_zone2.py`](test_pump_p2_zone2.py) | "Pomp P2 aanwezig" (`pump_p2_enabled`, default off): P2 runs on zone 2 heat demand (also while zone 1 keeps heating, not on zone 1 demand alone), not during cooling, with the P0 interval cycles on frost protection, stops on defrost and DHW, switches off when not present any more, and the setting under Instellingen > Pomp. Deaeration runs P1 and P2 on the CV circuit only. |
| [`test_pump_interval_after_restart.py`](test_pump_interval_after_restart.py) | Regression: after (re)initialization (boot path via service mode exit) the pump starts directly on heat demand instead of waiting for the full pump interval. |
| [`test_pump_interval_reset_on_demand.py`](test_pump_interval_reset_on_demand.py) | A new heat or cool demand arriving in Idle while the pump interval is still pending resets the interval (`reset_pump_interval`), so pump P0 starts directly instead of up to a full pump interval later. |
| [`test_live_update_resume.py`](test_live_update_resume.py) | Live update: after a simulated ESP restart (`mock_simulate_esp_restart`) running heating/DHW is taken over without stopping compressor/pump, a starting compressor is cancelled, minimum on time restarts, defrost pre-phase vs actual defrost (P1), P1 (and P2 on zone 2 demand) restored on takeover, also when a compressor start is cancelled, cooling mixing valves opened on takeover, backup heater stages switched off, DHW heating rate window and minimum off time after a takeover, inside unit failsafe / idle units fall back to the normal initialization, and the OTA hold (`mock_ota_begin` / `mock_ota_progress` / `mock_ota_error`): held regulation, release on error or without progress, and safety stops during the hold. |
| [`test_virtual_time_settle.py`](test_virtual_time_settle.py) | Virtual time engine (`advance_time`, `reset_time`), timer expiration, and backup heater 5-minute prediction settle time (`BACKUP_HEATER_PREDICTION_SETTLE_TIME_S = 300s`). |
| [`test_virtual_clock_reset.py`](test_virtual_clock_reset.py) | Every test starts at the same simulated wall clock time (Friday 2026-10-09 12:00 UTC, set by `clean_system` via `set_clock`); setting the clock leaves `millis()` and the controller timers alone. |
| [`test_pump_timer_rollover.py`](test_pump_timer_rollover.py) | 32-bit millisecond counter rollover (~49.7 days): pump run and interval timers, heating-to-DHW handover, overdue intervals after long idle periods, frost-protection interval reset, compressor min on/off timers over very long runs, and deferred state switches whose deadline spans the wrap. |
| [`test_pid_control.py`](test_pid_control.py) | PID climate controller setpoint queries, error handling, virtual time integration ($K_i \cdot \int e dt$), deadband stabilization, and compressor hysteresis holding the compressor mode near the setpoint. |
| [`test_mode_switching_flows.py`](test_mode_switching_flows.py) | Mode transitions between DHW, HEAT, and COOL modes: HEAT $\rightarrow$ DHW $\rightarrow$ HEAT, COOL $\rightarrow$ DHW $\rightarrow$ COOL, HEAT $\rightarrow$ COOL, COOL $\rightarrow$ HEAT, IDLE $\rightarrow$ DHW $\rightarrow$ IDLE, and simultaneous demand priority conflict resolution. |
| [`test_dhw_flows.py`](test_dhw_flows.py) | Domestic Hot Water demand, 3-way valve control (`three_way_valve_dhw_switch`), target temperature shutoff, backup heater failure escalation, direct vs $\Delta T$ pump start modes, and compressor limit modes. |
| [`test_hot_switch_heat_dhw.py`](test_hot_switch_heat_dhw.py) | Hot switch between heating and DHW: the 3-way valve moves while the compressor and pump P0 keep running, DHW takes over the compressor and heating takes it back after the run, starting the zone pumps and checking the valve relay feedback after the valve travel time. |
| [`test_hot_switch_edge_cases.py`](test_hot_switch_edge_cases.py) | Edge cases of the hot switch: demand changes during and right after the switch, switching back and forth within the valve travel time, missing relay feedback towards heating, a defrost during the valve travel, backup heater off before the valve moves, no hot switch after an error, and an ESP restart right after the switch. |
| [`test_dhw_during_heating_valve.py`](test_dhw_during_heating_valve.py) | DHW requested during space heating: enabling `dhw_enabled_switch` mid heating run, pump P1 stopped before the 3-way valve switches to DHW, and a running oil return cycle finished before the switch. |
| [`test_three_way_valve_max_supply_temperature.py`](test_three_way_valve_max_supply_temperature.py) | 3-way valve check during DHW (TO04) on the maximum supply temperature (zone 1, or the higher of both zones with two mixing valves): hot water draw with a warm Tc, valve stuck on the heating circuit, exactly at the maximum, short excursions, configured maximum, space heating not checked, hot switch with Tc already above the maximum, the start margin for the whole run, start value not carried over to the next run, a new run after a reset, a start just below or at the maximum, no start margin when the maximum is lowered during a run, and the limit with mixing valves on zone 1, zone 2 or both. |
| [`test_max_supply_temperature_heating.py`](test_max_supply_temperature_heating.py) | Maximum supply temperature per zone during space heating: a zone supply above its maximum for 60 s raises TO11 (zone 1 on Tc, soft start, backup heater in emergency mode, zone 1 and zone 2 on Tv1/Tv2 with a mixing valve, reset), short excursions give no error, exactly at the maximum, a higher maximum. |
| [`test_dhw_compressor_min_off.py`](test_dhw_compressor_min_off.py) | After heating stopped the compressor, DHW starts its pump but requests the compressor only after the minimum off time (200 s); it stops the pump when the demand ends while waiting, and does not wait in emergency mode. |
| [`test_dhw_flow.py`](test_dhw_flow.py) | Domestic Hot Water demand, navbar tapwater icon (`nav_status_dhw_icon`), and circulation pump spinner animation (`dhw_circulation_spinner`, `dhw_pump_state_label`). |
| [`test_cooling_flow.py`](test_cooling_flow.py) | External cooling demand, navbar snowflake icon (`nav_status_cool_icon`), and heating-over-cooling priority conflict resolution. |
| [`test_cooling_allowed_switch.py`](test_cooling_allowed_switch.py) | "Koelen toegestaan" (`cooling_allowed_switch`, default on): while off, cooling demand from the wired input, "Externe koudevraag" and the internal thermostat is ignored; a running cooling cycle stops through the normal stop path (minimum on time); heating is not affected; the toggle under Instellingen > Koelen > Algemeen, and the other cooling settings (Algemeen and Setpoint tab) greyed out and disabled while cooling is not allowed. |
| [`test_backup_heater_flow.py`](test_backup_heater_flow.py) | Backup heater relay activation, UI badge updates (`tile_backup_state`), temperature reaching setpoint + shutoff delta, and shutdown propagation. |
| [`test_backup_heater_outside_block.py`](test_backup_heater_outside_block.py) | "Backup element blokkeren boven buitentemperatuur" (`backup_heater_outside_block_temperature`, default and maximum 30 °C, which never blocks): above the threshold (averaged Ta) the degree/minutes do not switch the backup heater on and are not counted, at or below it the heater works as before (internal and external backup), SG Ready max boost still switches it on, and the control under Instellingen > Bijverwarmen > Verwarmen. |
| [`test_number_mode_box.py`](test_number_mode_box.py) | Every number shown in Home Assistant and the web server (not `internal`) uses `mode: box`, so a value is not changed by accident while scrolling past a slider. |
| [`test_settings_workflow.py`](test_settings_workflow.py) | Settings sidebar tabs (Algemeen, Verwarmen, Tapwater, Bijverwarmen), sensor calibration pager navigation (`1 / 2` $\leftrightarrow$ `2 / 2`), Stooklijn Zone 2 subtab, and Mengventielen settings pager. |
| [`test_zone2_curve_and_mixing_valves.py`](test_zone2_curve_and_mixing_valves.py) | Zone 2 heating curve anchor interpolation, dual-zone highest setpoint arbitration, Tv1 & Tv2 mixing valve PID modulation, deadband anti-jitter stabilization, min/max clamping & idle closure, defrost position freezing & resumption, control temperature Tc enforcement, fully opening valves to max position in cooling mode, and position template sensors. |
| [`test_unexpected_compressor_stop.py`](test_unexpected_compressor_stop.py) | A started compressor that reports 0 Hz for 300 s outside a defrost or oil return cycle raises TO07 (a ~200 s restart block of the outdoor unit does not): everything stops (backup heater too) and the controller re-initializes; heating restarts only after the user resets the error. |
| [`test_compressor_preheat_and_start_retry.py`](test_compressor_preheat_and_start_retry.py) | Compressor preheat (P07, 2119 bit 0x40): heating and DHW hold the compressor start while P07 is set instead of raising TO02. A start that times out without P07 is retried after the minimum off time; TO02 is raised only after 3 failed starts in a row. |
| [`test_realistic_temperature_profiles.py`](test_realistic_temperature_profiles.py) | Realistic Tuo/Tui/Tc profiles played every 15 s (`temperature_profiles.py`): the defrost dip and the cold return water after it do not cause a safety stop, also on a cold night with a deeper dip; a sustained 10 K excess while heating still stops with TO08 after 60 s. |
| [`test_field_replay_defrost.py`](test_field_replay_defrost.py) | Replay of two defrosts measured on 2026-11-25 (`tests/data/defrost_2026-11-25_*.csv`, `field_replay.py`), every 15 s with linear interpolation: the Tuo dip to 7-8 K below Tui after the defrost causes no safety stop, including the series that stopped heating in the field at 10:26:21. |
| [`test_maintenance_stop.py`](test_maintenance_stop.py) | Maintenance mode is only allowed after a controlled stop: refused while DHW runs; after stopping DHW (also while the tank still asks for heat) maintenance mode turns everything off, and turning it off returns to Standby instead of restarting DHW. |
| [`test_controlled_stop.py`](test_controlled_stop.py) | Controlled stop ("Gecontroleerd stoppen"): stops without waiting for the minimum on time during heating and DHW, finishes a defrost or oil return cycle first, then Standby; resumes with the resume button or after 30 minutes, not for frost protection; buttons on System > Beheer. Maintenance mode only once in Standby; resuming is blocked while it is on. |
| [`test_update_dialog_controlled_stop.py`](test_update_dialog_controlled_stop.py) | Firmware update from the display: outside standby (also with compressor and pump idle) the dialog offers "Nu updaten" or "Eerst stoppen"; stopping first only starts the controlled stop and the update is started by hand once in Standby; in Standby the dialog is the plain confirmation. |
| [`test_emergency_mode_stops_compressor.py`](test_emergency_mode_stops_compressor.py) | Enabling emergency mode while the compressor is requested (heating or DHW) stops it and re-initializes; regulation continues on the backup heater, without an error and without a re-initialization loop; a restart in emergency mode initializes instead of taking over the running compressor. |
| [`test_ui_navigation.py`](test_ui_navigation.py) | Header bar title and navbar navigation between Home, Settings, Service, and System pages. |
| [`test_heatpump_model_name.py`](test_heatpump_model_name.py) | Heat pump model name from the model code in register 3257 (`model_identification_1`) in the text sensor and the header badge, including the HP-S 95 codes 145 and 160 and an unknown code. |
| [`test_graph_page.py`](test_graph_page.py) | History graph page: Grafiek navbar navigation, one sample per minute with the newest Tc shown, empty hint hidden once data exists, and the Tuo/Tui pipes toggle. |
| [`test_flow_invariants.py`](test_flow_invariants.py) | Complete heating -> DHW -> heating and cooling -> DHW -> cooling flows under `FlowMonitor`, which checks the hardware rules after every 5 s: the 3-way valve only moves with compressor, pump P0 and backup heater off, the compressor only runs with flow and keeps its minimum on/off time, the backup heater only runs with flow, P1 and the DHW pump match the valve position. Also a DHW demand that ends during the compressor start, and a pump cycle that ends without a compressor start. |
| [`helpers.py`](helpers.py) | Shared helpers: `advance_until_state()` advances virtual time until a state is reached instead of assuming a fixed timeline; `start_space_heating()` brings the heat/cool controller to `Compressor running`; `FlowMonitor` checks the hardware rules after every step of a flow; `now_s()`/`elapsed_s()` measure durations in simulator time (`offset_s()` leaves out the real time that passes while a test runs). |

---

## Running the Tests

### Quick Run (All Tests)
From the repository root:
```powershell
python run_tests.py
```
Or with pytest directly:
```powershell
pytest -v tests/
```

### Running Specific Test Suites
```powershell
pytest -v tests/test_external_thermostat.py
pytest -v tests/test_virtual_time_settle.py
pytest -v tests/test_pid_control.py
```

### Running Several Checkouts at the Same Time
The bridge listens on port 8888 by default. Two simulators cannot share a port: the second one fails to bind and its tests silently talk to the first simulator. Give each checkout its own port:
```powershell
$env:OPENAMBER_TEST_PORT = "8899"; python run_tests.py
```
Each run keeps its ESPHome preferences in its own temporary directory (`ESPHOME_PREFDIR`), so runs do not see each other's saved settings.

### Speed
Almost all wall-clock time of a test is bridge round trips, not simulation. While a test client is connected the bridge keeps the ESPHome main loop in high-frequency mode, so a command is answered in well under a millisecond instead of waiting for the next 16ms loop interval. Keep it that way: do not add `time.sleep` to tests or the client; if something needs time to pass, advance virtual time.

---

## Test Client API

The `openamber` fixture in tests provides:

### Virtual Time
- `openamber.advance_time(seconds=0, ms=0)`: Instantly advances simulation time by the specified duration and allows loop cycles to execute.
- `openamber.reset_time()`: Resets the virtual time offset back to 0.
- `openamber.get_time()`: Returns `{"millis": int, "offset_ms": int}`.

### UI Widget Interactions
- `openamber.click(widget_id)`: Dispatches `LV_EVENT_CLICKED` to the target widget.
- `openamber.is_visible(widget_id)`: Returns `True` if the widget does not have `LV_OBJ_FLAG_HIDDEN`.
- `openamber.is_hidden(widget_id)`: Returns `True` if hidden.
- `openamber.get_label(widget_id)`: Retrieves text from a label widget (or its child label).
- `openamber.get_widget(widget_id)`: Raises if the widget does not exist. Returns dict with `{"visible": bool, "hidden": bool, "checked": bool, "disabled": bool, "text": str}`.

### Entity State Manipulation & Inspection
- `openamber.set_select(select_id, option)`: Sets the active option of a select entity (e.g. `thermostat_mode_select`).
- `openamber.set_climate(climate_id, target_temperature=..., mode=...)`: Modifies climate target temperature or mode.
- `openamber.set_sensor(sensor_id, value)`: Injects a float state to a sensor entity.
- `openamber.set_number(number_id, value)`: Injects a float state to a number entity.
- `openamber.set_switch(switch_id, value)`: Turns switch `True` (on) or `False` (off).
- `openamber.set_binary_sensor(sensor_id, value)`: Publishes boolean state to a binary sensor.
- `openamber.press_button(button_id)`: Presses a button entity.
- `openamber.get_entity(entity_id)`: Returns the current state of an entity. Raises if the entity does not exist (a sensor without a value returns `None`).
- `openamber.step(ms=100)`: Round-trips to the bridge so at least one ESPHome loop iteration runs. It does **not** advance time and does not sleep (`ms` is ignored); anything on an interval (the 5s controller update, template sensors) or behind a `delay:` needs `advance_time`.

### Pitfalls
- Entities with their own lambda (e.g. `error_active`, `heat_cool_control_temperature`, `oil_return_cycle_active_settled`, `sg_ready_*_active_sensor`) recompute on their next update and overwrite injected values. Inject the underlying input instead.
- `set_number` publishes the state directly: min/max limits and `set_action` are bypassed.
- `pytest.approx(x, 0.2)` is a **relative** tolerance (±20%). Use `abs=` for temperatures.
