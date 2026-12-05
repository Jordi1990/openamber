"""Automated tests for Domestic Hot Water (DHW) flows.
Only tests real user inputs (temperatures, setpoints, user switches/selects).
"""

import pytest
from helpers import advance_until_state, start_space_heating


def test_dhw_demand_while_idle_heats_dhw(clean_system):
    """
    User Flow:
    1. System is in idle state (Tw >= setpoint).
    2. DHW tank temperature drops below setpoint - delta_restart (e.g. 40°C with setpoint 50°C).
    3. DHW demand activates naturally (dhw_demand_active_sensor becomes True).
    4. Controller switches 3-way valve to DHW circuit (three_way_valve_dhw_switch = True).
    5. Compressor runs for DHW heating.
    """
    openamber = clean_system

    # Verify initially no demand
    assert openamber.get_entity("dhw_demand_active_sensor") is False, "DHW demand should initially be False"
    assert openamber.get_entity("three_way_valve_dhw_switch") is False, "3-way valve should initially be aligned to heating"

    # User tank temperature drops
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=100)

    # Demand must be generated naturally
    assert openamber.get_entity("dhw_demand_active_sensor") is True, "DHW demand should activate when tank drops below setpoint - delta"

    # Advance time through 3-way valve switch time (60s) and state transition
    openamber.advance_time(seconds=80, step_s=10)
    openamber.step(ms=100)

    # Valve must switch to DHW
    assert openamber.get_entity("three_way_valve_dhw_switch") is True, "3-way valve should switch to DHW"
    assert openamber.get_entity("three_way_valve_dhw_active_sensor") is True, "DHW valve relay feedback (1312) should indicate DHW active"
    assert openamber.get_entity("three_way_valve_active_sensor") is False, "Heat/cool valve relay feedback (1305) should be off in DHW"

    # Advance virtual time for DHW compressor start
    openamber.advance_time(seconds=80, step_s=10)
    openamber.step(ms=100)

    assert openamber.get_entity("compressor_control_select") is not None, "Compressor control select should not be None"
    assert int(openamber.get_entity("compressor_control_select")) > 0, "Compressor should run for DHW"


def test_dhw_demand_while_heating_switches_to_dhw(clean_system):
    """
    Priority Flow:
    1. Space heating is actively running (heat demand active).
    2. DHW demand occurs (tank temperature drops).
    3. Space heating respects compressor min-on-time (600s), then stops and switches 3-way valve to DHW.
    """
    openamber = clean_system

    # Start space heating and wait until the compressor really runs. With the default heating curve the
    # setpoint (27.6°C at Ta 7°C) is below Tc, so only the pump would run and the valve would switch right away.
    start_space_heating(openamber)
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "Space heating compressor should run"
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"

    # Now DHW demand occurs (Tw = 38°C < setpoint 50°C - delta 5°C)
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_demand_active_sensor") is True, "DHW demand should be active when tank drops"

    # start_space_heating returns after the soft start (180s). Half way through the minimum on time (600s) the
    # compressor still heats the house and the valve has not moved.
    openamber.advance_time(seconds=200, step_s=20)
    openamber.step(ms=100)
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "Heating must finish its minimum on time first"
    assert openamber.get_entity("three_way_valve_dhw_switch") is False, "3-way valve must not switch while heating runs"
    assert openamber.get_entity("state_machine_state_main") == "Heat/Cool"

    # Rest of the minimum on time, the stop of compressor and pump, and the valve switch (60s)
    assert advance_until_state(openamber, "state_machine_state_main", "DHW", max_s=600), (
        f"Never switched to DHW (main: {openamber.get_entity('state_machine_state_main')}, "
        f"heat/cool: {openamber.get_entity('state_machine_state_heat_cool')})"
    )

    # 3-way valve must now be aligned to DHW circuit
    assert openamber.get_entity("three_way_valve_dhw_switch") is True, "3-way valve should switch to DHW after heating min-on-time"
    assert openamber.get_entity("three_way_valve_heat_cool_switch") is False, "3-way valve CV output should be off in DHW"
    assert openamber.get_entity("state_machine_state_heat_cool") == "Idle", "Heating must be idle while DHW runs"


def test_dhw_demand_stops_when_temperature_reached(clean_system):
    """
    Shutoff Flow:
    1. System is heating DHW.
    2. DHW tank temperature reaches setpoint (e.g. 52°C >= 50°C).
    3. DHW demand turns OFF naturally.
    4. Once compressor passes min-on-time (600s), compressor stops and DHW pump stops.
    """
    openamber = clean_system

    # Start DHW heating
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_demand_active_sensor") is True, "DHW demand should be active"

    openamber.advance_time(seconds=120, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("three_way_valve_dhw_switch") is True, "3-way valve should be on DHW"
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "Compressor should be running"

    # Tank reaches setpoint
    openamber.set_sensor("dhw_temperature_tw_sensor", 52.0)
    openamber.step(ms=100)

    # Demand ceases naturally
    assert openamber.get_entity("dhw_demand_active_sensor") is False, "DHW demand should cease when tank reaches setpoint"

    # Advance time past compressor minimum on time (600s) + shutdown settle
    openamber.advance_time(seconds=620, step_s=20)
    openamber.step(ms=100)

    assert int(openamber.get_entity("compressor_control_select") or 0) == 0, "Compressor should stop after min-on-time"
    assert openamber.get_entity("dhw_pump_relay_switch") is False, "DHW pump should stop when demand ceases"


def test_dhw_backup_heater_turns_on_if_not_heating_properly(clean_system):
    """
    Fault/Backup Flow:
    1. User configures backup heating rate check: min rate 0.2 °C/min, delay 5 min.
    2. DHW heating starts, but water does not warm up properly (temperature stays flat).
    3. After pump settle (2 min) + grace period (10 min) + rate delay (5 min) = 17 min (~1020s),
       backup heater turns ON automatically.
    """
    openamber = clean_system

    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_number("dhw_backup_min_avg_rate", 0.2)
    openamber.set_number("dhw_backup_min_avg_rate_delay_minutes", 5.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=100)

    # Start DHW and start pump
    openamber.advance_time(seconds=100, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("three_way_valve_dhw_switch") is True, "3-way valve should be on DHW"

    # Backup heater should not be on immediately during grace period
    assert openamber.get_entity("backup_heater_relay") is False, "Backup heater should not turn on during grace period"

    # Advance past pump settle (120s) + grace period (600s) + delay (300s)
    openamber.advance_time(seconds=1150, step_s=20)
    openamber.step(ms=100)

    # Backup heater must have activated
    assert openamber.get_entity("backup_heater_relay") is True, "Backup heater should activate when heating rate is too low"
    assert openamber.get_entity("backup_heater_element_relay") is True, "Backup element relay should be active"


def test_dhw_pump_direct_mode(clean_system):
    """
    Direct Mode Flow:
    Starts pump immediately together with DHW compressor even if supply is colder than vat.
    """
    openamber = clean_system

    openamber.set_select("dhw_pump_start_mode_select", "Samen met compressor")
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.set_sensor("outlet_temperature_tuo", 30.0)  # Supply colder than vat
    openamber.step(ms=100)

    openamber.advance_time(seconds=150, step_s=10)
    openamber.step(ms=100)

    # Pump must be active in direct mode
    assert openamber.get_entity("dhw_pump_relay_switch") is True, "DHW pump relay should be True in direct mode"
    assert openamber.get_entity("dhw_pump_active_sensor") is True, "DHW pump active sensor should be True in direct mode"


def test_dhw_pump_delta_t_mode(clean_system):
    """
    Delta-T Mode Flow:
    Keeps pump off while supply temperature (Tuo) < vat temperature (Tw).
    Starts pump once supply heats up to Tuo >= Tw.
    """
    openamber = clean_system

    openamber.set_select("dhw_pump_start_mode_select", "Aanvoer warmer dan vat (ΔT)")
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.set_sensor("outlet_temperature_tuo", 30.0)  # Supply 30 < Vat 40
    openamber.step(ms=100)

    openamber.advance_time(seconds=150, step_s=10)
    openamber.step(ms=100)

    # In Delta-T mode, pump must wait because supply is colder than tank even though compressor runs
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "Compressor should run"
    assert openamber.get_entity("dhw_pump_relay_switch") is False, "Pump should be OFF when supply is colder than tank"

    # Now supply heats up above vat temp
    openamber.set_sensor("outlet_temperature_tuo", 45.0)  # Supply 45 >= Vat 40
    openamber.set_sensor("inlet_temperature_tui", 35.0)  # Maintain Tuo - Tui <= 15°C safety limit
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=100)

    # Pump must start once Tuo >= Tw
    assert openamber.get_entity("dhw_pump_relay_switch") is True, "Pump should start once supply exceeds tank temp"


@pytest.mark.parametrize("mode_name,expected_index", [
    ("Beperkt", 4),
    ("Laag", 6),
    ("Gemiddeld", 7),
    ("Maximaal", 10),
])
def test_dhw_compressor_limit_modes(clean_system, mode_name, expected_index):
    """
    Compressor Limit Modes Variations:
    Verify that selecting a compressor limit mode configures the compressor to the corresponding index.
    """
    openamber = clean_system

    openamber.set_select("dhw_compressor_mode", mode_name)
    openamber.set_sensor("temperature_outside_ta", 10.0)  # Ta 10 > threshold 5 -> normal base mode
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=50)

    # Advance time for 3-way valve switch (60s) + compressor start
    openamber.advance_time(seconds=140, step_s=10)
    openamber.step(ms=50)

    current_mode = int(openamber.get_entity("compressor_control_select") or 0)
    assert current_mode == expected_index, (
        f"Mode {mode_name} should set compressor to index {expected_index}, got {current_mode}"
    )


def test_dhw_compressor_limit_winter_mode(clean_system):
    """
    Winter Limit Mode Flow:
    When ambient temperature drops to or below threshold, controller overrides base mode with winter mode.
    """
    openamber = clean_system

    openamber.set_number("dhw_temperature_threshold_max_compressor_mode", 5.0)
    openamber.set_select("dhw_compressor_mode", "Beperkt")  # Base mode would be index 4
    openamber.set_select("dhw_compressor_mode_max", "Maximaal")  # Winter mode is index 10
    openamber.set_sensor("temperature_outside_ta", 0.0)  # Ta 0.0 <= threshold 5.0 -> winter mode
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=50)

    openamber.advance_time(seconds=140, step_s=10)
    openamber.step(ms=50)

    current_mode = int(openamber.get_entity("compressor_control_select") or 0)
    assert current_mode == 10, f"Winter mode should set compressor to index 10 (Maximaal), got {current_mode}"


def _run_dhw_with_realistic_tw(openamber, rate_c_per_min, duration_s):
    """Run DHW while Tw rises at `rate_c_per_min`, reported in 15s steps like the Modbus poll.

    Returns (backup_engaged, last_rate_sample).
    """
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_number("dhw_backup_min_avg_rate", 0.2)
    openamber.set_number("dhw_backup_min_avg_rate_delay_minutes", 5.0)
    tw = 40.0
    openamber.set_sensor("dhw_temperature_tw_sensor", tw)
    openamber.step(ms=50)
    assert advance_until_state(
        openamber, "state_machine_state_dhw", "Compressor running", max_s=600, step=5
    ), "DHW state machine did not reach 'Compressor running' within 600 seconds"

    step_c = rate_c_per_min * 15.0 / 60.0
    pump_settled_step = None
    for i in range(duration_s // 5):
        if i % 3 == 0:
            tw += step_c
            openamber.set_sensor("dhw_temperature_tw_sensor", tw)
        openamber.advance_time(seconds=5)

        # Once the DHW pump has completed its settle time, state transitions through
        # DHW_PUMP_SETTLED and re-enters Compressor running.
        if (
            pump_settled_step is None
            and openamber.get_entity("dhw_pump_relay_switch") is True
            and openamber.get_entity("state_machine_state_dhw") == "Compressor running"
        ):
            pump_settled_step = i
            # Previous cycle's rate must be cleared when pump settles
            assert openamber.get_entity("dhw_backup_current_avg_rate_sensor") is None, (
                "Previous cycle's heating rate must be cleared (None/NaN) when pump settles"
            )

        if pump_settled_step is not None:
            elapsed_since_settle_s = (i - pump_settled_step) * 5
            if elapsed_since_settle_s < 175:
                # Rate sensor must remain unavailable before full 3-minute window elapses
                assert openamber.get_entity("dhw_backup_current_avg_rate_sensor") is None, (
                    f"Rate sensor should remain unavailable before full 3-minute window at {elapsed_since_settle_s}s"
                )

        if openamber.get_entity("backup_heater_relay") is True:
            return True, openamber.get_entity("dhw_backup_current_avg_rate_sensor")
    return False, openamber.get_entity("dhw_backup_current_avg_rate_sensor")


def test_dhw_backup_heater_engages_for_slow_heating_with_modbus_like_updates(clean_system):
    """
    Regression: the heating rate was the difference between two 5s updates. With Tw polled every
    15s that alternates 0, 0, 3x the real rate and every high sample reset the delay timer, so
    heating that is slow but not flat (0.1°C/min with a 0.2°C/min minimum) never engaged the backup heater.
    """
    engaged, rate = _run_dhw_with_realistic_tw(clean_system, rate_c_per_min=0.1, duration_s=1650)
    assert engaged, f"Backup heater should engage when the tank heats at 0.1°C/min < 0.2°C/min (rate sensor: {rate})"
    assert rate == pytest.approx(0.1, abs=0.03), f"Rate sensor should report the averaged heating speed, got {rate}"


def test_dhw_backup_heater_stays_off_when_heating_fast_enough(clean_system):
    """Heating at 0.3°C/min (above the 0.2°C/min minimum) must not engage the backup heater.
    Also verifies that the previous cycle's rate is cleared when a new cycle starts and pump settles.
    """
    openamber = clean_system
    engaged, rate = _run_dhw_with_realistic_tw(openamber, rate_c_per_min=0.3, duration_s=1650)
    assert not engaged, f"Backup heater must stay off when heating at 0.3°C/min (rate sensor: {rate})"
    assert rate == pytest.approx(0.3, abs=0.05), f"Rate sensor should report ~0.3°C/min, got {rate}"

    # End the current cycle by satisfying DHW demand (min-on time already satisfied)
    openamber.set_sensor("dhw_temperature_tw_sensor", 52.0)
    openamber.step(ms=50)
    assert advance_until_state(
        openamber, "state_machine_state_dhw", "Idle", max_s=120, step=5
    ), "DHW state machine did not return to Idle after reaching setpoint"

    # Start a second cycle; _run_dhw_with_realistic_tw verifies that when the pump settles,
    # the previous cycle's rate (~0.3) is cleared and remains unavailable before the 3-minute window.
    # 350s allows 120s pump settle + 180s averaging window + sample margin.
    engaged, rate = _run_dhw_with_realistic_tw(openamber, rate_c_per_min=0.3, duration_s=350)
    assert not engaged
    assert rate == pytest.approx(0.3, abs=0.05), f"Rate sensor should report ~0.3°C/min in second cycle, got {rate}"


def _run_dhw_with_flat_tw(openamber, tui_rate_c_per_min, tui_rise_s, duration_s):
    """Run DHW while Tw stays flat and the return temperature (Tui) rises for `tui_rise_s` seconds.

    This is a tank with a loading module: it is heated from the cold side up, so Tw does not move until the
    heated water reaches the sensor, while Tui rises all along. Tuo follows Tui at +4°C.
    Returns the number of seconds after which the backup heater engaged, or None.
    """
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_number("dhw_backup_min_avg_rate", 0.2)
    openamber.set_number("dhw_backup_min_avg_rate_delay_minutes", 5.0)
    tui = 38.0
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.set_sensor("inlet_temperature_tui", tui)
    openamber.set_sensor("outlet_temperature_tuo", tui + 4.0)
    openamber.step(ms=50)
    assert advance_until_state(
        openamber, "state_machine_state_dhw", "Compressor running", max_s=600, step=5
    ), "DHW state machine did not reach 'Compressor running' within 600 seconds"

    step_c = tui_rate_c_per_min * 15.0 / 60.0
    for i in range(duration_s // 5):
        if i % 3 == 0 and i * 5 < tui_rise_s:
            tui += step_c
            openamber.set_sensor("inlet_temperature_tui", tui)
            openamber.set_sensor("outlet_temperature_tuo", tui + 4.0)
        openamber.advance_time(seconds=5)
        if openamber.get_entity("backup_heater_relay") is True:
            return (i + 1) * 5
    return None


def test_dhw_backup_heater_stays_off_while_return_temperature_rises(clean_system):
    """Tw flat but Tui rising at 0.5°C/min (above the 0.2°C/min minimum): the tank takes up heat, so the backup
    heater must stay off. Without the Tui check it engaged 17 minutes after the DHW pump started."""
    openamber = clean_system
    engaged_after_s = _run_dhw_with_flat_tw(openamber, tui_rate_c_per_min=0.5, tui_rise_s=1650, duration_s=1650)
    assert engaged_after_s is None, f"Backup heater must stay off while Tui rises (engaged after {engaged_after_s}s)"
    assert openamber.get_entity("dhw_backup_current_avg_rate_sensor") == pytest.approx(0.0, abs=0.01), (
        "The rate sensor keeps reporting the Tw rate"
    )


def test_dhw_backup_heater_engages_once_return_temperature_stalls(clean_system):
    """Tw flat and Tui rising for the first 20 minutes, then both flat: the compressor no longer keeps up and the
    backup heater engages after the delay, not earlier."""
    openamber = clean_system
    engaged_after_s = _run_dhw_with_flat_tw(openamber, tui_rate_c_per_min=0.5, tui_rise_s=1200, duration_s=2400)
    assert engaged_after_s is not None, "Backup heater should engage once neither Tw nor Tui rises"
    assert engaged_after_s >= 1200 + 300, (
        f"Backup heater engaged after {engaged_after_s}s, before Tui had stalled for the 5 minute delay"
    )
