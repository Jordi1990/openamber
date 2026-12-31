"""DHW boost (dhw_boost_switch): heat the tank now, e.g. before a long shower.

Covers:
1. Boost starts DHW although Tw is above the restart threshold, and outside the DHW schedule.
2. The DHW setpoint rises by dhw_boost_temperature_number while the boost is on.
3. The compressor runs at dhw_boost_compressor_mode, never below the normal (or winter) DHW power, and silent mode
   does not limit it.
4. The boost ends by itself once Tw reaches the boost setpoint, when DHW is switched off, or after the maximum time.
5. dhw_boost_backup_heater_switch switches the backup heater on as soon as the DHW pump has settled.
"""

import pytest


def _prepare(openamber, tw=48.0):
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_number("dhw_boost_temperature_number", 5.0)
    openamber.set_select("dhw_boost_compressor_mode", "Maximaal")
    openamber.set_switch("dhw_boost_backup_heater_switch", False)
    openamber.set_switch("dhw_boost_switch", False)
    openamber.set_sensor("temperature_outside_ta", 10.0)  # above the winter threshold: normal DHW power
    openamber.set_sensor("dhw_temperature_tw_sensor", tw)
    openamber.step(ms=100)


def _start_boost(openamber):
    openamber.set_switch("dhw_boost_switch", True)
    openamber.step(ms=100)
    # 3-way valve (60 s) + pump + compressor start
    openamber.advance_time(seconds=140, step_s=10)
    openamber.step(ms=100)


def test_dhw_boost_heats_above_restart_threshold_and_ends_at_boost_setpoint(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=48.0)

    # 48 °C is above setpoint - delta (45 °C): no regular DHW demand.
    assert openamber.get_entity("dhw_demand_active_sensor") is False
    assert float(openamber.get_entity("current_dhw_setpoint_sensor")) == 50.0

    openamber.set_switch("dhw_boost_switch", True)
    openamber.step(ms=100)
    assert float(openamber.get_entity("current_dhw_setpoint_sensor")) == 55.0, "Boost raises the setpoint by 5 °C"
    assert openamber.get_entity("dhw_demand_active_sensor") is True, "Boost starts DHW right away"

    openamber.advance_time(seconds=140, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("three_way_valve_dhw_switch") is True
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0

    # Above the normal setpoint the boost keeps heating.
    openamber.set_sensor("dhw_temperature_tw_sensor", 52.0)
    openamber.advance_time(seconds=30, step_s=5)
    assert openamber.get_entity("dhw_boost_switch") is True
    assert openamber.get_entity("dhw_demand_active_sensor") is True

    # Boost setpoint reached: the boost ends and the setpoint returns to normal.
    openamber.set_sensor("dhw_temperature_tw_sensor", 55.5)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_boost_switch") is False, "Boost ends once the boost setpoint is reached"
    assert float(openamber.get_entity("current_dhw_setpoint_sensor")) == 50.0
    assert openamber.get_entity("dhw_demand_active_sensor") is False

    openamber.advance_time(seconds=640, step_s=20)
    openamber.step(ms=100)
    assert int(openamber.get_entity("compressor_control_select") or 0) == 0


def test_dhw_boost_runs_outside_the_schedule(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=40.0)

    # Schedule on with no day enabled: no DHW at all without boost.
    days = ("monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday")
    saved = {day: openamber.get_entity(f"dhw_schedule_{day}_enabled_switch") for day in days}
    for day in days:
        openamber.set_switch(f"dhw_schedule_{day}_enabled_switch", False)
    openamber.set_switch("dhw_schedule_enabled_switch", True)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_demand_active_sensor") is False, "Outside the schedule there is no DHW demand"

    openamber.set_switch("dhw_boost_switch", True)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_demand_active_sensor") is True, "Boost heats outside the schedule"

    openamber.set_switch("dhw_boost_switch", False)
    openamber.step(ms=100)
    openamber.set_switch("dhw_schedule_enabled_switch", False)
    for day in days:
        openamber.set_switch(f"dhw_schedule_{day}_enabled_switch", bool(saved[day]))
    openamber.step(ms=100)


@pytest.mark.parametrize("normal_mode,boost_mode,expected_index", [
    ("Beperkt", "Verhoogd", 8),   # boost power above the normal power
    ("Hoog", "Laag", 9),          # boost never lowers the power
])
def test_dhw_boost_compressor_power(clean_system, normal_mode, boost_mode, expected_index):
    openamber = clean_system
    _prepare(openamber, tw=40.0)
    openamber.set_select("dhw_compressor_mode", normal_mode)
    openamber.set_select("dhw_boost_compressor_mode", boost_mode)
    openamber.step(ms=50)

    _start_boost(openamber)

    current_mode = int(openamber.get_entity("compressor_control_select") or 0)
    assert current_mode == expected_index, (
        f"Normal {normal_mode} with boost {boost_mode} should run at index {expected_index}, got {current_mode}"
    )

    openamber.set_switch("dhw_boost_switch", False)
    openamber.set_sensor("dhw_temperature_tw_sensor", 55.0)
    openamber.advance_time(seconds=640, step_s=20)


def test_dhw_boost_is_not_limited_by_silent_mode(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=40.0)
    openamber.set_select("dhw_compressor_mode", "Verhoogd")  # mode 8
    openamber.set_select("dhw_boost_compressor_mode", "Hoog")  # mode 9
    openamber.set_time("silent_mode_start_time", 0, 0, 0)
    openamber.set_time("silent_mode_end_time", 23, 59, 0)
    openamber.set_select("silent_mode_compressor_mode", "Laag")  # mode 3
    openamber.set_switch("silent_mode_enabled_switch", True)
    openamber.step(ms=50)
    assert openamber.get_entity("silent_mode_active_sensor") is True

    _start_boost(openamber)
    assert int(openamber.get_entity("compressor_control_select") or 0) == 9, "Boost power ignores silent mode"

    # Boost off during the run: silent mode limits the rest of the run again.
    # (after the DHW pump settle time, one step down per update)
    openamber.set_switch("dhw_boost_switch", False)
    openamber.advance_time(seconds=240, step_s=5)
    assert int(openamber.get_entity("compressor_control_select") or 0) == 3

    openamber.set_select("silent_mode_compressor_mode", "Gemiddeld")
    openamber.set_switch("silent_mode_enabled_switch", False)
    openamber.set_time("silent_mode_start_time", 23, 0, 0)
    openamber.set_time("silent_mode_end_time", 7, 0, 0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 55.0)
    openamber.advance_time(seconds=640, step_s=20)


def test_dhw_boost_with_backup_heater(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=40.0)
    openamber.set_switch("dhw_boost_backup_heater_switch", True)
    openamber.step(ms=50)

    _start_boost(openamber)
    # The DHW pump starts with the compressor and settles for 2 minutes first.
    openamber.advance_time(seconds=150, step_s=5)
    openamber.step(ms=100)

    assert openamber.get_entity("backup_heater_relay") is True, "Backup heater helps from the start of a boost run"
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "The compressor keeps running"

    # Boost setpoint reached: boost, backup heater and compressor stop.
    openamber.set_sensor("dhw_temperature_tw_sensor", 56.0)
    openamber.advance_time(seconds=640, step_s=20)
    openamber.step(ms=100)
    assert openamber.get_entity("dhw_boost_switch") is False
    assert openamber.get_entity("backup_heater_relay") is False
    assert int(openamber.get_entity("compressor_control_select") or 0) == 0


def test_dhw_boost_without_backup_heater_switch_keeps_element_off(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=40.0)
    openamber.set_number("dhw_backup_min_avg_rate", 0.0)  # no backup heater for slow heating either

    _start_boost(openamber)
    openamber.advance_time(seconds=60, step_s=5)
    assert openamber.get_entity("backup_heater_relay") is False

    openamber.set_switch("dhw_boost_switch", False)
    openamber.set_sensor("dhw_temperature_tw_sensor", 55.0)
    openamber.advance_time(seconds=640, step_s=20)


def test_dhw_boost_ends_when_dhw_is_disabled(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=48.0)

    openamber.set_switch("dhw_boost_switch", True)
    openamber.step(ms=100)
    openamber.set_switch("dhw_enabled_switch", False)
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("dhw_boost_switch") is False, "Switching DHW off ends the boost"

    openamber.set_switch("dhw_enabled_switch", True)
    openamber.advance_time(seconds=640, step_s=20)


def test_dhw_boost_ends_after_maximum_time(clean_system):
    openamber = clean_system
    _prepare(openamber, tw=48.0)
    openamber.set_number("dhw_backup_min_avg_rate", 0.0)

    _start_boost(openamber)
    assert openamber.get_entity("dhw_boost_switch") is True

    # Tw never reaches the boost setpoint: the boost ends after 3 hours.
    openamber.advance_time(seconds=2 * 3600 + 3000, step_s=60)
    assert openamber.get_entity("dhw_boost_switch") is True
    openamber.advance_time(seconds=900, step_s=30)
    assert openamber.get_entity("dhw_boost_switch") is False, "Boost ends after the maximum time"

    # The run finishes at the normal setpoint.
    openamber.set_sensor("dhw_temperature_tw_sensor", 50.5)
    openamber.advance_time(seconds=640, step_s=20)
    assert int(openamber.get_entity("compressor_control_select") or 0) == 0
