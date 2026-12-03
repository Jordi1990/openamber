"""Maximum supply temperature per zone during space heating (hard limit, e.g. to protect floor heating).

"Maximale aanvoertemperatuur zone 1/2" (max_supply_temperature_zone1/2, default 50 °C), like the original controller:

- zone 1 without mixing valve (supply Tc): above the maximum the compressor stops, also within its minimum on time,
  without an error. It does not start again until Tc is 2 °C below the maximum;
- a zone with a mixing valve (supply Tv1/Tv2): above the maximum its mixing valve closes to its minimum position,
  while the zone supply is above the maximum, then the regular control returns; the compressor keeps running for the
  other zone;
- exactly at the maximum nothing happens.

The same zone 1 maximum is used during DHW for the 3-way valve check (test_three_way_valve_max_supply_temperature.py).
"""

from helpers import advance_until_state, start_space_heating


def _advance(openamber, seconds, step_s=5):
    openamber.advance_time(seconds=seconds, step_s=step_s)
    openamber.step(ms=50)


def _set_supply(openamber, tc):
    openamber.set_sensor("heat_cool_temperature_tc", tc)
    openamber.set_sensor("outlet_temperature_tuo", tc + 1.0)
    openamber.set_sensor("inlet_temperature_tui", tc - 2.0)
    openamber.step(ms=50)


def _compressor_level(openamber):
    return int(openamber.get_entity("compressor_control_select") or 0)


def test_zone1_above_maximum_stops_the_compressor_without_error(clean_system):
    """The maximum (40 °C) is below the regular start temperature (target 44 - start delta 2 = 42 °C), so only the
    2 °C hysteresis of the maximum can hold the restart between 38 and 40 °C."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    start_space_heating(openamber, tc=35.0, target=44.0)
    assert _compressor_level(openamber) > 0

    # Above the maximum well within the minimum on time: the compressor stops anyway.
    _set_supply(openamber, 41.0)
    _advance(openamber, 30)
    assert _compressor_level(openamber) == 0, "Compressor must stop above the maximum supply temperature"
    assert openamber.get_entity("state_machine_state_heat_cool") != "Compressor running"
    assert openamber.get_entity("error_active") is False, "The maximum is a limit, not an error"

    # Within 2 °C of the maximum: no restart, also after the minimum off time, although Tc is below 42 °C.
    _set_supply(openamber, 39.0)
    _advance(openamber, 400, step_s=10)
    assert _compressor_level(openamber) == 0, "No restart until 2 °C below the maximum"

    # Below the release point: heating starts again with the next pump interval cycle (15 min) and the start sequence.
    _set_supply(openamber, 37.0)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=1800, step=5), (
        f"No restart below the release point (state: {openamber.get_entity('state_machine_state_heat_cool')})"
    )
    assert _compressor_level(openamber) > 0


def test_zone1_above_maximum_ends_the_soft_start(clean_system):
    """The maximum also stops the compressor during its soft start."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    openamber.set_select("thermostat_mode_select", "Extern")
    openamber.set_select("heat_mode_select", "Extern setpoint")
    openamber.set_number("manual_setpoint", 44.0)
    openamber.set_climate("pid_heat_temperature_control", target_temperature=44.0)
    openamber.set_number("compressor_start_delta_heating", 2.0)
    openamber.set_number("backup_heater_degmin_threshold", 9999.0)
    _set_supply(openamber, 35.0)
    openamber.set_switch("heat_demand_switch", True)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor softstart", max_s=1800, step=5), (
        f"Never reached the soft start (state: {openamber.get_entity('state_machine_state_heat_cool')})"
    )

    _set_supply(openamber, 41.0)
    _advance(openamber, 20)
    assert _compressor_level(openamber) == 0, "Compressor must stop during the soft start above the maximum"
    assert openamber.get_entity("error_active") is False


def test_zone1_exactly_at_maximum_keeps_running(clean_system):
    openamber = clean_system
    start_space_heating(openamber, tc=38.0, target=44.0)
    # Stop delta 10 °C, so the regular overshoot stop does not interfere at 50 °C.
    openamber.set_number("compressor_stop_delta_heating", 10.0)
    _set_supply(openamber, 50.0)
    _advance(openamber, 120)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"
    assert _compressor_level(openamber) > 0


def test_zone1_higher_maximum_allows_a_hotter_supply(clean_system):
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 60.0)
    start_space_heating(openamber, tc=38.0, target=44.0)
    openamber.set_number("compressor_stop_delta_heating", 10.0)
    _set_supply(openamber, 53.0)
    _advance(openamber, 120)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"


def _setup_two_mixed_zones(openamber):
    """Zone 1 at 25 °C (mixing), zone 2 at 35 °C (valve open), both with demand and a mixing valve."""
    openamber.set_switch("mixing_valve_zone1_enabled", True)
    openamber.set_switch("mixing_valve_zone2_enabled", True)
    openamber.set_number("mixing_valve_zone1_min_position", 20.0)
    openamber.set_number("mixing_valve_zone1_max_position", 75.0)
    openamber.set_number("mixing_valve_zone2_min_position", 15.0)
    openamber.set_number("mixing_valve_zone2_max_position", 85.0)
    openamber.set_select("heat_mode_select", "Stooklijn")
    for anchor in ("m10", "0", "p5", "p10", "p15"):
        openamber.set_number(f"heat_curve_{anchor}", 25.0)
        openamber.set_number(f"heat_curve_z2_{anchor}", 35.0)
    openamber.set_sensor("heat_cool_temperature_tv1", 25.0)
    openamber.set_sensor("heat_cool_temperature_tv2", 33.0)
    openamber.set_switch("heat_demand_zone_2_switch", True)
    start_space_heating(openamber, tc=30.0, use_curve=True)
    _advance(openamber, 10, step_s=1)


def test_zone2_mixing_valve_closes_above_its_maximum(clean_system):
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone2", 40.0)
    _setup_two_mixed_zones(openamber)
    assert int(openamber.get_entity("mixing_valve_zone2_output")) == 85, "Zone 2 has the highest setpoint: open"

    openamber.set_sensor("heat_cool_temperature_tv2", 41.0)
    _advance(openamber, 10, step_s=1)
    assert int(openamber.get_entity("mixing_valve_zone2_output")) == 15, "Zone 2 above its maximum: valve closed"
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running", "Zone 1 keeps heating"
    assert openamber.get_entity("error_active") is False

    # Back at or below the maximum: the regular control returns.
    openamber.set_sensor("heat_cool_temperature_tv2", 39.0)
    _advance(openamber, 10, step_s=1)
    assert int(openamber.get_entity("mixing_valve_zone2_output")) == 85


def test_zone1_mixing_valve_closes_and_compressor_keeps_running(clean_system):
    """With a mixing valve in zone 1 its maximum applies to Tv1: the valve closes, Tc may be hotter for zone 2."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    _setup_two_mixed_zones(openamber)
    openamber.set_sensor("heat_cool_temperature_tv1", 41.0)
    _advance(openamber, 10, step_s=1)
    assert int(openamber.get_entity("mixing_valve_zone1_output")) == 20, "Zone 1 above its maximum: valve closed"
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"
    assert _compressor_level(openamber) > 0


def test_zone1_above_maximum_stops_the_backup_heater(clean_system):
    """Emergency mode heats with the backup heater alone: above the zone 1 maximum it switches off without waiting
    for the regular backup heater stop temperature, and does not start again above the maximum."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    assert openamber.set_switch("emergency_mode_enabled", True)
    openamber.set_select("thermostat_mode_select", "Extern")
    openamber.set_select("heat_mode_select", "Extern setpoint")
    openamber.set_number("manual_setpoint", 45.0)
    openamber.set_climate("pid_heat_temperature_control", target_temperature=45.0)
    openamber.set_number("compressor_start_delta_heating", 2.0)
    openamber.set_sensor("temperature_outside_ta", -5.0)
    _set_supply(openamber, 30.0)
    openamber.set_switch("heat_demand_switch", True)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Backup heater running", max_s=1800, step=5), (
        f"Backup heater never started (state: {openamber.get_entity('state_machine_state_heat_cool')})"
    )
    assert openamber.get_entity("backup_heater_relay") is True

    # Above the maximum, well below the backup heater stop temperature (target 45 °C + stop delta).
    _set_supply(openamber, 41.0)
    _advance(openamber, 10, step_s=1)
    assert openamber.get_entity("backup_heater_relay") is False, "Backup heater must stop above the maximum"
    assert openamber.get_entity("error_active") is False

    _advance(openamber, 300, step_s=10)
    assert openamber.get_entity("backup_heater_relay") is False, "No restart above the maximum"
