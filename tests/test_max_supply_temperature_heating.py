"""Maximum supply temperature per zone during space heating (hard limit, e.g. to protect floor heating).

"Maximale aanvoertemperatuur zone 1/2" (max_supply_temperature_zone1/2, default 50 °C), like the original controller:

- zone 1 without mixing valve (supply Tc): above the maximum the compressor stops, also within its minimum on time,
  without an error. It does not start again until Tc is 2 °C below the maximum;
- a zone with a mixing valve (supply Tv1/Tv2): above the maximum its mixing valve closes to its minimum position,
  until the zone supply is 2 °C below the maximum; the compressor keeps running for the other zone;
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
    openamber = clean_system
    start_space_heating(openamber, tc=38.0, target=44.0)
    assert _compressor_level(openamber) > 0

    # Above the maximum well within the minimum on time: the compressor stops anyway.
    _set_supply(openamber, 51.0)
    _advance(openamber, 30)
    assert _compressor_level(openamber) == 0, "Compressor must stop above the maximum supply temperature"
    assert openamber.get_entity("state_machine_state_heat_cool") != "Compressor running"
    assert openamber.get_entity("error_active") is False, "The maximum is a limit, not an error"

    # Still within 2 °C of the maximum: no restart, also after the minimum off time.
    _set_supply(openamber, 49.0)
    _advance(openamber, 400, step_s=10)
    assert _compressor_level(openamber) == 0, "No restart until 2 °C below the maximum"

    # Cooled down below the start temperature: heating starts again.
    _set_supply(openamber, 40.0)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=900)
    assert _compressor_level(openamber) > 0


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

    # Within 2 °C of the maximum the valve stays closed, below it the regular control returns.
    openamber.set_sensor("heat_cool_temperature_tv2", 39.0)
    _advance(openamber, 10, step_s=1)
    assert int(openamber.get_entity("mixing_valve_zone2_output")) == 15
    openamber.set_sensor("heat_cool_temperature_tv2", 37.0)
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
