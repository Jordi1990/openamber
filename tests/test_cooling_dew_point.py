"""Dew point protection while cooling (cooling_dew_point_protection, default off): the cooling setpoint stays at or
above the room dew point + margin, the compressor stops when the supply still gets too close to the dew point, and
without a dew point there is no cooling. The humidity comes from the room temperature source."""

import math

import pytest
from helpers import advance_until_state


def dew_point(temperature, humidity):
    """Magnus formula with the constants of ESPHome's dew_point sensor."""
    alpha = math.log(humidity / 100) + 17.625 * temperature / (243.04 + temperature)
    return 243.04 * alpha / (17.625 - alpha)


def is_unknown(value):
    return value is None or (isinstance(value, float) and math.isnan(value))


def set_room(openamber, temperature, humidity):
    openamber.set_number("external_room_temperature", temperature)
    openamber.set_number("external_room_humidity", humidity)
    openamber.set_select("room_temperature_source_select", "Extern")
    openamber.advance_time(seconds=12, step_s=1)


def set_supply(openamber, temperature):
    openamber.set_sensor("current_water_temperature_tc_sensor", temperature)
    openamber.set_sensor("heat_cool_temperature_tc", temperature)
    openamber.set_sensor("outlet_temperature_tuo", temperature)
    openamber.set_sensor("inlet_temperature_tui", temperature + 2)
    openamber.step(ms=50)


def start_cooling(openamber):
    """Cooling setpoint 10 °C and a warm supply, until the compressor runs."""
    openamber.set_number("cooling_setpoint_number", 10)
    openamber.set_number("compressor_start_delta_cooling", 1.0)
    openamber.set_number("compressor_stop_delta_cooling", 5.0)
    set_supply(openamber, 24.0)
    openamber.advance_time(seconds=130, step_s=10)
    openamber.set_binary_sensor("external_cool_demand_wired", True)
    openamber.step(ms=100)
    assert openamber.get_entity("cool_demand_active_sensor") is True
    advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=1500, step=10)


def test_dew_point_follows_the_room_source(clean_system):
    openamber = clean_system
    openamber.advance_time(seconds=12, step_s=1)
    # The wired Tr sensor has no humidity.
    assert is_unknown(openamber.get_entity("effective_room_humidity"))
    assert is_unknown(openamber.get_entity("room_dew_point"))

    set_room(openamber, 24.0, 60)
    assert openamber.get_entity("effective_room_humidity") == pytest.approx(60, abs=0.5)
    assert openamber.get_entity("room_dew_point") == pytest.approx(dew_point(24, 60), abs=0.1)

    # A new value from Home Assistant is followed right away.
    openamber.set_number("external_room_humidity", 70)
    openamber.step(ms=200)
    assert openamber.get_entity("room_dew_point") == pytest.approx(dew_point(24, 70), abs=0.1)

    openamber.set_select("room_temperature_source_select", "Tr")
    openamber.advance_time(seconds=12, step_s=1)
    assert is_unknown(openamber.get_entity("room_dew_point"))


def test_dew_point_from_ble_sensor(clean_system):
    openamber = clean_system
    openamber.set_number("mock_ble_1_temperature", 22.0)
    openamber.set_number("mock_ble_1_humidity", 55.0)
    openamber.set_switch("ble_enabled_switch", True)
    openamber.set_select("room_temperature_source_select", "BLE 1")
    openamber.advance_time(seconds=25, step_s=1)
    assert openamber.get_entity("room_dew_point") == pytest.approx(dew_point(22, 55), abs=0.1)


def test_setpoint_floor(clean_system):
    openamber = clean_system
    set_room(openamber, 24.0, 60)
    openamber.set_number("cooling_setpoint_number", 10)
    openamber.set_binary_sensor("external_cool_demand_wired", True)
    openamber.advance_time(seconds=6, step_s=1)
    # Off (default): the configured setpoint.
    assert openamber.get_entity("current_setpoint") == pytest.approx(10, abs=0.05)
    assert is_unknown(openamber.get_entity("cooling_min_supply_temperature"))

    openamber.set_switch("cooling_dew_point_protection", True)
    openamber.step(ms=100)
    floor = dew_point(24, 60) + 2
    assert openamber.get_entity("cooling_min_supply_temperature") == pytest.approx(floor, abs=0.1)
    assert openamber.get_entity("current_setpoint") == pytest.approx(floor, abs=0.1)

    openamber.set_number("cooling_dew_point_margin", 3)
    openamber.step(ms=100)
    assert openamber.get_entity("current_setpoint") == pytest.approx(floor + 1, abs=0.1)

    # A setpoint above the floor is used as it is, also the external one.
    openamber.set_number("cooling_setpoint_number", 21)
    openamber.step(ms=100)
    assert openamber.get_entity("current_setpoint") == pytest.approx(21, abs=0.05)
    openamber.set_number("manual_setpoint", 20)
    openamber.set_select("cool_mode_select", "Extern setpoint")
    openamber.step(ms=100)
    assert openamber.get_entity("current_setpoint") == pytest.approx(20, abs=0.05)


def test_no_cooling_without_dew_point(clean_system):
    openamber = clean_system
    openamber.advance_time(seconds=12, step_s=1)
    openamber.set_binary_sensor("external_cool_demand_wired", True)
    openamber.step(ms=150)
    assert openamber.get_entity("cool_demand_active_sensor") is True
    assert openamber.get_entity("cooling_blocked_no_dew_point") is False

    openamber.set_switch("cooling_dew_point_protection", True)
    openamber.step(ms=200)
    assert openamber.get_entity("cooling_blocked_no_dew_point") is True
    assert openamber.get_entity("cool_demand_active_sensor") is False

    set_room(openamber, 24.0, 60)
    assert openamber.get_entity("cooling_blocked_no_dew_point") is False
    assert openamber.get_entity("cool_demand_active_sensor") is True


def test_compressor_stops_close_to_the_dew_point(clean_system):
    openamber = clean_system
    set_room(openamber, 24.0, 60)
    openamber.set_switch("cooling_dew_point_protection", True)
    start_cooling(openamber)
    dew = dew_point(24, 60)

    # In the upper half of the margin: below the setpoint, but no stop.
    set_supply(openamber, dew + 1.3)
    openamber.advance_time(seconds=90, step_s=5)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"

    # A short dip into the lower half does not stop it, a lasting one does, within the minimum on time.
    set_supply(openamber, dew + 0.7)
    openamber.advance_time(seconds=30, step_s=5)
    set_supply(openamber, dew + 1.3)
    openamber.advance_time(seconds=10, step_s=5)
    set_supply(openamber, dew + 0.7)
    openamber.advance_time(seconds=45, step_s=5)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"
    openamber.advance_time(seconds=25, step_s=5)
    assert int(openamber.get_entity("compressor_control_select") or 0) == 0
    assert openamber.get_entity("error_active") is False

    # The demand stays, and cooling starts again once the water is warm enough.
    assert openamber.get_entity("cool_demand_active_sensor") is True
    set_supply(openamber, 24.0)
    advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=2500, step=10)


def test_protection_off_keeps_cooling(clean_system):
    openamber = clean_system
    set_room(openamber, 24.0, 60)
    start_cooling(openamber)
    set_supply(openamber, dew_point(24, 60) - 2)
    openamber.advance_time(seconds=120, step_s=5)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"


def test_dew_point_settings_page(clean_system):
    openamber = clean_system
    openamber.advance_time(seconds=12, step_s=1)
    openamber.click("set_cool_dew_protection_switch_ui")
    openamber.step(ms=200)
    assert openamber.get_entity("cooling_dew_point_protection") is True
    assert openamber.get_label("set_cool_dew_point_sub") == "Geen vochtmeting: koelen geblokkeerd"
    assert openamber.get_label("set_cool_room_humidity_val") == "Geen meting"

    set_room(openamber, 24.0, 60)
    dew = dew_point(24, 60)
    assert openamber.get_label("set_cool_room_humidity_val") == "60%"
    assert openamber.get_label("set_cool_dew_point_val") == f"{dew:.1f}°C"
    assert openamber.get_label("set_cool_dew_point_sub") == f"Minimale aanvoer bij koelen: {dew + 2:.1f}°C"

    openamber.click("set_cool_dew_margin_inc")
    openamber.step(ms=200)
    assert openamber.get_entity("cooling_dew_point_margin") == pytest.approx(2.5)
    assert openamber.get_label("set_cool_dew_margin_val") == "2.5°C"

    # Changes from Home Assistant show on the display.
    openamber.set_switch("cooling_dew_point_protection", False)
    openamber.step(ms=200)
    assert openamber.get_label("set_cool_dew_point_sub") == "Beveiliging uit: geen ondergrens"
