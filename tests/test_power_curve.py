"""Power curves: maximum compressor frequency per outdoor temperature (heating, cooling, DHW).

The curve value is interpolated linearly between its 5 points (flat outside them), turned into the highest level
whose frequency in the table stays within it, and only recalculated after Ta moved 1 K. The EEBUS power estimate
follows the heating curve level, which gives a quick read of the level without running the compressor.
"""

import pytest
from helpers import set_power_curve, set_power_option

# Amber 120 power table (W) per level 0..10: every level has its own value.
AMBER_120_MODEL_ID = 15.0
AMBER_120_W = [0.0, 986.0, 1161.0, 1314.0, 1650.0, 1744.0, 1931.0, 2086.0, 2304.0, 2490.0, 2646.0]

HEAT_TA = [-10, 0, 7, 12, 18]
HEAT_HZ = [90, 79, 63, 43, 36]


def heating_curve_level(openamber, ta):
    """Set Ta and read the heating curve level from the EEBUS power estimate (Amber 120 table)."""
    openamber.set_sensor("temperature_outside_ta", ta)
    openamber.step(ms=50)
    estimate = openamber.eebus_power_estimate()
    assert estimate in AMBER_120_W, f"Unexpected power estimate {estimate} W at Ta {ta}"
    return AMBER_120_W.index(estimate)


@pytest.fixture
def amber_120(clean_system):
    openamber = clean_system
    openamber.set_sensor("model_identification_1", AMBER_120_MODEL_ID)
    # Ta far away from all values used below, so the curve follows the next Ta at once.
    openamber.set_sensor("temperature_outside_ta", -30.0)
    openamber.step(ms=50)
    yield openamber
    openamber.set_sensor("model_identification_1", 150.0)
    set_power_option(openamber, "heat", "Maximaal")
    openamber.set_sensor("temperature_outside_ta", 10.0)
    openamber.step(ms=50)


@pytest.mark.parametrize("ta,expected_level", [
    (-15.0, 10),  # below the first point: 90 Hz
    (3.5, 6),     # 79 + 0.5 * (63 - 79) = 71 Hz -> 63 Hz (level 6)
    (9.5, 4),     # 63 + 0.5 * (43 - 63) = 53 Hz -> 43 Hz (level 4)
    (25.0, 3),    # above the last point: 36 Hz (level 3)
])
def test_heating_curve_interpolates_between_points(amber_120, ta, expected_level):
    openamber = amber_120
    assert set_power_curve(openamber, "heat", HEAT_HZ, HEAT_TA)
    assert heating_curve_level(openamber, ta) == expected_level


def test_heating_curve_points_in_any_order(amber_120):
    """The points are sorted by Ta, so the order in which they are entered does not matter."""
    openamber = amber_120
    order = [3, 0, 4, 1, 2]
    assert set_power_curve(openamber, "heat", [HEAT_HZ[i] for i in order], [HEAT_TA[i] for i in order])
    assert heating_curve_level(openamber, 3.5) == 6
    assert heating_curve_level(openamber, 9.5) == 4


def test_heating_curve_follows_ta_with_hysteresis(amber_120):
    """At 7 °C the curve gives 63 Hz (level 6), from about 7.5 °C less than 63 Hz (level 5). A Ta change of less
    than 1 K keeps the level; the curve follows once Ta moved 1 K."""
    openamber = amber_120
    assert set_power_curve(openamber, "heat", HEAT_HZ, HEAT_TA)
    assert heating_curve_level(openamber, 7.0) == 6
    assert heating_curve_level(openamber, 7.6) == 6, "0.6 K change must not move the limit"
    assert heating_curve_level(openamber, 8.0) == 5, "1 K change must move the limit (59 Hz)"
    assert heating_curve_level(openamber, 7.4) == 5, "0.6 K back must not move the limit"
    assert heating_curve_level(openamber, 6.9) == 6, "1.1 K back must move the limit (63.4 Hz)"


def test_heating_curve_change_applies_at_once(amber_120):
    openamber = amber_120
    assert set_power_curve(openamber, "heat", 90)
    assert heating_curve_level(openamber, 10.0) == 10
    assert set_power_curve(openamber, "heat", 43)
    openamber.step(ms=50)
    assert AMBER_120_W.index(openamber.eebus_power_estimate()) == 4


def test_dhw_runs_at_interpolated_curve_level(clean_system):
    """DHW at Ta 3 °C between the points 0 °C / 90 Hz and 5 °C / 72 Hz: 79.2 Hz -> 79 Hz (level 8)."""
    openamber = clean_system
    assert set_power_curve(openamber, "dhw", [90, 90, 72, 43, 43], [-10, 0, 5, 6, 15])
    openamber.set_sensor("temperature_outside_ta", 3.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=50)

    openamber.advance_time(seconds=400, step_s=20)
    openamber.step(ms=50)

    assert openamber.get_entity("state_machine_state_dhw") == "Compressor running"
    assert int(openamber.get_entity("compressor_control_select") or 0) == 8


def test_cooling_runs_at_interpolated_curve_level(clean_system):
    """Cooling at Ta 28 °C between 25 °C / 55 Hz and 30 °C / 36 Hz: 43.6 Hz -> 43 Hz (cooling level 5)."""
    openamber = clean_system
    openamber.set_select("thermostat_mode_select", "Extern")
    openamber.set_select("cool_mode_select", "Intern setpoint")
    openamber.set_number("cooling_setpoint_number", 18.0)
    openamber.set_climate("pid_cool_temperature_control", target_temperature=18.0)
    assert set_power_curve(openamber, "cool", [55, 55, 36, 36, 36], [20, 25, 30, 35, 40])
    openamber.set_switch("cool_demand_switch", True)
    openamber.set_sensor("current_water_temperature_tc_sensor", 28.0)
    openamber.set_sensor("heat_cool_temperature_tc", 28.0)
    openamber.set_sensor("outlet_temperature_tuo", 28.0)
    openamber.set_sensor("inlet_temperature_tui", 30.0)
    openamber.set_sensor("temperature_outside_ta", 28.0)
    openamber.step(ms=50)

    openamber.advance_time(seconds=900, step_s=30)
    openamber.advance_time(seconds=330, step_s=10)
    # Cooling soft-starts at level 1 and climbs one level per 300 s.
    openamber.advance_time(seconds=1500, step_s=30)
    openamber.step(ms=50)

    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"
    assert int(openamber.get_entity("compressor_control_select")) == 5
    openamber.set_switch("cool_demand_switch", False)
    openamber.step(ms=50)


def test_power_curve_pages_show_and_edit_points(clean_system):
    """The Vermogenscurve tile under Verwarmen opens the shared curve page for heating; a point button opens the
    point page, whose step buttons change that point of the heating curve."""
    openamber = clean_system
    assert set_power_curve(openamber, "heat", HEAT_HZ, HEAT_TA)
    openamber.set_sensor("temperature_outside_ta", 3.5)
    openamber.step(ms=50)
    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    assert openamber.click("stab_heating")
    openamber.step(ms=100)
    assert openamber.click("heating_stab_power_curve")
    openamber.step(ms=200)

    assert openamber.get_widget("power_curve_title").get("text") == "Verwarmen"
    assert openamber.get_widget("power_curve_point_1_ta").get("text") == "-10°C"
    assert openamber.get_widget("power_curve_point_2_hz").get("text") == "79 Hz"
    assert openamber.get_widget("power_curve_x_max").get("text") == "18°C"
    assert openamber.get_widget("power_curve_now").get("text") == "Nu: 71 Hz (3.5°C)"

    assert openamber.click("power_curve_point_2_btn")
    openamber.step(ms=200)
    assert openamber.get_widget("power_curve_point_title").get("text") == "Verwarmen - P2"
    assert openamber.get_widget("power_curve_point_ta_val").get("text") == "0°C"
    assert openamber.get_widget("power_curve_point_hz_val").get("text") == "79 Hz"

    assert openamber.click("power_curve_point_hz_dec")
    openamber.step(ms=100)
    assert float(openamber.get_entity("power_curve_heat_hz_2")) == 78.0
    assert openamber.get_widget("power_curve_point_hz_val").get("text") == "78 Hz"
    assert openamber.click("power_curve_point_ta_inc")
    openamber.step(ms=100)
    assert float(openamber.get_entity("power_curve_heat_ta_2")) == 1.0
    assert openamber.get_widget("power_curve_point_2_ta").get("text") == "1°C"

    # The cooling tile shows the cooling curve on the same page.
    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    assert openamber.click("stab_cooling")
    openamber.step(ms=100)
    assert openamber.click("cooling_stab_power_curve")
    openamber.step(ms=200)
    assert openamber.get_widget("power_curve_title").get("text") == "Koelen"
    assert openamber.get_widget("power_curve_point_1_ta").get("text") == "20°C"


@pytest.mark.parametrize("tile,curve,ta,hz,expected", [
    ("heating", "heat", 16.0, 90, "Nu: 74 Hz (16.0°C) - Vaste grens"),
    ("heating", "heat", 16.0, 43, "Nu: 43 Hz (16.0°C)"),
    ("cooling", "cool", 21.0, 82, "Nu: 56 Hz (21.0°C) - Vaste grens"),
    ("dhw", "dhw", 26.0, 90, "Nu: 43 Hz (26.0°C) - Vaste grens"),
    ("heating", "heat", 50.0, 90, "Nu: 20 Hz (50.0°C) - Vaste grens"),
])
def test_power_curve_page_shows_limit_that_applies(clean_system, tile, curve, ta, hz, expected):
    """A curve above the fixed limit per outdoor temperature does not raise it: the page shows the lowest."""
    openamber = clean_system
    assert set_power_curve(openamber, curve, hz)
    openamber.set_switch("dhw_enabled_switch", True)
    openamber.set_sensor("temperature_outside_ta", ta)
    openamber.step(ms=50)
    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    assert openamber.click(f"stab_{tile}")
    openamber.step(ms=100)
    assert openamber.click(f"{tile}_stab_power_curve")
    openamber.step(ms=200)
    assert openamber.get_widget("power_curve_now").get("text") == expected


def test_curve_above_fixed_limit_does_not_raise_compressor(clean_system):
    """DHW with a flat 90 Hz curve at Ta 16 °C runs at the fixed limit of 74 Hz: level 7 (72 Hz)."""
    openamber = clean_system
    assert set_power_curve(openamber, "dhw", 90)
    openamber.set_sensor("temperature_outside_ta", 16.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=50)
    openamber.advance_time(seconds=400, step_s=20)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_dhw") == "Compressor running"
    assert int(openamber.get_entity("compressor_control_select") or 0) == 7
