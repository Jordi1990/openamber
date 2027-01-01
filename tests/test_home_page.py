"""Home page and header (ui/home_page.h): which function is active, where its card is, and the header alerts.

Covers:
1. Without a demand both cards have the same size and no mode is shown.
2. Heating, cooling and hot water get the large card on the left.
3. Defrost and frost protection show a pill; frost protection does not show a mode.
4. The DHW card has the boost button; it is disabled while the heat pump is stopped or in error.
5. Without hot water the room setpoint (internal thermostat) or the graph takes its place.
6. The header has one alert with text; an error next to it shrinks to an icon. The clock shows the local time.
7. Texts composed in C++ follow the display language.
8. Heating curve compensation: badge next to the target, and the dialog that sets the same number as Home Assistant.
"""

import pytest

from helpers import advance_until_state, stop_heat_pump

LARGE_W = 620
EQUAL_W = 467


def _refresh(openamber):
    # The page redraws at most once per 100 ms.
    openamber.advance_time(ms=300)
    openamber.step()


def _x_width(openamber, widget):
    w = openamber.get_widget(widget)
    return w["x1"], w["x2"] - w["x1"] + 1


@pytest.fixture
def home(clean_system):
    openamber = clean_system
    openamber.click("nav_home")
    openamber.set_select("display_language_select", "Nederlands")
    openamber.set_switch("dhw_enabled_switch", True)
    openamber.advance_time(seconds=2, step_s=1)
    assert advance_until_state(openamber, "state_machine_state_main", "Heat/Cool", max_s=600)
    _refresh(openamber)
    yield openamber
    openamber.set_switch("heat_demand_switch", False)
    openamber.set_number("heat_curve_shift", 0)
    openamber.set_select("heat_mode_select", "Stooklijn")
    openamber.set_switch("cool_demand_switch", False)
    openamber.set_switch("dhw_boost_switch", False)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.set_switch("dhw_enabled_switch", True)
    openamber.set_climate("climate_controller", mode="OFF")  # a running heat action has a minimum run time
    openamber.set_select("thermostat_mode_select", "Extern")
    openamber.set_select("display_language_select", "Nederlands")
    openamber.set_sensor("error_register_2119_raw", 0.0)
    openamber.set_sensor("temperature_outside_ta", 7.0)
    openamber.advance_time(seconds=2, step_s=1)


def test_idle_shows_two_equal_cards(home):
    assert home.is_hidden("home_mode_group")
    assert home.is_hidden("home_flow_group")
    assert home.is_hidden("home_frost_pill")
    heat_x, heat_w = _x_width(home, "home_heat_card")
    dhw_x, dhw_w = _x_width(home, "dhw_tank_card")
    assert heat_w == dhw_w == EQUAL_W
    assert heat_x < dhw_x
    assert home.get_label("header_outdoor") == "7.0°C"


def test_heating_gets_the_large_card(home):
    home.set_switch("heat_demand_switch", True)
    _refresh(home)
    assert home.get_label("home_mode_text") == "Verwarmen"
    assert _x_width(home, "home_heat_card")[1] == LARGE_W
    assert home.get_label("home_heat_title") == "Verwarming"
    assert home.get_label("water_aanvoer_value") == "28.0°C"
    assert home.get_label("water_retour_value") == "25.0°C"

    assert home.is_hidden("home_defrost_pill")
    home.set_binary_sensor("defrost_active_sensor", True)
    _refresh(home)
    assert home.is_visible("home_defrost_pill")
    assert home.get_label("tile_defrost_state") == "Aan"


def test_cooling_shows_a_positive_difference(home):
    home.set_sensor("outlet_temperature_tuo", 18.0)
    home.set_sensor("inlet_temperature_tui", 21.0)
    home.set_switch("cool_demand_switch", True)
    home.advance_time(seconds=6, step_s=1)
    _refresh(home)
    assert home.get_label("home_mode_text") == "Koelen"
    assert home.get_label("home_heat_title") == "Koeling"
    assert home.get_label("water_delta_value") == "3.0°C"


def test_boost_button_and_large_dhw_card(home):
    home.set_sensor("dhw_temperature_tw_sensor", 48.0)
    assert home.click("dhw_boost_btn")
    assert advance_until_state(home, "state_machine_state_main", "DHW", max_s=300, step=5)
    _refresh(home)
    assert home.get_entity("dhw_boost_switch") is True
    assert home.get_label("home_mode_text") == "Tapwater"
    dhw_x, dhw_w = _x_width(home, "dhw_tank_card")
    assert dhw_w == LARGE_W
    assert dhw_x < _x_width(home, "home_heat_card")[0]
    assert home.is_visible("home_heat_paused")
    assert home.get_label("dhw_tank_target_value") == "Doel 55°"
    assert "Boost stoppen" in home.get_label("dhw_boost_btn_label")
    # The boost ends after 3 hours at the latest.
    assert home.get_label("home_boost_remaining").startswith("Nog max. 2:")

    assert home.click("dhw_boost_btn")
    _refresh(home)
    assert home.get_entity("dhw_boost_switch") is False
    assert home.is_hidden("home_boost_status")


def test_frost_protection_is_not_a_mode(home):
    home.set_sensor("temperature_outside_ta", 3.0)
    home.advance_time(seconds=312, step_s=4)
    _refresh(home)
    assert home.get_entity("frost_protection_stage1_active") is True
    assert home.is_visible("home_frost_pill")
    assert home.is_hidden("home_mode_group")
    assert home.get_label("tile_pump_state").endswith("%")

    home.set_switch("heat_demand_switch", True)
    _refresh(home)
    assert home.is_hidden("home_frost_pill"), "With a heat demand the page shows heating"


def test_without_dhw_room_setpoint_or_graph(home):
    home.set_switch("dhw_enabled_switch", False)
    _refresh(home)
    assert home.is_hidden("dhw_tank_card")
    assert home.is_visible("home_graph_card")
    assert home.is_hidden("home_room_card")

    home.set_select("thermostat_mode_select", "Intern")
    home.set_climate("climate_controller", mode="HEAT", target_temperature=20.5)
    _refresh(home)
    assert home.is_hidden("home_graph_card")
    assert home.is_visible("home_room_card")
    assert home.get_label("home_room_setpoint") == "20.5°C"
    home.click("home_room_inc")
    _refresh(home)
    assert home.get_label("home_room_setpoint") == "20.6°C"
    home.click("home_room_dec")
    home.click("home_room_dec")
    _refresh(home)
    assert home.get_label("home_room_setpoint") == "20.4°C"

    home.set_select("thermostat_mode_select", "Extern")
    _refresh(home)
    home.click("home_graph_card")
    home.step()
    assert home.is_visible("page_graph")
    home.click("nav_home")


def test_header_alerts(home):
    assert home.is_hidden("nav_status_error_btn")
    home.set_sensor("error_register_2119_raw", 4.0)
    home.advance_time(seconds=5, step_s=1)
    assert home.get_entity("error_active") is True
    assert home.is_visible("nav_status_error_btn")
    assert home.get_label("nav_status_error_label").startswith("Storing")
    assert home.is_disabled("dhw_boost_btn")

    stop_heat_pump(home)
    _refresh(home)
    assert home.is_visible("header_maintenance_badge")
    assert home.is_visible("nav_status_error_btn"), "The error stays visible next to the stop"
    assert home.is_hidden("nav_status_error_label")
    title, badge = home.get_widget("header_model_badge_label"), home.get_widget("header_maintenance_badge")
    assert badge["x1"] > title["x2"], "The alerts do not cover the model"

    home.set_sensor("error_register_2119_raw", 0.0)
    home.advance_time(seconds=5, step_s=1)
    home.press_button("controlled_stop_resume_button")
    assert advance_until_state(home, "state_machine_state_main", "Heat/Cool", max_s=300, step=5)
    _refresh(home)
    assert home.is_hidden("header_maintenance_badge")
    assert not home.is_disabled("dhw_boost_btn")


def test_header_clock(home):
    home.set_clock()
    home.advance_time(seconds=6, step_s=1)
    assert home.get_label("header_clock") == "12:00"


@pytest.mark.parametrize("language,mode,target,boost", [
    ("Deutsch", "Heizen", "Soll 50°", "Boost beenden"),
    ("English", "Heating", "Target 50°", "Stop boost"),
])
def test_composed_texts_follow_the_language(home, language, mode, target, boost):
    home.set_switch("heat_demand_switch", True)
    home.set_select("display_language_select", language)
    home.advance_time(seconds=1, step_s=0.2)
    _refresh(home)
    assert home.get_label("home_mode_text") == mode
    assert home.get_label("dhw_tank_target_value") == target
    home.set_switch("dhw_boost_switch", True)
    _refresh(home)
    assert boost in home.get_label("dhw_boost_btn_label")


def test_curve_compensation_badge_follows_the_number(home):
    assert home.is_hidden("home_curve_badge")
    assert home.is_visible("home_curve_btn")

    # As Home Assistant does it.
    home.set_number("heat_curve_shift", -2.5)
    _refresh(home)
    assert home.is_visible("home_curve_badge")
    assert home.get_label("home_curve_badge") == "-2.5°"

    # On the large card the badge stays inside the card, clear of the target.
    home.set_switch("heat_demand_switch", True)
    home.advance_time(seconds=10, step_s=2)
    _refresh(home)
    badge, target, card = (home.get_widget(w) for w in ("home_curve_badge", "water_aanvoer_target_value", "home_heat_card"))
    assert target["x2"] < badge["x1"] and badge["x2"] < card["x2"]

    # Without the heating curve there is nothing to shift.
    home.set_select("heat_mode_select", "Extern setpoint")
    _refresh(home)
    assert home.is_hidden("home_curve_badge")
    assert home.is_hidden("home_curve_btn")


def test_curve_compensation_dialog(home):
    before = home.get_entity("heat_curve_calculated_setpoint")
    home.click("home_curve_btn")
    assert home.is_visible("home_curve_dialog")
    assert home.get_label("home_curve_value") == "0°"
    for _ in range(3):
        home.click("home_curve_inc")
    assert home.get_label("home_curve_value") == "+3°"
    assert home.get_entity("heat_curve_shift") == 0, "only Toepassen changes the curve"

    home.click("home_curve_apply")
    home.advance_time(seconds=6, step_s=1)
    _refresh(home)
    assert home.is_hidden("home_curve_dialog")
    assert home.get_entity("heat_curve_shift") == 3
    assert home.get_entity("heat_curve_calculated_setpoint") == pytest.approx(before + 3, abs=0.1)
    assert home.get_label("home_curve_badge") == "+3°"

    # Closing it with a tap next to the dialog changes nothing; the limits are those of the number.
    home.click("home_curve_btn")
    for _ in range(12):
        home.click("home_curve_inc")
    assert home.get_label("home_curve_value") == "+10°"
    home.click("home_curve_dialog")
    assert home.is_hidden("home_curve_dialog")
    assert home.get_entity("heat_curve_shift") == 3

    home.click("home_curve_btn")
    home.click("home_curve_reset")
    _refresh(home)
    assert home.get_entity("heat_curve_shift") == 0
    assert home.is_hidden("home_curve_badge")
