"""Home Assistant sensors as source (ha_sensor/ha_sensor.h) with the simulated Home Assistant of
mock/ha_mock.yaml. On the device the user picks the sensors in the device wizard of Home Assistant;
in the simulator the text entities mock_ha_wizard_room_temperature and mock_ha_wizard_outdoor_humidity
stand for those picks. sensor.woonkamer_temperatuur (°C) can then be the room temperature source and
sensor.buiten_luchtvochtigheid (%) the outdoor humidity source of the custom defrost, both with the
option "Home Assistant". Settings -> Connectiviteit -> Home Assistant only shows the chosen sensors."""

import math

import pytest

ROOM_SENSOR = "sensor.woonkamer_temperatuur"
HUMIDITY_SENSOR = "sensor.buiten_luchtvochtigheid"


def _is_nan(value):
    return value is None or (isinstance(value, float) and math.isnan(value))


def _choose(openamber, role, entity_id):
    """Pick an entity in the simulated wizard (role: room_temperature or outdoor_humidity)."""
    openamber.set_text(f"mock_ha_wizard_{role}", entity_id)
    # The mock sends its states every 5 s; effective_room_temperature updates every 10 s.
    openamber.advance_time(seconds=15, step_s=1)


def test_ha_room_temperature_source(clean_system):
    openamber = clean_system
    tr = openamber.get_entity("room_temperature")

    _choose(openamber, "room_temperature", ROOM_SENSOR)
    # Choosing the sensor alone does not change the source.
    assert openamber.get_entity("room_temperature_source_select") == "Tr"
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(tr, abs=0.05)

    # The chosen sensor is offered in the room temperature source dropdown (Tr + HA).
    openamber.set_dropdown("ble_source_dropdown", 1)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("room_temperature_source_select") == "Home Assistant"
    assert openamber.get_widget("ble_source_dropdown")["text"] == "HA: Woonkamer temperatuur"
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(20.5, abs=0.05)

    # A new value in Home Assistant is followed.
    openamber.set_number("mock_ha_temperature", 22.3)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(22.3, abs=0.05)

    # Another sensor picked in the wizard: its values from then on (this one does not exist in HA).
    _choose(openamber, "room_temperature", "sensor.slaapkamer_temperatuur")
    assert _is_nan(openamber.get_entity("effective_room_temperature"))
    # The entity ID until HA sent a name, cut to fit the dropdown.
    assert openamber.get_widget("ble_source_dropdown")["text"] == "HA: sensor.slaapkamer_tempera..."

    # Back to the wired sensor in the dropdown.
    openamber.set_dropdown("ble_source_dropdown", 0)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("room_temperature_source_select") == "Tr"
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(tr, abs=0.05)


def test_ha_source_kept_without_chosen_sensor(clean_system):
    """After a reboot Home Assistant only sends the wizard's picks once connected: the source stays
    Home Assistant meanwhile, and H01 follows only when nothing arrives within the timeout."""
    openamber = clean_system
    openamber.set_select("thermostat_mode_select", "Intern")
    openamber.set_select("room_temperature_source_select", "Home Assistant")
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("room_temperature_source_select") == "Home Assistant"
    assert openamber.get_widget("ble_source_dropdown")["text"] == "Home Assistant"
    assert _is_nan(openamber.get_entity("effective_room_temperature"))

    # The pick arrives: the value follows.
    _choose(openamber, "room_temperature", ROOM_SENSOR)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(20.5, abs=0.05)
    assert openamber.get_entity("error_flag_h01") is False


def test_ha_room_sensor_missing_raises_h01(clean_system):
    openamber = clean_system
    openamber.set_select("thermostat_mode_select", "Intern")
    _choose(openamber, "room_temperature", ROOM_SENSOR)
    openamber.set_select("room_temperature_source_select", "Home Assistant")
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(20.5, abs=0.05)
    assert openamber.get_entity("error_flag_h01") is False

    # Home Assistant disconnected: the last value is kept for 10 minutes, then H01.
    openamber.set_switch("mock_ha_connected", False)
    openamber.advance_time(seconds=9 * 60, step_s=10)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(20.5, abs=0.05)
    assert openamber.get_entity("error_flag_h01") is False
    openamber.advance_time(seconds=2 * 60, step_s=10)
    assert _is_nan(openamber.get_entity("effective_room_temperature"))
    assert openamber.get_entity("error_flag_h01") is True
    assert openamber.get_entity("room_temperature_source_select") == "Home Assistant"

    # Connected again: the value returns and H01 clears.
    openamber.set_switch("mock_ha_connected", True)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(20.5, abs=0.05)
    assert openamber.get_entity("error_flag_h01") is False

    # The sensor itself unavailable in Home Assistant: also H01 after 10 minutes.
    openamber.set_number("mock_ha_temperature", -100)
    openamber.advance_time(seconds=11 * 60, step_s=10)
    assert openamber.get_entity("error_flag_h01") is True
    openamber.set_number("mock_ha_temperature", 19.0)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(19.0, abs=0.05)
    assert openamber.get_entity("error_flag_h01") is False


def test_ha_unknown_entity_raises_h01_after_timeout(clean_system):
    openamber = clean_system
    openamber.set_select("thermostat_mode_select", "Intern")
    # An entity Home Assistant does not have never gets a state.
    _choose(openamber, "room_temperature", "sensor.bestaat_niet")
    openamber.set_select("room_temperature_source_select", "Home Assistant")
    openamber.advance_time(seconds=9 * 60, step_s=10)
    assert openamber.get_entity("error_flag_h01") is False
    openamber.advance_time(seconds=2 * 60, step_s=10)
    assert openamber.get_entity("error_flag_h01") is True


def test_ha_outdoor_humidity_source(clean_system):
    openamber = clean_system
    _choose(openamber, "room_temperature", ROOM_SENSOR)
    _choose(openamber, "outdoor_humidity", HUMIDITY_SENSOR)

    # Only the humidity sensor is offered as outdoor humidity source (Geen + HA).
    openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 1)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("outdoor_humidity_source_select") == "Home Assistant"
    assert openamber.get_widget("set_custom_defrost_humidity_source_dd")["text"] == "HA: Buiten luchtvochtigheid"
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(90.0, abs=0.5)

    openamber.set_number("mock_ha_humidity", 75.0)
    openamber.advance_time(seconds=10, step_s=1)
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(75.0, abs=0.5)

    # Unavailable in Home Assistant: the last value for 10 minutes, then no value.
    openamber.set_number("mock_ha_humidity", -100)
    openamber.advance_time(seconds=11 * 60, step_s=10)
    assert _is_nan(openamber.get_entity("outdoor_humidity"))

    # Geen in the dropdown: no source and no value.
    openamber.set_number("mock_ha_humidity", 80.0)
    openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 0)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("outdoor_humidity_source_select") == "Geen"
    assert _is_nan(openamber.get_entity("outdoor_humidity"))


def test_ha_connectivity_page_shows_chosen_sensors(clean_system):
    openamber = clean_system
    openamber.click("nav_settings")
    openamber.click("conn_stab_home_assistant")
    openamber.advance_time(seconds=3, step_s=1)
    assert openamber.get_label("ha_status_label") == "Verbonden"
    assert openamber.is_hidden("ha_linked_row_0")
    assert openamber.is_hidden("ha_linked_row_1")
    assert openamber.get_label("ha_linked_title") == "Nog geen sensoren gekoppeld (0/2)"

    _choose(openamber, "room_temperature", ROOM_SENSOR)
    openamber.set_select("room_temperature_source_select", "Home Assistant")
    openamber.advance_time(seconds=3, step_s=1)
    assert openamber.is_visible("ha_linked_row_0")
    assert openamber.is_hidden("ha_linked_row_1")
    label = openamber.get_label("ha_linked_label_0")
    assert label == f"HA: Woonkamer temperatuur  |  ruimtetemperatuur\n{ROOM_SENSOR}   |   20.5 °C"
    assert openamber.get_label("ha_linked_title") == "Gekoppelde sensoren (1/2)"

    # Chosen in the wizard but not as source.
    _choose(openamber, "outdoor_humidity", HUMIDITY_SENSOR)
    assert openamber.is_visible("ha_linked_row_1")
    assert openamber.get_label("ha_linked_label_1") == (
        f"HA: Buiten luchtvochtigheid  |  buitenvochtigheid\n{HUMIDITY_SENSOR}   |   90%   |   geen bron")

    openamber.set_switch("mock_ha_connected", False)
    openamber.advance_time(seconds=3, step_s=1)
    assert openamber.get_label("ha_status_label") == "Niet verbonden"
    assert "Home Assistant niet verbonden" in openamber.get_label("ha_linked_label_0")
