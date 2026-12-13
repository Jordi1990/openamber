"""Source "Extern": the room temperature and the outdoor humidity of the custom defrost come from the
number entities external_room_temperature and external_outdoor_humidity, which Home Assistant fills
(ble/ble_common.yaml). The value is used as it is, without a timeout."""

import pytest


def test_external_room_temperature_source(clean_system):
    openamber = clean_system
    tr = openamber.get_entity("room_temperature")
    openamber.set_number("external_room_temperature", 21.5)
    openamber.advance_time(seconds=15, step_s=1)
    # A value alone does not change the source.
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(tr, abs=0.05)

    # Without paired BLE sensors the dropdown is Tr + Extern.
    openamber.set_dropdown("room_temperature_source_dd", 1)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("room_temperature_source_select") == "Extern"
    assert openamber.get_widget("room_temperature_source_dd")["text"] == "Extern"
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(21.5, abs=0.05)

    # A new value is followed, and stays without a timeout.
    openamber.set_number("external_room_temperature", 22.3)
    openamber.advance_time(seconds=15 * 60, step_s=5)
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(22.3, abs=0.05)

    openamber.set_dropdown("room_temperature_source_dd", 0)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("room_temperature_source_select") == "Tr"
    assert openamber.get_entity("effective_room_temperature") == pytest.approx(tr, abs=0.05)


def test_external_outdoor_humidity_source(clean_system):
    openamber = clean_system
    openamber.set_number("external_outdoor_humidity", 72)
    openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 1)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("outdoor_humidity_source_select") == "Extern"
    assert openamber.get_widget("set_custom_defrost_humidity_source_dd")["text"] == "Extern"
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(72, abs=0.5)
    # With a source the humidity settings are enabled.
    assert not openamber.is_disabled("set_custom_defrost_ice_threshold_row")

    openamber.set_number("external_outdoor_humidity", 80)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(80, abs=0.5)


def test_home_outdoor_humidity(clean_system):
    """The home page shows the outdoor humidity below the outdoor temperature, only while it has a value."""
    openamber = clean_system
    assert openamber.is_hidden("water_tc_outdoor_humidity_row")

    openamber.set_number("external_outdoor_humidity", 72)
    openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 1)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.is_visible("water_tc_outdoor_humidity_row")
    assert openamber.get_label("header_outdoor_humidity") == "72%"

    # The taller panel stays below the delta T value and the humidity inside its column.
    panel = openamber.get_widget("water_tc_panel")
    delta = openamber.get_widget("water_delta_value")
    column = openamber.get_widget("water_tc_outdoor_col")
    humidity = openamber.get_widget("header_outdoor_humidity")
    assert panel["y1"] > delta["y2"]
    assert humidity["y2"] <= column["y2"]

    openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 0)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.is_hidden("water_tc_outdoor_humidity_row")
