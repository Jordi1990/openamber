"""Debietbron (flow_source_select): which flow feeds active_water_flow, thermal power and COP.

Covers:
1. "Geen": no flow, no thermal power.
2. External GPIO flow sensor: the pulse counter value.
3. Pump feedback: the medium/low estimate from register 1221 while the pump runs, 0 with the pump off.
4. The settings dropdown sets the select, and the select updates the dropdown.
"""
import pytest

from helpers import enter_maintenance, leave_maintenance

SOURCES = ["Geen", "Externe flowsensor (GPIO)", "Pompcurve (flowkalibratie)", "Pompfeedback"]


def settle(client, seconds=6):
    client.advance_time(seconds=seconds, step_s=1)
    client.step(ms=50)


def test_flow_source_none_and_gpio(clean_system):
    client = clean_system
    try:
        client.set_select("flow_source_select", "Geen")
        settle(client)
        assert client.get_entity("active_water_flow") is None

        client.set_select("flow_source_select", "Externe flowsensor (GPIO)")
        settle(client, 12)
        gpio = client.get_entity("water_flow_rate")  # The simulator's pulse counter stand-in
        assert gpio is not None
        assert client.get_entity("active_water_flow") == pytest.approx(gpio, abs=0.01)
    finally:
        client.set_select("flow_source_select", "Geen")


def test_flow_source_pump_feedback(clean_system):
    client = clean_system
    settle(client, 20)
    enter_maintenance(client)
    try:
        client.set_select("flow_source_select", "Pompfeedback")
        client.set_sensor("inside_unit_status_1225_raw", 0)
        client.set_sensor("outlet_temperature_tuo", 30)
        client.set_sensor("pump_feedback_1221_raw", 250)
        client.set_switch("pump_p0_relay_switch", True)
        client.set_number("pump_control_pwm_number", 400)  # 60 %
        settle(client, 12)  # Both estimates update every 5 s
        assert client.get_entity("internal_pump_active") is True
        assert client.get_entity("active_water_flow") == pytest.approx(
            client.get_entity("experimental_flow_medium_low"), abs=0.05)
        assert client.get_entity("active_water_flow") == pytest.approx(26.48, abs=0.05)

        client.set_switch("pump_p0_relay_switch", False)
        settle(client)
        assert client.get_entity("active_water_flow") == 0
    finally:
        client.set_select("flow_source_select", "Geen")
        client.set_sensor("pump_feedback_1221_raw", 250)
        leave_maintenance(client)


def test_flow_source_dropdown(clean_system):
    client = clean_system
    try:
        assert client.click("nav_settings")
        client.step(ms=100)
        assert client.set_dropdown("set_flow_source_dd", 3)
        client.step(ms=100)
        assert client.get_entity("flow_source_select") == "Pompfeedback"

        client.set_select("flow_source_select", "Externe flowsensor (GPIO)")
        client.step(ms=100)
        assert client.get_widget("set_flow_source_dd").get("text") == "Externe flowsensor (GPIO)"
        assert client.get_widget("set_general_hardware_flow_sensor_calibration").get("disabled") is False

        client.set_select("flow_source_select", "Geen")
        client.step(ms=100)
        assert client.get_widget("set_general_hardware_flow_sensor_calibration").get("disabled") is True
    finally:
        client.set_select("flow_source_select", "Geen")
