"""Flow calibration routine (backup element between Tui and Tuo).

Covers:
1. The pump curve choice before any calibration counts as no flow source.
2. A full run with simulated water physics: Tuo - Tui = sensor offset + element power / (rho * c * flow(PWM)).
   The calculated flow per step matches the simulated flow (the sensor offset cancels out), the pump runs on with
   the element off, and the pumps are stopped at the end.
3. Losing flow while the element is on switches the element off right away.
4. Leaving maintenance mode stops the routine and the element.
5. Start and stop from the service screen.
6. Stopping by hand with the element on lets the pump run on first; manual pump PWM writes are ignored meanwhile.
7. The power of the element: entered, measured on a channel of the paired meter, or from Home Assistant. A measurement
   without the element's power falls back to the entered value.
"""

import pytest

from helpers import advance_until_state, enter_maintenance, leave_maintenance

SENSOR_OFFSET_K = -0.12          # Tuo reads 0.12 K below Tui with the pump only
HEATER_POWER_W = 2600.0          # BACKUP_HEATER_POWER_W in constants.h
W_PER_LPM_K = 998.0 * 4190.0 / 60000.0
TUI_C = 30.0


def simulated_flow_lpm(pwm):
    """Simple pump curve: 24 L/min at 100 %, 9 L/min at 40 %."""
    return 24.0 * (0.25 + 0.75 * (pwm - 40.0) / 60.0) if pwm >= 40.0 else 0.0


def publish_water_temperatures(openamber, element_w=HEATER_POWER_W):
    pwm = openamber.get_entity("pump_p0_current_pwm_sensor") or 0.0
    heater_on = openamber.get_entity("backup_heater_element_relay") is True
    tuo = TUI_C + SENSOR_OFFSET_K
    flow = simulated_flow_lpm(pwm)
    if heater_on and flow > 0:
        tuo += element_w / (W_PER_LPM_K * flow)
    openamber.set_sensor("inlet_temperature_tui", TUI_C)
    openamber.set_sensor("outlet_temperature_tuo", tuo)


def run_with_physics(openamber, seconds, step_s=5, stop_when=None):
    waited = 0
    while waited < seconds:
        publish_water_temperatures(openamber)
        openamber.advance_time(seconds=step_s, step_s=step_s)
        openamber.step(ms=20)
        waited += step_s
        if stop_when is not None and stop_when():
            return True
    return False


def calibration_running(openamber):
    return str(openamber.get_entity("state_machine_state_routine")).startswith("Flowkalibratie")


def flow_per_step(openamber):
    """The stored flow per PWM step; the display only draws it in the pump curve chart."""
    openamber.advance_time(seconds=2, step_s=1)
    openamber.step(ms=50)
    return openamber.get_entity("mock_flow_cal_steps")


def open_flow_calibration_page(openamber):
    """Service > Onderhoud > Flowkalibratie. The routine is only started and stopped from this page."""
    assert openamber.click("nav_service")
    openamber.step(ms=100)
    assert openamber.click("service_tab_maintenance_tools")
    openamber.step(ms=100)
    assert openamber.click("service_tab_flow_calibration")
    openamber.step(ms=100)


def click_start_stop(openamber):
    open_flow_calibration_page(openamber)
    assert openamber.click("service_flow_cal_start_btn")
    openamber.step(ms=100)
    # The routine runs in the 5 s update of the controller.
    openamber.advance_time(seconds=5, step_s=5)
    openamber.step(ms=50)


def start_calibration(openamber):
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=50)
    enter_maintenance(openamber)
    click_start_stop(openamber)
    assert calibration_running(openamber)
    assert openamber.get_entity("pump_p0_relay_switch") is True


def test_pump_curve_without_calibration_counts_as_no_source(clean_system):
    """Debietbron "Pompcurve" before any flow calibration: no flow, no thermal power, and a hint in the settings.
    Must run before the full run below (the calibration is kept for the rest of the session)."""
    import pytest
    openamber = clean_system
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=50)
    if openamber.get_entity("pump_p0_pid_min_pwm") == 55:
        pytest.skip("A flow calibration already ran in this simulator session")
    try:
        openamber.set_select("flow_source_select", "Pompcurve (flowkalibratie)")
        openamber.advance_time(seconds=65, step_s=5)
        openamber.step(ms=50)
        assert openamber.get_entity("active_water_flow") is None
        assert openamber.get_entity("thermal_power") == 0

        assert openamber.click("nav_settings")
        openamber.step(ms=100)
        assert openamber.get_label("set_flow_source_desc").startswith("Nog geen flowkalibratie")

        # No pump curve chart without a calibration.
        open_flow_calibration_page(openamber)
        assert openamber.is_hidden("service_flow_cal_chart_title")
        assert openamber.is_hidden("service_flow_cal_chart")
    finally:
        openamber.set_select("flow_source_select", "Geen")
        openamber.step(ms=50)
    assert openamber.get_label("set_flow_source_desc") == "Voor debiet, thermisch vermogen en COP"


def test_flow_calibration_full_run(clean_system):
    openamber = clean_system
    start_calibration(openamber)

    heater_seen = {"on": False, "cooldown": False}

    def done():
        if openamber.get_entity("backup_heater_element_relay") is True:
            heater_seen["on"] = True
        if openamber.get_entity("state_machine_state_routine") == "Flowkalibratie: pomp nadraaien":
            assert openamber.get_entity("backup_heater_element_relay") is False
            assert openamber.get_entity("pump_p0_relay_switch") is True
            heater_seen["cooldown"] = True
        return not calibration_running(openamber)

    openamber.set_number("mock_flow_switch_min_pwm", 47)
    try:
        finished = run_with_physics(openamber, seconds=2 * 3600, stop_when=done)
    finally:
        openamber.set_number("mock_flow_switch_min_pwm", 0)
    assert finished, f"Routine did not finish (routine: {openamber.get_entity('state_machine_state_routine')})"
    assert heater_seen["on"], "Element never switched on"
    assert heater_seen["cooldown"], "Pump never ran on after the element"

    assert openamber.get_entity("backup_heater_element_relay") is False
    assert openamber.get_entity("pump_p0_relay_switch") is False
    assert openamber.get_entity("state_machine_state_routine") == "Inactief"

    # The simulated Tuo - Tui sensor offset cancels out: the pump-only step is subtracted from the element step.
    open_flow_calibration_page(openamber)
    assert flow_per_step(openamber) == "100%: 24.0 | 85%: 19.5 | 70%: 15.0 | 55%: 10.5 | 40%: 0.0"
    result = openamber.get_label("service_flow_cal_result_val")
    # The simulated flow switch makes from 47 %: the search (40, 45, 50) finds 50 %, the PID minimum gets +5.
    # The 40 % step is below it and skipped.
    assert result == "Min. PWM 50% (P0 PID min. 55%)\nElement 2600 W", result
    # The pump curve chart is shown once a calibration is stored.
    assert openamber.is_visible("service_flow_cal_chart_title")
    assert openamber.is_visible("service_flow_cal_chart")
    _assert_page_fits(openamber)
    assert openamber.get_entity("pump_p0_pid_min_pwm") == 55

    openamber.advance_time(seconds=65, step_s=5)
    openamber.step(ms=50)

    # With Debietbron on the pump curve, the flow at an intermediate pump speed is linear between the 85 % and
    # 70 % steps.
    openamber.set_switch("pump_p0_relay_switch", True)
    openamber.set_number("pump_control_pwm_number", 1000 - 775)  # 77.5 %
    expected = (simulated_flow_lpm(85.0) + simulated_flow_lpm(70.0)) / 2
    openamber.set_select("flow_source_select", "Pompcurve (flowkalibratie)")
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert abs(openamber.get_entity("active_water_flow") - expected) < 0.2

    # Between the minimum PWM (50 %) and the lowest measured step (55 %) the pump runs with flow: the flow is
    # extrapolated along the 70 % and 55 % steps instead of unknown.
    openamber.set_number("pump_control_pwm_number", 1000 - 500)  # 50 %
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert abs(openamber.get_entity("active_water_flow") - simulated_flow_lpm(50.0)) < 0.2
    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    assert openamber.get_label("set_flow_source_desc") == "Voor debiet, thermisch vermogen en COP"
    openamber.set_select("flow_source_select", "Geen")

    leave_maintenance(openamber)


def test_flow_calibration_flow_loss_switches_element_off(clean_system):
    openamber = clean_system
    start_calibration(openamber)

    reached = run_with_physics(
        openamber, seconds=3600,
        stop_when=lambda: openamber.get_entity("backup_heater_element_relay") is True)
    assert reached, "Element never switched on"

    openamber.set_switch("mock_pump_flow_missing", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("backup_heater_element_relay") is False

    openamber.set_switch("mock_pump_flow_missing", False)
    click_start_stop(openamber)
    assert not calibration_running(openamber)
    leave_maintenance(openamber)


def test_leaving_maintenance_stops_flow_calibration(clean_system):
    """Also: an enabled mixing valve is fully open during the calibration and closed again afterwards."""
    openamber = clean_system
    openamber.set_switch("mixing_valve_zone1_enabled", True)
    openamber.set_number("mixing_valve_zone1_min_position", 10)
    openamber.set_number("mixing_valve_zone1_max_position", 90)
    start_calibration(openamber)
    assert openamber.get_entity("mixing_valve_zone1_output") == 90
    assert openamber.get_entity("three_way_valve_heat_cool_switch") is True
    assert openamber.get_entity("three_way_valve_dhw_switch") is False

    reached = run_with_physics(
        openamber, seconds=3600,
        stop_when=lambda: openamber.get_entity("backup_heater_element_relay") is True)
    assert reached, "Element never switched on"

    leave_maintenance(openamber, resume=False)
    assert not calibration_running(openamber)
    assert openamber.get_entity("backup_heater_element_relay") is False
    # Stopping closes it to the minimum; after maintenance the normal control closes it fully.
    assert openamber.get_entity("mixing_valve_zone1_output") in (0, 10)
    openamber.set_number("mixing_valve_zone1_min_position", 0)
    openamber.set_number("mixing_valve_zone1_max_position", 100)
    openamber.press_button("controlled_stop_resume_button")
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_main", "Heat/Cool", max_s=300, step=5)


def test_ota_update_stops_flow_calibration(clean_system):
    """The OTA hold freezes the state machine, so a running calibration is stopped first (element off)."""
    openamber = clean_system
    start_calibration(openamber)
    reached = run_with_physics(
        openamber, seconds=3600,
        stop_when=lambda: openamber.get_entity("backup_heater_element_relay") is True)
    assert reached, "Element never switched on"

    openamber.set_switch("mock_ota_begin", True)
    openamber.step(ms=50)
    assert openamber.get_entity("backup_heater_element_relay") is False
    assert not calibration_running(openamber)

    openamber.set_switch("mock_ota_error", True)
    openamber.step(ms=50)
    leave_maintenance(openamber)


def test_user_stop_with_element_on_runs_pump_on(clean_system):
    openamber = clean_system
    start_calibration(openamber)
    reached = run_with_physics(
        openamber, seconds=3600,
        stop_when=lambda: openamber.get_entity("backup_heater_element_relay") is True)
    assert reached, "Element never switched on"

    # The calibration owns the pump speed: a manual write through the maintenance proxy is ignored.
    pwm_before = openamber.get_entity("pump_control_pwm_number")
    openamber.set_number("maintenance_pump_control_pwm_proxy", 1000 - 30 * 10)
    openamber.step(ms=50)
    assert openamber.get_entity("pump_control_pwm_number") == pwm_before

    click_start_stop(openamber)
    assert calibration_running(openamber)
    assert openamber.get_entity("state_machine_state_routine") == "Flowkalibratie: pomp nadraaien"
    assert openamber.get_entity("backup_heater_element_relay") is False
    assert openamber.get_entity("pump_p0_relay_switch") is True

    run_with_physics(openamber, seconds=70)
    assert not calibration_running(openamber)
    assert openamber.get_entity("pump_p0_relay_switch") is False
    assert openamber.get_entity("backup_heater_element_relay") is False
    leave_maintenance(openamber)


def test_flow_calibration_from_service_screen(clean_system):
    """The service overview has a Flowkalibratie tile, usable only in maintenance mode; its page starts and stops
    the routine."""
    openamber = clean_system
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=50)

    assert openamber.click("nav_service")
    openamber.step(ms=100)
    assert openamber.click("service_tab_maintenance_tools")
    openamber.step(ms=100)
    assert openamber.get_widget("service_tab_flow_calibration").get("disabled") is True
    assert openamber.is_visible("service_maintenance_tools_hint")

    enter_maintenance(openamber)
    openamber.step(ms=100)
    assert openamber.get_widget("service_tab_flow_calibration").get("disabled") is False
    assert openamber.is_hidden("service_maintenance_tools_hint")

    assert openamber.click("service_tab_flow_calibration")
    openamber.step(ms=100)
    assert openamber.is_visible("service_flow_cal_panel")
    assert openamber.is_hidden("service_flow_cal_lock_hint")
    assert openamber.get_label("service_flow_cal_start_btn_lbl").startswith("Starten (~")

    assert openamber.click("service_flow_cal_start_btn")
    openamber.step(ms=100)
    assert calibration_running(openamber)
    assert openamber.get_label("service_flow_cal_start_btn_lbl") == "Stoppen"
    # The manual control pages are locked while the calibration owns the pumps, valves and element.
    assert openamber.get_widget("service_tab_backup").get("disabled") is True
    assert openamber.get_widget("service_tab_pumps").get("disabled") is True
    assert openamber.get_widget("service_tab_flow_calibration").get("disabled") is False
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=100)
    assert openamber.get_label("service_flow_cal_status_val").startswith("Flowkalibratie")
    # The countdown also moves within a phase (circulating takes minutes).
    time_before = openamber.get_label("service_flow_cal_time_val")
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=100)
    assert openamber.get_label("service_flow_cal_time_val") != time_before

    assert openamber.click("service_flow_cal_start_btn")
    openamber.step(ms=100)
    openamber.advance_time(seconds=5, step_s=5)
    openamber.step(ms=100)
    assert not calibration_running(openamber)
    assert openamber.get_entity("backup_heater_element_relay") is False
    assert openamber.get_label("service_flow_cal_status_val") == "Inactief"

    assert openamber.click("service_menu_back_btn")
    openamber.step(ms=100)
    leave_maintenance(openamber)


def _run_with_element_power(openamber, element_w, publish_power=None):
    """Full run with an element of `element_w`; `publish_power(element_on)` feeds the measurement. Returns the result."""
    start_calibration(openamber)
    for _ in range(2 * 3600 // 15):
        publish_water_temperatures(openamber, element_w)
        if publish_power is not None:
            publish_power(openamber.get_entity("backup_heater_element_relay") is True)
        openamber.advance_time(seconds=15, step_s=5)
        openamber.step(ms=20)
        if not calibration_running(openamber):
            break
    assert not calibration_running(openamber)
    open_flow_calibration_page(openamber)
    result = openamber.get_label("service_flow_cal_result_val")
    _assert_page_fits(openamber)
    leave_maintenance(openamber)
    return result


def _assert_page_fits(openamber):
    page = openamber.get_widget("service_flow_calibration_page")
    assert openamber.get_widget("service_flow_cal_panel")["y2"] <= page["y2"]
    result_box = openamber.get_widget("service_flow_cal_result_box")
    if openamber.is_visible("service_flow_cal_chart"):
        assert openamber.get_widget("service_flow_cal_chart")["y2"] <= result_box["y2"]


@pytest.fixture
def element_power(clean_system):
    openamber = clean_system
    yield openamber
    openamber.set_select("flow_cal_power_source_select", "Handmatig")
    openamber.set_select("flow_cal_meter_channel_select", "Totaal")
    openamber.set_number("flow_cal_manual_power", 2600)
    openamber.set_number("mock_power_meter_power", 1000)
    openamber.set_select("power_meter_type_select", "Geen")
    openamber.set_text("Energiemeter adres", "")


def test_entered_element_power(element_power):
    openamber = element_power
    openamber.set_number("flow_cal_manual_power", 2750)
    result = _run_with_element_power(openamber, 2800)
    # 2750 W entered for an element of 2800 W: the flow is 2750 / 2800 of the real one.
    assert flow_per_step(openamber).startswith("100%: 23.6"), result
    assert result.endswith("Element 2750 W"), result


def test_element_power_from_meter_channel(element_power):
    """L2 has 30 % of the mock meter: 60 W of other loads, and the element on top of that."""
    openamber = element_power
    openamber.set_select("power_meter_type_select", "Shelly Gen2+")
    openamber.set_text("Energiemeter adres", "192.168.1.50")
    openamber.set_select("flow_cal_power_source_select", "Energiemeter")
    openamber.set_select("flow_cal_meter_channel_select", "L2 / kanaal 2")

    def meter(element_on):
        openamber.set_number("mock_power_meter_power", (60 + (2800 if element_on else 0)) / 0.3)

    result = _run_with_element_power(openamber, 2800, meter)
    assert flow_per_step(openamber).startswith("100%: 24.0"), result
    assert result.endswith("Element 2800 W"), result


def test_replaced_meter_is_not_measured_further(element_power):
    """Another meter during the run: its power minus the baseline of the first one is not the element."""
    openamber = element_power
    openamber.set_select("power_meter_type_select", "Shelly Gen2+")
    openamber.set_text("Energiemeter adres", "192.168.1.50")
    openamber.set_select("flow_cal_power_source_select", "Energiemeter")

    def meter(element_on):
        if element_on:
            openamber.set_text("Energiemeter adres", "192.168.1.51")
            openamber.set_select("power_meter_type_select", "Shelly Gen1")
        openamber.set_number("mock_power_meter_power", 3300 if element_on else 100)

    result = _run_with_element_power(openamber, 2600, meter)
    assert result.startswith("Elementvermogen niet gemeten"), result
    assert result.endswith("Element 2600 W"), result


def test_external_element_power(element_power):
    openamber = element_power
    openamber.set_select("flow_cal_power_source_select", "Extern")
    result = _run_with_element_power(
        openamber, 2400, lambda on: openamber.set_number("flow_cal_external_power", 2400 if on else 0))
    assert flow_per_step(openamber).startswith("100%: 24.0"), result
    assert result.endswith("Element 2400 W"), result


def test_measurement_without_element_uses_entered_power(element_power):
    """For example the wrong channel: the power does not rise with the element."""
    openamber = element_power
    openamber.set_select("flow_cal_power_source_select", "Extern")
    result = _run_with_element_power(openamber, 2600, lambda on: openamber.set_number("flow_cal_external_power", 150))
    assert result.startswith("Elementvermogen niet gemeten: handmatige waarde gebruikt\nMin. PWM"), result
    assert flow_per_step(openamber).startswith("100%: 24.0"), flow_per_step(openamber)
    assert result.endswith("Element 2600 W"), result


def test_element_power_rows(element_power):
    openamber = element_power
    openamber.advance_time(seconds=20, step_s=5)
    enter_maintenance(openamber)
    open_flow_calibration_page(openamber)
    assert openamber.is_visible("flow_cal_manual_stepper")
    assert openamber.click("flow_cal_manual_plus")
    openamber.step(ms=100)
    assert openamber.get_entity("flow_cal_manual_power") == 2650
    assert openamber.get_label("flow_cal_manual_value") == "2650 W"

    # Without a paired meter the meter cannot be chosen: the second entry is Extern.
    assert openamber.set_dropdown("flow_cal_power_source_dd", 1)
    openamber.step(ms=100)
    assert openamber.get_entity("flow_cal_power_source_select") == "Extern"
    assert openamber.is_hidden("flow_cal_manual_stepper")
    openamber.set_number("flow_cal_external_power", 2710)
    openamber.step(ms=100)
    assert openamber.get_label("flow_cal_external_value") == "2710 W"

    openamber.set_select("power_meter_type_select", "Shelly Gen2+")
    openamber.set_text("Energiemeter adres", "192.168.1.50")
    openamber.advance_time(seconds=7, step_s=1)
    assert openamber.set_dropdown("flow_cal_power_source_dd", 1)
    openamber.advance_time(seconds=1, step_s=1)
    assert openamber.get_entity("flow_cal_power_source_select") == "Energiemeter"
    for meter_type, host in (("Shelly Gen1", "192.168.1.51"), ("HomeWizard", "192.168.1.52"),
                             ("Shelly Gen2+", "192.168.1.50")):
        openamber.set_text("Energiemeter adres", host)
        openamber.set_select("power_meter_type_select", meter_type)
        openamber.advance_time(seconds=7, step_s=1)
        for index, expected in ((0, 1000), (1, 500), (2, 300), (3, 200)):
            openamber.set_dropdown("flow_cal_channel_dd", index)
            openamber.step(ms=100)
            assert openamber.get_label("flow_cal_power_info") == f"Nu gemeten: {expected} W", meter_type
    # The power used for COP still is the total, not the channel chosen here (L3, 200 W).
    openamber.set_select("power_source_select", "Energiemeter")
    openamber.advance_time(seconds=11, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(1000, abs=1)
    for language in ("Deutsch", "English", "Nederlands"):
        openamber.set_select("display_language_select", language)
        openamber.advance_time(seconds=2, step_s=1)
        open_flow_calibration_page(openamber)
        _assert_page_fits(openamber)

    # While running the progress takes the place of the settings.
    assert openamber.is_hidden("service_flow_cal_status_box")
    click_start_stop(openamber)
    assert openamber.is_hidden("service_flow_cal_power_rows")
    assert openamber.is_visible("service_flow_cal_status_box")
    _assert_page_fits(openamber)
    click_start_stop(openamber)
    assert not calibration_running(openamber)
    assert openamber.is_visible("service_flow_cal_power_rows")

    # Unpairing takes the choice away.
    openamber.set_select("power_meter_type_select", "Geen")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.get_entity("flow_cal_power_source_select") == "Handmatig"
    leave_maintenance(openamber)
