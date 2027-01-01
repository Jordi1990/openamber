import os
import shlex
import shutil
import subprocess
import tempfile
import time
import pytest
from openamber_client import OpenAmberClient
from helpers import advance_until_state, set_outside_temperature

# The simulator's test bridge port. Set OPENAMBER_TEST_PORT to run the suites of several checkouts at
# the same time: with the same port they would all talk to whichever simulator got the port first.
TEST_PORT = int(os.environ.get("OPENAMBER_TEST_PORT", "8888"))


@pytest.fixture(scope="session")
def openamber_proc():
    """Launch OpenAmber headless simulator process (Linux native or WSL)."""
    started_proc = None
    bin_path = os.environ.get(
        "OPENAMBER_BIN",
        os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "src", ".esphome", "build", "openamber-test", ".pioenvs", "openamber-test", "program"))
    )

    wsl_bin = None
    if os.name == "nt":
        # Windows host: invoke via WSL Debian
        try:
            res = subprocess.run(
                ["wsl", "-d", "Debian", "wslpath", "-u", bin_path.replace("\\", "/")],
                capture_output=True,
                text=True,
                check=True
            )
            wsl_bin = res.stdout.strip()
        except Exception:
            drive, rest = os.path.splitdrive(bin_path)
            if drive:
                wsl_bin = f"/mnt/{drive[0].lower()}{rest.replace('\\', '/')}"
            else:
                wsl_bin = bin_path.replace("\\", "/")

        prefs_dir = f"/tmp/openamber-test-prefs-{TEST_PORT}"
        subprocess.run(["wsl", "-u", "root", "-d", "Debian", "pkill", "-9", "-f", wsl_bin], capture_output=True)
        subprocess.run(["wsl", "-d", "Debian", "rm", "-rf", prefs_dir], capture_output=True)
        time.sleep(0.5)
        cmd = [
            "wsl", "-d", "Debian", "bash", "-c",
            f"SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy ESPHOME_PCH_ENABLE=0 "
            f"ESPHOME_PREFDIR={prefs_dir} OPENAMBER_TEST_PORT={TEST_PORT} {shlex.quote(wsl_bin)}"
        ]
        started_proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        # Native Linux / CI
        prefs_dir = tempfile.mkdtemp(prefix="openamber-test-prefs-")
        subprocess.run(["pkill", "-9", "-f", bin_path], capture_output=True)
        time.sleep(0.3)
        env = os.environ.copy()
        env["SDL_VIDEODRIVER"] = "dummy"
        env["SDL_AUDIODRIVER"] = "dummy"
        env["ESPHOME_PCH_ENABLE"] = "0"
        env["ESPHOME_PREFDIR"] = prefs_dir
        env["OPENAMBER_TEST_PORT"] = str(TEST_PORT)
        started_proc = subprocess.Popen([bin_path], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    yield started_proc

    if started_proc:
        try:
            started_proc.terminate()
            started_proc.wait(timeout=2.0)
        except Exception:
            try:
                started_proc.kill()
                started_proc.wait(timeout=2.0)
            except Exception:
                pass
        finally:
            if os.name == "nt":
                if wsl_bin:
                    subprocess.run(["wsl", "-u", "root", "-d", "Debian", "pkill", "-9", "-f", wsl_bin], capture_output=True)
                subprocess.run(["wsl", "-d", "Debian", "rm", "-rf", prefs_dir], capture_output=True)
            else:
                subprocess.run(["pkill", "-9", "-f", bin_path], capture_output=True)
                shutil.rmtree(prefs_dir, ignore_errors=True)


@pytest.fixture(scope="session")
def openamber(openamber_proc):
    """Provide a connected OpenAmberClient fixture for test suites."""
    client = OpenAmberClient(host="127.0.0.1", port=TEST_PORT, timeout=5.0)
    client.connect(retries=150, delay=0.1)
    ready = False
    for _ in range(30):
        try:
            if client.ping():
                ready = True
                break
        except Exception:
            pass
        time.sleep(0.3)
    assert ready, "OpenAmber test bridge failed to respond to ping"
    time.sleep(0.5)
    # Read before clean_system sets them, so a test can check what a new installation starts with.
    client.boot_defaults = {
        entity: client.get_entity(entity)
        for entity in ("power_source_select", "flow_cal_power_source_select", "flow_cal_manual_power")
    }
    yield client
    client.close()


@pytest.fixture
def clean_system(openamber):
    """Reset system to clean idle state with fully completed initialization."""
    openamber.set_switch("mock_three_way_valve_feedback_missing", False)
    openamber.set_switch("mock_pump_flow_missing", False)
    openamber.set_switch("mock_flow_switch_stuck", False)
    openamber.set_number("mock_flow_switch_min_pwm", 0)
    openamber.set_switch("heat_demand_switch", False)
    openamber.set_switch("outdoor_unit_optimizations_enabled", True)
    openamber.set_switch("heat_demand_zone_2_switch", False)
    openamber.set_switch("cool_demand_switch", False)
    openamber.set_switch("cooling_allowed_switch", True)
    openamber.set_switch("pump_p1_enabled", False)
    openamber.set_switch("pump_p1_relay_switch", False)
    openamber.set_switch("pump_p2_enabled", False)
    openamber.set_switch("pump_p2_relay_switch", False)
    openamber.set_switch("emergency_mode_enabled", False)
    # A test that failed in maintenance mode must not leave the next tests in Maintenance.
    openamber.set_switch("service_mode_enabled", False)
    # A test that failed while stopped must not leave the next test in Standby.
    openamber.press_button("controlled_stop_resume_button")
    openamber.set_switch("dhw_enabled_switch", True)
    openamber.set_switch("dhw_schedule_enabled_switch", False)
    openamber.set_switch("silent_mode_enabled_switch", False)
    openamber.set_select("silent_mode_compressor_mode", "Gemiddeld")
    openamber.set_time("silent_mode_start_time", 23, 0, 0)
    openamber.set_time("silent_mode_end_time", 7, 0, 0)
    openamber.set_switch("legio_enabled_switch", True)
    openamber.set_switch("reset_start_timeout_errors_switch", True)
    # Simulated BLE sensors (mock/ble_mock.yaml): Bluetooth off, sources back to their defaults.
    openamber.set_switch("ble_enabled_switch", False)
    openamber.set_select("room_temperature_source_select", "Tr")
    openamber.set_select("outdoor_humidity_source_select", "Geen")
    openamber.set_number("mock_ble_1_temperature", 5.0)
    openamber.set_number("mock_ble_1_humidity", 85.0)
    # Simulated energy meters (mock/power_meter_mock.yaml): no meter paired, the estimate as power source.
    openamber.set_select("power_source_select", "Geschat")
    openamber.set_select("power_meter_type_select", "Geen")
    openamber.set_number("mock_power_meter_power", 1000)
    openamber.set_switch("mock_power_meter_password", False)
    openamber.set_switch("mixing_valve_zone1_enabled", False)
    openamber.set_switch("mixing_valve_zone2_enabled", False)
    openamber.set_binary_sensor("external_heat_demand_wired", False)
    openamber.set_binary_sensor("external_heat_demand_wired_zone_2", False)
    openamber.set_binary_sensor("external_cool_demand_wired", False)
    openamber.set_binary_sensor("sg_ready_block_mode_active_sensor", False)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    # Backup heater settings are per-test and must not leak between tests.
    openamber.set_select("backup_heating_mode", "Intern verwarmingselement")
    openamber.set_number("backup_heater_stop_delta", 2.0)
    openamber.set_number("backup_heater_degmin_threshold", 40.0)
    openamber.set_number("mock_compressor_frequency_override", -1.0)
    openamber.set_sensor("model_identification_1", 150.0)
    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.set_sensor("evaporation_temperature_tp", 5.0)
    openamber.set_sensor("evaporating_temperature_te", 2.0)
    # Reset heating curves to their numbers.yaml defaults so curve edits in one test do not
    # silently change the setpoint (and with it the start/stop behaviour) of later tests.
    for anchor, z1, z2 in (("m10", 35.0, 30.0), ("0", 30.0, 28.0), ("p5", 28.0, 26.0),
                           ("p10", 27.0, 24.0), ("p15", 25.0, 22.0)):
        openamber.set_number(f"heat_curve_{anchor}", z1)
        openamber.set_number(f"heat_curve_z2_{anchor}", z2)
    openamber.set_number("heat_curve_shift", 0.0)
    openamber.set_number("heat_curve_z2_shift", 0.0)
    # Mocked Modbus registers now keep injected values, so clear them explicitly
    for reg in ("error_register_2119_raw", "error_register_2120_raw", "error_register_2121_raw", "inside_unit_status_1225_raw"):
        openamber.set_sensor(reg, 0.0)
    # A test that failed while the heat pump was still stopping: resuming is refused until it is in Standby,
    # so let the stop complete (the oil return register is cleared above) and resume then.
    openamber.step(ms=50)
    if openamber.get_label("header_maintenance_badge_label") == "Warmtepomp wordt gestopt..." and openamber.is_visible("header_maintenance_badge"):
        advance_until_state(openamber, "state_machine_state_main", "Standby", max_s=900, step=10)
        openamber.press_button("controlled_stop_resume_button")
    openamber.set_switch("pump_p0_relay_switch", True)
    openamber.set_number("backup_heater_degmin_threshold", 50.0)
    openamber.set_number("backup_heater_outside_block_temperature", 30.0)
    openamber.set_number("dhw_setpoint_temperature", 50.0)
    openamber.set_number("dhw_restart_dhw_delta", 5.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 55.0)
    openamber.set_sensor("temperature_outside_ta", 7.0)
    openamber.set_sensor("discharge_pressure_pd", 18.0)
    openamber.set_sensor("discharge_temperature_td", 60.0)
    openamber.set_sensor("outdoor_unit_pd_no_increase_limit", 26.0)
    openamber.set_sensor("outdoor_unit_refrigerant", 1.0)
    openamber.set_sensor("current_water_temperature_tc_sensor", 28.0)
    openamber.set_sensor("heat_cool_temperature_tc", 28.0)
    openamber.set_sensor("outlet_temperature_tuo", 28.0)
    openamber.set_sensor("inlet_temperature_tui", 25.0)
    openamber.set_select("thermostat_mode_select", "Extern")
    openamber.set_select("heat_mode_select", "Stooklijn")
    openamber.set_select("cool_mode_select", "Intern setpoint")
    openamber.set_select("heat_cool_control_temperature_source_select", "CV-aanvoer (Tc)")
    openamber.set_climate("pid_heat_temperature_control", target_temperature=30.0)
    openamber.set_number("compressor_stop_delta_heating", 2.0)
    openamber.set_number("max_supply_temperature_zone1", 50.0)
    openamber.set_number("max_supply_temperature_zone2", 50.0)
    openamber.set_number("cooling_setpoint_number", 18.0)
    openamber.set_select("sg_ready_mode_select", "Normaal")
    openamber.set_select("dhw_compressor_mode", "Maximaal")
    openamber.set_select("heat_compressor_mode", "Maximaal")
    openamber.set_select("cool_compressor_mode", "Maximaal")
    openamber.set_select("dhw_pump_start_mode_select", "Samen met compressor")
    openamber.set_switch("pump_p0_pid_enabled", False)
    openamber.set_number("dhw_temperature_threshold_max_compressor_mode", 5.0)
    openamber.set_number("pump_speed_heating_number", 100.0)
    openamber.set_number("pump_speed_cooling_number", 100.0)
    openamber.set_number("pump_speed_dhw_number", 100.0)

    openamber.step(ms=50)

    # If compressor is running, or valve is in DHW, advance past COMPRESSOR_MIN_ON_S (600s) + valve switch to allow complete shutdown
    comp = openamber.get_entity("compressor_control_select")
    valve_dhw = openamber.get_entity("three_way_valve_dhw_switch")
    dhw_state = openamber.get_entity("state_machine_state_dhw")
    if (comp is not None and int(comp) > 0) or valve_dhw is True or (dhw_state not in ("Stand-by", "IDLE", None)):
        openamber.advance_time(seconds=640, step_s=20)
        openamber.step(ms=50)

    # If frost protection is active, advance past delayed_on_off (300s) to allow it to clear
    if openamber.get_entity("frost_protection_stage1_active") is True or openamber.get_entity("frost_protection_stage2_active") is True:
        openamber.advance_time(seconds=310, step_s=15)
        openamber.step(ms=50)

    # If pump is running in PUMP_RUNNING, advance past pump_duration (120s) to allow it to stop
    if openamber.get_entity("internal_pump_active") is True:
        openamber.advance_time(seconds=130, step_s=10)
        openamber.step(ms=50)

    # Allow system to settle into steady HEAT_COOL idle
    for _ in range(12):
        if openamber.get_entity("state_machine_state_main") == "Heat/Cool":
            break
        openamber.advance_time(seconds=10, step_s=5)
        openamber.step(ms=50)
    openamber.step(ms=50)

    # Restart the averaged Ta at 7 °C when an earlier test moved it (takes up to 60 s, see the helper).
    average = openamber.get_entity("temperature_outside_ta_avg_1h")
    if average is None or abs(float(average) - 7.0) >= 0.01:
        set_outside_temperature(openamber, 7.0)

    assert openamber.get_entity("three_way_valve_dhw_switch") is False, "Valve should be in CV position in idle"
    openamber.click("nav_home")
    openamber.step(ms=50)
    # Every test starts at the same wall clock time, independent of the virtual time earlier tests used.
    openamber.set_clock()
    return openamber

