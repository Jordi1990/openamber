"""Maximum DHW duration ("Tapwater maximale duur", like the DHW max. operation time of Mitsubishi Ecodan).

With heat demand a DHW run is interrupted once it reaches the maximum duration: DHW demand drops, heating takes the
running compressor over (hot switch) and has priority for "Verwarmen na onderbreking tapwater", or until the heat
demand ends. Afterwards the interrupted run resumes, also above the restart threshold; as a new run with its own
maximum duration, so DHW and heating take turns until the tank reaches its setpoint.
A run that has reached its setpoint is never interrupted, also not while the compressor and pumps stop.
The maximum is set like a heating curve on the 1 h average outside temperature: the cold weather duration at or below
the cold temperature, the mild weather duration at the mild temperature, linear in between, no maximum above it.
The mild weather duration is never shorter than the cold one, the mild temperature stays above the cold one.
A run that is within the finish margin of its setpoint at the maximum is finished first, at most 30 min longer.
Without heat demand, during a legionella run or with the switch off DHW keeps running as before.
"""

import pytest

from helpers import FlowMonitor, advance_until_state, elapsed_s, now_s, set_outside_temperature, start_space_heating


@pytest.fixture
def max_duration(clean_system):
    """Switch on with 30 min at every temperature up to 10 °C (Ta is 7 °C) and 30 min heating priority; DHW heats
    slowly without backup heater."""
    openamber = clean_system
    openamber.set_number("dhw_max_duration_cold_number", 30)
    openamber.set_number("dhw_max_duration_mild_number", 30)
    openamber.set_number("dhw_max_duration_cold_temperature", 0)
    openamber.set_number("dhw_max_duration_mild_temperature", 10)
    openamber.set_number("dhw_heating_priority_duration_number", 30)
    openamber.set_number("dhw_max_duration_finish_margin", 2)
    # The tank heats slowly in these tests: no backup heater on a low heating rate.
    openamber.set_number("dhw_backup_min_avg_rate", 0.0)
    openamber.set_switch("dhw_max_duration_enabled_switch", True)
    openamber.step(ms=50)
    yield openamber
    openamber.set_switch("dhw_max_duration_enabled_switch", False)
    openamber.set_number("dhw_max_duration_cold_number", 60)
    openamber.set_number("dhw_max_duration_mild_number", 90)
    openamber.set_number("dhw_heating_priority_duration_number", 30)
    openamber.set_number("dhw_max_duration_finish_margin", 2)
    openamber.set_number("dhw_backup_min_avg_rate", 0.12)
    openamber.step(ms=50)


def _start_dhw_during_heating(openamber, monitor):
    """Heating runs, then the tank asks for DHW: hot switch to DHW. Returns the time DHW took over (s)."""
    openamber.set_sensor("dhw_temperature_tw_sensor", 51.0)
    openamber.set_switch("pump_p1_enabled", True)
    start_space_heating(openamber)
    monitor.check()
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=50)
    assert openamber.get_entity("dhw_demand_active_sensor") is True
    assert monitor.advance_until("state_machine_state_main", "DHW", max_s=180)
    # DHW heats; the DHW pump starts once Tuo reaches the tank temperature. Tc stays low (valve on DHW).
    openamber.set_sensor("heat_cool_temperature_tc", 30.0)
    openamber.set_sensor("outlet_temperature_tuo", 45.0)
    openamber.set_sensor("inlet_temperature_tui", 40.0)
    openamber.step(ms=50)
    return now_s(openamber)


def test_interrupts_dhw_after_max_duration_with_heat_demand(max_duration):
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    started_s = _start_dhw_during_heating(openamber, monitor)

    # Just before the maximum DHW keeps running.
    monitor.advance(25 * 60, step=30)
    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False

    # At the maximum DHW demand drops and heating takes the running compressor over.
    assert monitor.advance_until("dhw_heating_priority_active_sensor", True, max_s=6 * 60, step=10)
    assert elapsed_s(started_s, now_s(openamber)) >= 30 * 60 - 10, "Interrupted before the maximum duration"
    assert openamber.get_entity("dhw_demand_active_sensor") is False
    openamber.set_sensor("outlet_temperature_tuo", 32.0)
    openamber.set_sensor("inlet_temperature_tui", 28.0)
    history_start = len(monitor.history)
    assert monitor.advance_until("state_machine_state_main", "Heat/Cool", max_s=200)
    assert all(s["compressor"] > 0 for s in monitor.history[history_start:]), "Hot switch: compressor keeps running"
    assert openamber.get_entity("three_way_valve_heat_cool_switch") is True

    # During the heating priority the cold tank does not get DHW.
    monitor.advance(25 * 60, step=30)
    assert openamber.get_entity("state_machine_state_main") == "Heat/Cool"
    assert openamber.get_entity("dhw_demand_active_sensor") is False

    # After the priority the interrupted run continues, also above the restart threshold (50 - 5 = 45 °C).
    openamber.set_sensor("dhw_temperature_tw_sensor", 47.0)
    assert monitor.advance_until("dhw_heating_priority_active_sensor", False, max_s=6 * 60, step=10)
    assert openamber.get_entity("dhw_demand_active_sensor") is True
    assert monitor.advance_until("state_machine_state_main", "DHW", max_s=300)

    # At the setpoint the run ends and a tank above the restart threshold no longer asks for DHW.
    openamber.set_sensor("dhw_temperature_tw_sensor", 50.5)
    openamber.step(ms=50)
    assert openamber.get_entity("dhw_demand_active_sensor") is False
    assert monitor.advance_until("state_machine_state_main", "Heat/Cool", max_s=300)
    openamber.set_sensor("dhw_temperature_tw_sensor", 47.0)
    monitor.advance(60, step=10)
    assert openamber.get_entity("dhw_demand_active_sensor") is False


def test_run_close_to_setpoint_is_finished(max_duration):
    """Setpoint 50 °C, margin 2 °C: at 49 °C the run is finished instead of interrupted."""
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    monitor.advance(25 * 60, step=30)
    openamber.set_sensor("dhw_temperature_tw_sensor", 49.0)
    monitor.advance(10 * 60, step=30)
    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False

    # At the setpoint the run ends as usual, without a heating priority or a resumed run afterwards.
    openamber.set_sensor("dhw_temperature_tw_sensor", 50.5)
    openamber.set_sensor("outlet_temperature_tuo", 32.0)
    openamber.set_sensor("inlet_temperature_tui", 28.0)
    assert monitor.advance_until("state_machine_state_main", "Heat/Cool", max_s=300)
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    openamber.set_sensor("dhw_temperature_tw_sensor", 47.0)
    monitor.advance(60, step=10)
    assert openamber.get_entity("dhw_demand_active_sensor") is False


def test_run_stuck_below_setpoint_is_interrupted_after_finish_time(max_duration):
    """A tank that stays within the margin but never reaches its setpoint is interrupted 30 min after the maximum."""
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    started_s = _start_dhw_during_heating(openamber, monitor)
    openamber.set_sensor("dhw_temperature_tw_sensor", 49.0)
    monitor.advance(55 * 60, step=30)
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    assert monitor.advance_until("dhw_heating_priority_active_sensor", True, max_s=10 * 60, step=10)
    assert elapsed_s(started_s, now_s(openamber)) >= 60 * 60 - 10, "Interrupted before maximum + 30 min"


def test_heating_priority_ends_when_heat_demand_ends(max_duration):
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    assert monitor.advance_until("dhw_heating_priority_active_sensor", True, max_s=31 * 60, step=30)
    openamber.set_sensor("outlet_temperature_tuo", 32.0)
    openamber.set_sensor("inlet_temperature_tui", 28.0)
    assert monitor.advance_until("state_machine_state_main", "Heat/Cool", max_s=200)

    # The house is warm before the priority time is over: DHW may continue right away.
    openamber.set_switch("heat_demand_switch", False)
    monitor.advance(30, step=10)
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    assert openamber.get_entity("dhw_demand_active_sensor") is True
    assert monitor.advance_until("state_machine_state_main", "DHW", max_s=900, step=10)


def test_no_interruption_without_heat_demand(max_duration):
    """Like Daikin: without heat demand the tank is heated up to its setpoint, however long it takes."""
    openamber = max_duration
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_dhw", "Compressor running", max_s=600)
    openamber.set_sensor("outlet_temperature_tuo", 45.0)
    openamber.set_sensor("inlet_temperature_tui", 40.0)
    openamber.set_sensor("heat_cool_temperature_tc", 30.0)

    openamber.advance_time(seconds=45 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False

    # Heat demand after the maximum: the run is interrupted at once.
    openamber.set_switch("heat_demand_switch", True)
    openamber.advance_time(seconds=20, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is True
    assert openamber.get_entity("dhw_demand_active_sensor") is False


def test_no_interruption_after_reaching_setpoint(max_duration):
    """A long run without heat demand (past maximum + 30 min) reaches its setpoint. Heat demand while the compressor
    and pumps stop does not start a heating priority: the run is done, a later draw may restart DHW at once."""
    openamber = max_duration
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_dhw", "Compressor running", max_s=600)
    openamber.set_sensor("outlet_temperature_tuo", 45.0)
    openamber.set_sensor("inlet_temperature_tui", 40.0)
    openamber.set_sensor("heat_cool_temperature_tc", 30.0)
    openamber.advance_time(seconds=65 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_main") == "DHW"

    openamber.set_sensor("dhw_temperature_tw_sensor", 50.5)
    openamber.set_switch("heat_demand_switch", True)
    openamber.step(ms=50)
    assert openamber.get_entity("dhw_active") is True, "The run should still be stopping"
    for _ in range(12):
        openamber.advance_time(seconds=5, step_s=5)
        openamber.step(ms=50)
        assert openamber.get_entity("dhw_heating_priority_active_sensor") is False


def test_no_interruption_with_switch_off(max_duration):
    openamber = max_duration
    openamber.set_switch("dhw_max_duration_enabled_switch", False)
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    monitor.advance(45 * 60, step=30)
    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False


def test_no_interruption_during_legionella_run(max_duration):
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    openamber.set_binary_sensor("dhw_legionella_run_active_sensor", True)
    try:
        monitor.advance(45 * 60, step=30)
        assert openamber.get_entity("state_machine_state_main") == "DHW"
        assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    finally:
        openamber.set_binary_sensor("dhw_legionella_run_active_sensor", False)


def test_switching_off_ends_heating_priority(max_duration):
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    assert monitor.advance_until("dhw_heating_priority_active_sensor", True, max_s=31 * 60, step=30)
    openamber.set_switch("dhw_max_duration_enabled_switch", False)
    monitor.advance(10, step=5)
    assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    assert openamber.get_entity("dhw_demand_active_sensor") is True


@pytest.mark.parametrize("ta, expected", [(-5.0, 60.0), (0.0, 60.0), (5.0, 75.0), (10.0, 90.0), (15.0, None)])
def test_max_duration_depends_on_outside_temperature(clean_system, ta, expected):
    """60 min at or below 0 °C, 90 min at 10 °C, linear in between, no maximum above 10 °C (the defaults)."""
    openamber = clean_system
    set_outside_temperature(openamber, ta)
    openamber.advance_time(seconds=61, step_s=5)
    openamber.step(ms=50)
    value = openamber.get_entity("dhw_max_duration_current_sensor")
    if expected is None:
        assert value is None
    else:
        assert value == pytest.approx(expected, abs=0.5)


def test_sg_ready_max_boost_ends_heating_priority(max_duration):
    """An SG Ready max boost never starts an interruption, and ends a running heating priority: DHW may go on."""
    openamber = max_duration
    monitor = FlowMonitor(openamber)
    _start_dhw_during_heating(openamber, monitor)
    assert monitor.advance_until("dhw_heating_priority_active_sensor", True, max_s=31 * 60, step=30)
    openamber.set_select("sg_ready_mode_select", "Max boost")
    try:
        monitor.advance(10, step=5)
        assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
        assert openamber.get_entity("dhw_demand_active_sensor") is True
    finally:
        openamber.set_select("sg_ready_mode_select", "Normaal")
        openamber.step(ms=50)

def test_no_interruption_above_mild_temperature(max_duration):
    """Above the mild outside temperature there is no maximum: the run goes on with heat demand."""
    openamber = max_duration
    openamber.set_number("dhw_max_duration_mild_temperature", 5)
    monitor = FlowMonitor(openamber)
    try:
        _start_dhw_during_heating(openamber, monitor)
        monitor.advance(45 * 60, step=30)
        assert openamber.get_entity("state_machine_state_main") == "DHW"
        assert openamber.get_entity("dhw_heating_priority_active_sensor") is False
    finally:
        openamber.set_number("dhw_max_duration_mild_temperature", 10)


def test_mild_settings_never_below_cold_settings(clean_system):
    """The mild weather duration is never shorter than the cold one, the mild temperature stays 1 °C above the cold
    one: changing one moves the other along."""
    openamber = clean_system
    try:
        openamber.set_number("dhw_max_duration_mild_number", 45)
        openamber.step(ms=50)
        assert openamber.get_entity("dhw_max_duration_mild_number") == pytest.approx(60)
        openamber.set_number("dhw_max_duration_cold_number", 120)
        openamber.step(ms=50)
        assert openamber.get_entity("dhw_max_duration_mild_number") == pytest.approx(120)

        openamber.set_number("dhw_max_duration_mild_temperature", -5)
        openamber.step(ms=50)
        assert openamber.get_entity("dhw_max_duration_mild_temperature") == pytest.approx(1)
        openamber.set_number("dhw_max_duration_cold_temperature", 12)
        openamber.step(ms=50)
        assert openamber.get_entity("dhw_max_duration_mild_temperature") == pytest.approx(13)
    finally:
        openamber.set_number("dhw_max_duration_cold_temperature", 0)
        openamber.set_number("dhw_max_duration_mild_temperature", 10)
        openamber.set_number("dhw_max_duration_cold_number", 60)
        openamber.set_number("dhw_max_duration_mild_number", 90)
        openamber.step(ms=50)
