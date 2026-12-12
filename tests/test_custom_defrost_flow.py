"""Automated tests for the custom (OpenAmber controlled) defrost algorithm.
Covers both defrost control modes (Buitenunit, OpenAmber) and switching between them,
the interval route with the adaptive interval (whose 120 min maximum is the safety net, a heavy defrost resets it), the
BLE outdoor humidity hold, the ice counter with the
interval only as a 4 h emergency limit and the counter reset when the frost melts during a stop, the outdoor unit's 30 min lock, the return temperature block, the forced defrost request (working mode 4),
the request timeout (error TO10, no retry) and the settings page in the UI.
"""

import pytest

from helpers import advance_until_state, start_space_heating

INTERVAL_S = 35 * 60
CONFIRM_S = 10 * 60


def _configure(openamber, mode):
    openamber.set_select("defrost_control_select", mode)
    openamber.set_number("custom_defrost_min_runtime", 35.0)
    openamber.set_number("custom_defrost_ice_threshold", 90.0)
    openamber.set_number("custom_defrost_ice_tp_limit", -1.0)
    openamber.set_sensor("outdoor_humidity", 0.0)
    # Start from the minimum interval, not from what a previous test left
    openamber.set_switch("mock_reset_custom_defrost_interval", True)
    openamber.advance_time(seconds=5, step_s=5)
    openamber.set_sensor("temperature_outside_ta", 0.0)
    # Coil just above freezing: no ice growth, not cold enough for the interval route and not warm enough to count as
    # melted (which would reset the runtime).
    openamber.set_sensor("evaporation_temperature_tp", 0.5)
    openamber.step(ms=50)


def _run_unit_defrost(openamber):
    """Let the outdoor unit perform a defrost; this also resets the runtime counter."""
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Defrosting"
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_runtime_sensor") == 0
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=400)


def _heat_and_reset_runtime(openamber):
    start_space_heating(openamber, tc=28.0, target=35.0)
    _run_unit_defrost(openamber)


def _end_defrost_by_unit(openamber):
    """Simulate the end of a forced defrost: outdoor unit drops 2118 and returns to heating."""
    openamber.set_select("working_mode_switch", "Verwarmen")
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)


def _wait_for_interval(openamber):
    """Let the compressor run the full interval with a clean coil."""
    openamber.advance_time(seconds=INTERVAL_S + 30, step_s=30)
    openamber.step(ms=50)


def test_outdoor_unit_mode_does_nothing(clean_system):
    """In mode 'Buitenunit' the algorithm stays off and 3274 stays on outdoor unit control."""
    openamber = clean_system
    _configure(openamber, "Buitenunit")
    _heat_and_reset_runtime(openamber)

    _wait_for_interval(openamber)
    openamber.set_sensor("evaporation_temperature_tp", -12.0)
    openamber.advance_time(seconds=240, step_s=10)
    openamber.step(ms=50)

    assert openamber.get_entity("custom_defrost_status") == "Uit"
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit"
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"


def test_openamber_waits_for_interval_and_cold_coil(clean_system):
    """OpenAmber waits for the interval, then requests a defrost once Tp stays 10 min below -2 °C."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    # Cold coil, but the interval since the last defrost has not passed yet
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=5 * 60, step_s=10)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken: interval")

    # Interval passed, Tp above -2 °C: no defrost
    openamber.set_sensor("evaporation_temperature_tp", -1.5)
    _wait_for_interval(openamber)
    openamber.advance_time(seconds=5 * 60, step_s=10)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Bewaken"

    # Tp below -2 °C: the 10 minute confirmation runs first
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=CONFIRM_S - 60, step_s=10)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Bewaken"
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    openamber.advance_time(seconds=70, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Aangevraagd"
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval: ")


def test_unit_defrost_is_measured_on_2118(clean_system):
    """In mode 'Buitenunit' the defrost is still measured, on the 2118 time (so including the unit's pre-phase)."""
    openamber = clean_system
    _configure(openamber, "Buitenunit")
    _heat_and_reset_runtime(openamber)
    _wait_for_interval(openamber)

    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=5, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien (buitenunit)"

    # 5 min pre-phase (2118 high, coil still cold), then hot gas: 90 s melting around 0 °C, 30 s up to the end temperature
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=300, step_s=10)
    openamber.set_sensor("outlet_temperature_tuo", 25.0)
    openamber.set_sensor("inlet_temperature_tui", 30.0)
    openamber.set_sensor("evaporation_temperature_tp", 1.0)
    openamber.advance_time(seconds=90, step_s=10)
    openamber.set_sensor("evaporation_temperature_tp", 18.0)
    openamber.advance_time(seconds=30, step_s=10)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    duration = openamber.get_entity("custom_defrost_last_duration")
    assert duration is not None and 420 <= duration <= 445, f"2118 time expected, got {duration}"
    assert openamber.get_entity("custom_defrost_runtime_sensor") == 0
    # A defrost by the outdoor unit includes its pre-phase, so the interval is not adapted
    assert openamber.get_entity("custom_defrost_interval_sensor") == 35


def test_switch_to_outdoor_unit_during_defrost(clean_system):
    """Switching to 'Buitenunit' during a defrost hands 3274 back at once (written like the frequency tables), lets the
    defrost finish and restores heating afterwards."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)
    _wait_for_interval(openamber)
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=CONFIRM_S + 10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost"

    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien"

    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.advance_time(seconds=70, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit", "A mode change writes 3274 at once"
    assert openamber.get_entity("state_machine_state_heat_cool") == "Defrosting"

    openamber.set_sensor("evaporation_temperature_tp", 8.0)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit"
    assert openamber.get_entity("custom_defrost_status") == "Uit"
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=400)


def test_openamber_forced_defrost_flow(clean_system):
    """OpenAmber mode writes 3274 = master, requests working mode 4, restores heating and adapts the interval."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("defrost_control_mode_select") == "Master"

    _heat_and_reset_runtime(openamber)
    _wait_for_interval(openamber)
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=CONFIRM_S + 10, step_s=5)
    openamber.step(ms=50)

    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost"
    # The heat/cool controller just keeps the compressor running until 2118 rises
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"
    assert openamber.get_entity("custom_defrost_status") == "Aangevraagd"
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval: ")
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "Compressor must keep running"

    # Outdoor unit confirms the defrost
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Defrosting"
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien"
    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost", "Working mode must not be touched during defrost"

    # A short defrost (about 90 s): OpenAmber restores heating itself and waits 20 min longer next time
    openamber.set_sensor("evaporation_temperature_tp", 8.0)
    openamber.advance_time(seconds=80, step_s=10)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    assert openamber.get_entity("custom_defrost_runtime_sensor") == 0
    assert openamber.get_entity("custom_defrost_interval_sensor") == 55
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=400)
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken")

    # Back to outdoor unit control
    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit"
    openamber.set_number("custom_defrost_min_runtime", 35.0)


def test_openamber_request_timeout_raises_error(clean_system):
    """Without confirmation (2118) within 120 s the request is taken back and error TO10 stops the heat pump, without a
    new attempt. The timeout error reset clears it."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    _wait_for_interval(openamber)
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    openamber.advance_time(seconds=CONFIRM_S + 10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost"

    # Timeout: working mode 4 taken back, TO10 latched
    assert advance_until_state(openamber, "error_defrost_start_timeout", True, max_s=150, step=5)
    openamber.step(ms=50)
    assert openamber.get_entity("error_active") is True
    assert openamber.get_entity("working_mode_switch") != "Geforceerde defrost"

    # No new attempt while TO10 is active, and the heat pump stops like with the other timeout errors
    for _ in range(20):
        openamber.advance_time(seconds=30, step_s=10)
        assert openamber.get_entity("working_mode_switch") != "Geforceerde defrost", "No retry expected"
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Fout: defrost startte niet"
    assert openamber.get_entity("state_machine_state_heat_cool") != "Compressor running"
    assert openamber.get_entity("defrost_control_select") == "OpenAmber"

    # The timeout error reset clears it
    openamber.set_switch("reset_start_timeout_errors_switch", True)
    openamber.step(ms=50)
    assert openamber.get_entity("error_defrost_start_timeout") is False
    assert openamber.get_entity("error_active") is False


def _confirm_short_forced_defrost(openamber):
    """The outdoor unit confirms the forced defrost and finishes it in about 90 s (little ice)."""
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien"
    openamber.set_sensor("evaporation_temperature_tp", 8.0)
    openamber.advance_time(seconds=80, step_s=10)
    _end_defrost_by_unit(openamber)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=400)
    openamber.set_sensor("evaporation_temperature_tp", 0.5)


def test_interval_route_follows_adaptive_interval(clean_system):
    """The coil below -2 °C defrosts after the adaptive interval, which grows after
    a short defrost (instead of a fixed 120 min safety net)."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    # Tp -3 °C: below -2 °C
    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    openamber.advance_time(seconds=20 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken: interval")

    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=20 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval")
    assert 35 <= openamber.get_entity("custom_defrost_runtime_sensor") <= 40

    # Short defrost: the interval grows to 55 min, so the same coil now waits longer
    _confirm_short_forced_defrost(openamber)
    assert openamber.get_entity("custom_defrost_interval_sensor") == 55
    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    openamber.advance_time(seconds=45 * 60, step_s=30)
    openamber.step(ms=50)
    status = openamber.get_entity("custom_defrost_status")
    assert status.startswith("Bewaken: interval") and status.endswith("/ 55 min"), status
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"

    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=20 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval")
    assert openamber.get_entity("custom_defrost_runtime_sensor") >= 30
    _confirm_short_forced_defrost(openamber)


def test_ice_counter_triggers_with_humidity(clean_system):
    """With a humidity value the ice counter sums the icing rate and defrosts at the threshold, even when Tp stays
    above -2 °C. The counter restarts after the defrost."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 100.0)
    _heat_and_reset_runtime(openamber)

    # Ta 0 °C, RV 100 %, Tp -2.5 °C (fin surface -1.5 °C): about 71 Pa excess over ice, so 90 Pa·h after about 76 min
    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    openamber.advance_time(seconds=50 * 60, step_s=30)
    openamber.step(ms=50)
    ice_load = openamber.get_entity("custom_defrost_ice_load_sensor")
    assert 55 <= ice_load <= 63, f"Ice counter after 50 min, got {ice_load}"
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken")
    assert openamber.get_label("set_custom_defrost_ice_load_val") == f"{ice_load:.0f} Pa·h"

    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=35 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("IJsteller")
    # The runtime also counts the minutes with the warm coil right after the reset defrost (no icing then)
    assert 76 <= openamber.get_entity("custom_defrost_runtime_sensor") <= 90
    assert openamber.get_entity("custom_defrost_ice_load_sensor") >= 90

    _confirm_short_forced_defrost(openamber)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    openamber.set_sensor("outdoor_humidity", 0.0)


def _confirm_forced_defrost(openamber, seconds):
    """The outdoor unit confirms the forced defrost and finishes it after about `seconds` (2118 time)."""
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien"
    openamber.advance_time(seconds=seconds - 10, step_s=10)
    openamber.set_sensor("evaporation_temperature_tp", 8.0)
    _end_defrost_by_unit(openamber)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=400)
    openamber.set_sensor("evaporation_temperature_tp", 0.5)


def test_ice_threshold_adapts_to_defrost_duration(clean_system):
    """After an ice counter defrost a 2118 time of at most 2 min (no ice) raises the threshold in use by 30 Pa·h, up to
    3 min by 10 Pa·h, and a long one lowers it by 10 Pa·h.
    An interval defrost leaves it alone."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 100.0)
    _heat_and_reset_runtime(openamber)
    assert openamber.get_entity("custom_defrost_ice_threshold_active") == 90

    # Ice counter defrost of 90 s (no ice at all): +30
    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=100 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("IJsteller")
    _confirm_short_forced_defrost(openamber)
    assert openamber.get_entity("custom_defrost_ice_threshold_active") == 120

    # Short ice counter defrost of 2:30 (little ice): +10
    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=130 * 60, step=30)
    _confirm_forced_defrost(openamber, 150)
    assert openamber.get_entity("custom_defrost_ice_threshold_active") == 130

    # Long ice counter defrost (6 min, much ice): -10
    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=140 * 60, step=30)
    # The ice load steps in with the integration update, so it can be just past the threshold when the request starts.
    trigger = openamber.get_entity("custom_defrost_last_trigger")
    assert trigger.startswith("IJsteller: ") and ">= 130 Pa·h" in trigger
    _confirm_forced_defrost(openamber, 6 * 60)
    assert openamber.get_entity("custom_defrost_ice_threshold_active") == 120

    # Without humidity an interval defrost does not change it
    openamber.set_sensor("outdoor_humidity", 0.0)
    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=130 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval")
    _confirm_short_forced_defrost(openamber)
    assert openamber.get_entity("custom_defrost_ice_threshold_active") == 120


def test_ice_counter_off_and_without_humidity(clean_system):
    """Threshold 0 switches the ice counter off; without a humidity value nothing is counted."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -1.5)
    openamber.advance_time(seconds=40 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0

    openamber.set_number("custom_defrost_ice_threshold", 0.0)
    openamber.set_sensor("outdoor_humidity", 100.0)
    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    openamber.advance_time(seconds=60 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") > 70
    # With humidity the interval only acts after 4 h, so after 100 min nothing is requested
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken")
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    openamber.set_sensor("outdoor_humidity", 0.0)
    openamber.set_number("custom_defrost_ice_threshold", 90.0)


def test_max_interval_is_safety_net(clean_system):
    """The interval is at most 120 min, so a coil just below -2 °C always defrosts after 120 min (former safety net)."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_number("custom_defrost_min_runtime", 120.0)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    openamber.advance_time(seconds=114 * 60, step_s=60)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken: interval")

    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=12 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval")
    # The 10 min Tp hold already passed during the interval, so it defrosts right at 120 min.
    assert openamber.get_entity("custom_defrost_runtime_sensor") >= 120
    openamber.set_number("custom_defrost_min_runtime", 35.0)

def test_with_humidity_interval_is_only_emergency_limit(clean_system):
    """With a humidity value the ice counter does the work: the interval route waits 4 h even with a cold coil, so it
    no longer defrosts a clean coil just before the ice counter."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    # RV 40 % at Ta 0 °C: no icing at Tp -3 °C, so the ice counter stays 0
    openamber.set_sensor("outdoor_humidity", 40.0)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    openamber.advance_time(seconds=234 * 60, step_s=60)
    openamber.step(ms=50)
    status = openamber.get_entity("custom_defrost_status")
    assert status.startswith("Bewaken: interval") and status.endswith("/ 240 min"), status
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"

    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=12 * 60, step=30)
    assert openamber.get_entity("custom_defrost_last_trigger").startswith("Interval")
    assert openamber.get_entity("custom_defrost_runtime_sensor") >= 240
    openamber.set_sensor("outdoor_humidity", 0.0)


def test_ice_counter_does_not_grow_above_freezing(clean_system):
    """A coil at or above 0 °C collects water, not ice: the ice counter stays 0 even with saturated air."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 100.0)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("temperature_outside_ta", 5.0)
    openamber.set_sensor("evaporation_temperature_tp", 2.0)
    openamber.advance_time(seconds=60 * 60, step_s=60)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    assert openamber.get_entity("custom_defrost_status") != "Aangevraagd"
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"
    openamber.set_sensor("outdoor_humidity", 0.0)


def test_ice_counter_ignores_coil_just_below_freezing(clean_system):
    """The fins are warmer than Tp: with Tp just below 0 °C water condenses, no ice, so the ice counter does not grow
    even at 99 % RH and Ta +3.5 °C (three defrosts on a clean coil, 11/12 Dec 2026). Below the ice limit Tp (default
    -1 °C, a setting) it counts."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 99.0)
    openamber.set_sensor("temperature_outside_ta", 3.5)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -0.5)
    openamber.advance_time(seconds=60 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_icing_rate") == 0
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    assert openamber.get_entity("custom_defrost_status").startswith("Bewaken")

    openamber.set_sensor("evaporation_temperature_tp", -1.5)
    openamber.advance_time(seconds=60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_icing_rate") > 0

    # The limit is a setting: at -2 °C, Tp -1.5 °C no longer counts
    openamber.set_number("custom_defrost_ice_tp_limit", -2.0)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_icing_rate") == 0
    assert openamber.get_label("set_custom_defrost_ice_tp_limit_val") == "-2.0 °C"
    openamber.set_number("custom_defrost_ice_tp_limit", -1.0)
    openamber.set_sensor("outdoor_humidity", 0.0)
    openamber.set_sensor("temperature_outside_ta", 0.0)


def test_ice_counter_resets_when_frost_melts_during_stop(clean_system):
    """With the compressor stopped and the coil above +1 °C for 10 min the frost has melted, so the ice counter goes
    back to 0. A shorter warm stop keeps the counter."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 100.0)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    openamber.advance_time(seconds=40 * 60, step_s=30)
    openamber.set_switch("heat_demand_switch", False)
    assert advance_until_state(openamber, "current_compressor_frequency", 0, max_s=600, step=10)
    # The counter only grows while heating with the compressor, so read it once the compressor is off
    openamber.advance_time(seconds=10, step_s=5)
    ice_load = openamber.get_entity("custom_defrost_ice_load_sensor")
    assert ice_load > 30
    # Coil only just above freezing: no melting
    openamber.set_sensor("evaporation_temperature_tp", 0.5)
    openamber.advance_time(seconds=15 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == ice_load
    # Coil at +3 °C: after 10 min the counter is back at 0
    openamber.set_sensor("evaporation_temperature_tp", 3.0)
    openamber.advance_time(seconds=9 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == ice_load
    openamber.advance_time(seconds=2 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    assert openamber.get_entity("custom_defrost_runtime_sensor") == 0
    openamber.set_sensor("outdoor_humidity", 0.0)


def test_ice_counter_resets_when_frost_melts_while_running(clean_system):
    """With the compressor running and the coil above +1 °C for 10 min the frost melts too, so the ice counter goes
    back to 0 (a mild night with the coil around 0..+2 °C must not keep a stale ice load)."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("outdoor_humidity", 100.0)
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -2.5)
    openamber.advance_time(seconds=40 * 60, step_s=30)
    openamber.set_sensor("evaporation_temperature_tp", 2.0)
    openamber.advance_time(seconds=60, step_s=30)
    openamber.step(ms=50)
    ice_load = openamber.get_entity("custom_defrost_ice_load_sensor")
    assert ice_load > 30
    assert openamber.get_entity("current_compressor_frequency") > 0
    openamber.advance_time(seconds=8 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == ice_load
    openamber.advance_time(seconds=2 * 60, step_s=30)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_ice_load_sensor") == 0
    # The runtime since the last defrost restarts too, and again once the coil cools down after a long warm spell
    assert openamber.get_entity("custom_defrost_runtime_sensor") <= 2
    openamber.advance_time(seconds=60 * 60, step_s=60)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_runtime_sensor") >= 30
    openamber.set_sensor("evaporation_temperature_tp", -1.5)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_runtime_sensor") <= 1
    assert openamber.get_entity("current_compressor_frequency") > 0
    openamber.set_sensor("outdoor_humidity", 0.0)


def test_heavy_defrost_resets_interval_to_minimum(clean_system):
    """A forced defrost up to 4:30 (2118 time) keeps the interval; a longer one means the interval was far too long, so
    it goes straight back to the minimum interval."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=45 * 60, step=30)
    _confirm_short_forced_defrost(openamber)
    assert openamber.get_entity("custom_defrost_interval_sensor") == 55

    # 4:15: some ice, the interval stays
    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=65 * 60, step=30)
    _confirm_forced_defrost(openamber, 4 * 60 + 15)
    assert openamber.get_entity("custom_defrost_interval_sensor") == 55

    # 5:00: heavy, back to the minimum interval
    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=65 * 60, step=30)
    _confirm_forced_defrost(openamber, 5 * 60)
    assert openamber.get_entity("custom_defrost_interval_sensor") == 35


def test_ble_outdoor_humidity_held_when_sensor_goes_quiet(clean_system):
    """When the BLE sensor goes quiet the last outdoor humidity is kept for 6 h, then it becomes invalid."""
    openamber = clean_system
    openamber.set_switch("ble_enabled_switch", True)
    openamber.set_select("outdoor_humidity_source_select", "BLE 1")
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(85.0, abs=0.5)

    # Silent sensor: still 85 % after 1 h (the reading itself times out after 10 min)
    openamber.set_number("mock_ble_1_temperature", -100)
    openamber.advance_time(seconds=60 * 60, step_s=60)
    openamber.step(ms=50)
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(85.0, abs=0.5)
    # Gone after 6 h
    openamber.advance_time(seconds=5 * 60 * 60 + 5 * 60, step_s=300)
    openamber.step(ms=50)
    humidity = openamber.get_entity("outdoor_humidity")
    assert humidity is None or humidity != humidity

    # Back: a fresh reading at once
    openamber.set_number("mock_ble_1_temperature", 5.0)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(85.0, abs=0.5)
    openamber.set_select("outdoor_humidity_source_select", "Geen")
    openamber.set_switch("ble_enabled_switch", False)
    openamber.advance_time(seconds=5, step_s=1)


def test_defrost_settings_menu(clean_system):
    """The 'Defrost' menu opens the sub-pages; the tiles follow the defrost control mode."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")

    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    openamber.set_switch("advanced_settings_enabled", True)
    openamber.step(ms=100)
    assert openamber.click("stab_advanced")
    openamber.step(ms=50)
    assert openamber.click("advanced_stab_defrost")
    openamber.step(ms=100)
    assert openamber.is_hidden("panel_advanced_page_defrost") is False
    # OpenAmber: not the outdoor unit's start temperatures
    assert openamber.is_hidden("defrost_stab_vocht") is False
    assert openamber.is_hidden("defrost_stab_start_temps") is True
    assert openamber.is_hidden("defrost_stab_end") is True
    assert openamber.is_hidden("defrost_stab_status") is False

    # Algemeen
    assert openamber.click("defrost_stab_general")
    openamber.step(ms=100)
    assert openamber.is_hidden("panel_advanced_page_defrost_general") is False
    assert openamber.is_hidden("set_custom_defrost_mode_row") is False
    assert openamber.is_hidden("set_custom_defrost_status_row") is True
    assert openamber.is_hidden("set_custom_defrost_min_runtime_row") is False
    assert openamber.get_label("set_custom_defrost_min_runtime_val") == "35 min"

    # Luchtvochtigheid
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    assert openamber.click("defrost_stab_vocht")
    openamber.step(ms=100)
    assert openamber.is_hidden("set_custom_defrost_ice_threshold_row") is False
    openamber.set_sensor("outdoor_humidity", 85.0)
    openamber.step(ms=50)
    assert openamber.get_label("set_custom_defrost_humidity_value_val") == "85%"
    assert openamber.is_hidden("set_custom_defrost_ice_threshold_row") is False
    assert openamber.get_label("set_custom_defrost_ice_threshold_val") == "90 Pa·h"
    openamber.set_number("custom_defrost_ice_threshold", 0.0)
    openamber.step(ms=50)
    assert openamber.get_label("set_custom_defrost_ice_threshold_val") == "Uit"
    openamber.set_number("custom_defrost_ice_threshold", 90.0)
    openamber.set_sensor("outdoor_humidity", 0.0)

    # Status
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    assert openamber.click("defrost_stab_status")
    openamber.step(ms=100)
    assert openamber.is_hidden("set_custom_defrost_status_row") is False
    assert openamber.is_hidden("set_custom_defrost_runtime_row") is False
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_label("set_custom_defrost_status_val").startswith("Bewaken")

    # Buitenunit: the outdoor unit's start temperatures instead of the interval (tiles on the menu page)
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.step(ms=50)
    assert openamber.is_hidden("defrost_stab_start_temps") is False
    assert openamber.is_hidden("set_custom_defrost_min_runtime_row") is True
    assert openamber.is_hidden("defrost_stab_vocht") is True
    assert openamber.is_hidden("defrost_stab_end") is False
    assert openamber.is_hidden("defrost_stab_status") is True
    openamber.set_switch("advanced_settings_enabled", False)
    openamber.step(ms=50)


def test_humidity_page_without_ble_sensor(clean_system):
    """Without a BLE humidity sensor (the simulator has no BLE) the source on Defrost > Algemeen shows 'Geen sensor
    beschikbaar' and is disabled, and the settings on Defrost > Luchtvochtigheid are disabled. Only BLE sensors are
    supported, there is no external option."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")

    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    openamber.set_switch("advanced_settings_enabled", True)
    openamber.step(ms=100)
    assert openamber.click("stab_advanced")
    openamber.step(ms=50)
    assert openamber.click("advanced_stab_defrost")
    openamber.step(ms=100)

    # Algemeen: the source dropdown, below the defrost control
    assert openamber.click("defrost_stab_general")
    openamber.step(ms=100)
    assert openamber.is_hidden("set_custom_defrost_humidity_source_row") is False
    source = openamber.get_widget("set_custom_defrost_humidity_source_dd")
    assert source["text"] == "Geen sensor beschikbaar"
    assert source["disabled"] is True
    assert openamber.is_disabled("set_custom_defrost_humidity_source_row")

    # Luchtvochtigheid: the settings are disabled
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    assert openamber.click("defrost_stab_vocht")
    openamber.step(ms=100)
    for row in ("set_custom_defrost_humidity_value_row",
                "set_custom_defrost_ice_threshold_row", "set_custom_defrost_ice_tp_limit_row",
                "set_custom_defrost_ice_load_row"):
        assert openamber.is_hidden(row) is False, row
        assert openamber.is_disabled(row), row
    # The step buttons inside the rows are disabled too
    assert openamber.is_disabled("set_custom_defrost_ice_threshold_val")

    # Buitenunit: humidity does not matter, so the source is hidden
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.step(ms=50)
    assert openamber.click("defrost_stab_general")
    openamber.step(ms=100)
    assert openamber.is_hidden("set_custom_defrost_humidity_source_row") is True

    openamber.set_switch("advanced_settings_enabled", False)
    openamber.step(ms=50)


def test_humidity_from_simulated_ble_sensor(clean_system):
    """With Bluetooth on, the simulated BLE sensor 1 (paired in slot 1, 5 °C / 85 %) can be picked as outdoor humidity
    source on Defrost > Algemeen; the humidity settings become active and show its humidity."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_switch("ble_enabled_switch", True)
    openamber.advance_time(seconds=15, step_s=1)

    assert openamber.click("nav_settings")
    openamber.step(ms=100)
    openamber.set_switch("advanced_settings_enabled", True)
    openamber.step(ms=100)
    assert openamber.click("stab_advanced")
    openamber.step(ms=50)
    assert openamber.click("advanced_stab_defrost")
    openamber.step(ms=100)
    assert openamber.click("defrost_stab_general")
    openamber.step(ms=100)

    # A paired sensor is available, none chosen yet: the dropdown is enabled and shows "Geen"
    source = openamber.get_widget("set_custom_defrost_humidity_source_dd")
    assert source["disabled"] is False
    assert source["text"] == "Geen"

    # Pick sensor 1
    assert openamber.set_dropdown("set_custom_defrost_humidity_source_dd", 1)
    openamber.advance_time(seconds=10, step_s=1)
    assert openamber.get_entity("outdoor_humidity_source_select") == "BLE 1"
    assert openamber.get_entity("outdoor_humidity") == pytest.approx(85.0, abs=0.5)
    assert openamber.get_widget("set_custom_defrost_humidity_source_dd")["text"].startswith("BTHome")

    # Luchtvochtigheid: settings enabled, humidity of the BLE sensor
    assert openamber.click("settings_menu_back_btn")
    openamber.step(ms=100)
    assert openamber.click("defrost_stab_vocht")
    openamber.step(ms=100)
    for row in ("set_custom_defrost_humidity_value_row",
                "set_custom_defrost_ice_threshold_row", "set_custom_defrost_ice_tp_limit_row",
                "set_custom_defrost_ice_load_row"):
        assert not openamber.is_disabled(row), row
    assert openamber.get_label("set_custom_defrost_humidity_value_val") == "85%"

    # Bluetooth off: back to no source, settings disabled again
    openamber.set_switch("ble_enabled_switch", False)
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("outdoor_humidity_source_select") == "Geen"
    assert openamber.is_disabled("set_custom_defrost_ice_threshold_row")

    openamber.set_switch("advanced_settings_enabled", False)
    openamber.step(ms=50)


def test_control_mode_written_once_per_change_and_after_restart(clean_system):
    """3274 is written like the frequency tables: on a mode change and at initialization after a (simulated) restart,
    not rewritten periodically."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("defrost_control_mode_select") == "Master"

    # Something else puts 3274 back to the outdoor unit: OpenAmber does not keep rewriting it
    openamber.set_select("defrost_control_mode_select", "Buitenunit")
    openamber.advance_time(seconds=3 * 60, step_s=10)
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit"

    # After a restart the mode is kept and 3274 is written once again
    assert openamber.set_switch("mock_simulate_esp_restart", True)
    openamber.advance_time(seconds=20, step_s=1)
    assert openamber.get_entity("defrost_control_select") == "OpenAmber"
    assert openamber.get_entity("defrost_control_mode_select") == "Master"

    # A mode change writes it once more
    openamber.set_select("defrost_control_select", "Buitenunit")
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("defrost_control_mode_select") == "Buitenunit"


def test_defrost_over_three_minutes_keeps_interval(clean_system):
    """A forced defrost with a 2118 time of about 3:20 had ice (light to clearly white frost on the camera, 28 Nov 2026),
    so it is not 'short': the adaptive interval stays the same instead of growing 20 min."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    openamber.set_sensor("evaporation_temperature_tp", -3.0)
    assert advance_until_state(openamber, "custom_defrost_status", "Aangevraagd", max_s=45 * 60, step=30)
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.set_sensor("evaporation_temperature_tp", 8.0)
    openamber.advance_time(seconds=190, step_s=10)
    _end_defrost_by_unit(openamber)
    duration = openamber.get_entity("custom_defrost_last_duration")
    assert 195 <= duration <= 220, duration
    assert openamber.get_entity("custom_defrost_interval_sensor") == 35


def _request_by_interval(openamber):
    """Heat past the interval with a cold coil until OpenAmber writes working mode 4."""
    _wait_for_interval(openamber)
    openamber.set_sensor("evaporation_temperature_tp", -8.0)
    assert advance_until_state(openamber, "working_mode_switch", "Geforceerde defrost", max_s=CONFIRM_S + 60, step=5)


def test_manual_defrost_refused_in_lock_then_requested(clean_system):
    """'Forceren' is refused within 30 min compressor time after a defrost and otherwise goes out as trigger
    'Handmatig' through the normal request."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)

    assert openamber.click("custom_defrost_force_modal_ok_button")
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("working_mode_switch") == "Verwarmen", "Refused within the outdoor unit's lock"

    openamber.advance_time(seconds=31 * 60, step_s=30)
    assert openamber.click("custom_defrost_force_modal_ok_button")
    openamber.advance_time(seconds=5, step_s=1)
    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost"
    assert openamber.get_entity("custom_defrost_last_trigger") == "Handmatig"
    assert openamber.get_entity("custom_defrost_status") == "Aangevraagd"
    _confirm_short_forced_defrost(openamber)


def test_manual_defrost_not_requested_without_ta(clean_system):
    """Without an outdoor temperature (Ta unavailable) a manual request does not go out."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)
    openamber.advance_time(seconds=31 * 60, step_s=30)

    openamber.set_sensor("temperature_outside_ta", float("nan"))
    assert openamber.click("custom_defrost_force_modal_ok_button")
    openamber.advance_time(seconds=10, step_s=1)
    assert openamber.get_entity("working_mode_switch") == "Verwarmen", "No request without Ta"
    assert openamber.get_entity("custom_defrost_status") == "Bewaken"

    # The manual request was dropped: Ta coming back does not start it afterwards.
    openamber.set_sensor("temperature_outside_ta", 0.0)
    openamber.advance_time(seconds=10, step_s=1)
    assert openamber.get_entity("working_mode_switch") == "Verwarmen"


def test_compressor_stop_during_request_cancels_without_error(clean_system):
    """When the compressor stops before the outdoor unit starts the defrost, the request is taken back without TO10."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)
    _request_by_interval(openamber)

    openamber.set_number("mock_compressor_frequency_override", 0.0)
    openamber.advance_time(seconds=10, step_s=1)
    assert openamber.get_entity("working_mode_switch") != "Geforceerde defrost"
    assert openamber.get_entity("error_defrost_start_timeout") is False
    openamber.set_number("mock_compressor_frequency_override", -1.0)


def test_dhw_keeps_compressor_running_during_request(clean_system):
    """During DHW the request works the same way: the DHW controller keeps the compressor running until 2118 rises
    and then defrosts as usual."""
    openamber = clean_system
    _configure(openamber, "OpenAmber")
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.advance_time(seconds=400, step_s=20)
    openamber.step(ms=50)
    assert openamber.get_entity("state_machine_state_dhw") == "Compressor running"
    _run_dhw_unit_defrost(openamber)

    # The tank warms up slowly, so DHW keeps heating with the compressor (no backup heater for a slow rise)
    # The coil turns cold after the interval; the tank keeps warming during the 10 min Tp hold.
    requested = False
    for second in range(0, 50 * 60, 10):
        if second == 36 * 60:
            openamber.set_sensor("evaporation_temperature_tp", -8.0)
        if second % 60 == 0:
            openamber.set_sensor("dhw_temperature_tw_sensor", 38.0 + second / 60 * 0.25)
        openamber.advance_time(seconds=10, step_s=10)
        if openamber.get_entity("working_mode_switch") == "Geforceerde defrost":
            requested = True
            break
    assert requested
    assert second >= 45 * 60, "Not before the interval and the 10 min Tp hold"
    assert openamber.get_entity("state_machine_state_dhw") == "Compressor running"
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0
    openamber.advance_time(seconds=60, step_s=10)
    assert openamber.get_entity("working_mode_switch") == "Geforceerde defrost", "No working mode written during the request"

    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("state_machine_state_dhw") == "Defrosting"
    _end_defrost_by_unit(openamber)
    openamber.set_sensor("dhw_temperature_tw_sensor", 52.0)


def _run_dhw_unit_defrost(openamber):
    """A defrost by the outdoor unit during DHW; this resets the runtime counter."""
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=10, step_s=5)
    assert openamber.get_entity("custom_defrost_runtime_sensor") == 0
    assert advance_until_state(openamber, "state_machine_state_dhw", "Compressor running", max_s=400)


def _request_pending(openamber):
    """Heat past the interval with a cold coil until working mode 4 is written (the outdoor unit has not started yet)."""
    _configure(openamber, "OpenAmber")
    _heat_and_reset_runtime(openamber)
    _request_by_interval(openamber)
    assert openamber.get_entity("custom_defrost_status") == "Aangevraagd"


def _assert_safety_stop_keeps_standby(openamber):
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Standby", "A safety stop writes standby, also in a defrost"
    # Past the confirm timeout and the end of a defrost: nothing writes heating back and no TO10.
    openamber.set_binary_sensor("defrost_active_sensor", False)
    openamber.advance_time(seconds=180, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("working_mode_switch") == "Standby"
    assert openamber.get_entity("error_defrost_start_timeout") is False


def test_safety_stop_during_pending_request(clean_system):
    """A safety stop while working mode 4 is requested writes standby and drops the request without heating or TO10."""
    openamber = clean_system
    _request_pending(openamber)
    openamber.set_binary_sensor("error_compressor_start_timeout", True)
    _assert_safety_stop_keeps_standby(openamber)


def test_safety_stop_during_forced_defrost(clean_system):
    """A safety stop during a forced defrost (2118 on) writes standby; the end of the defrost does not restore heating."""
    openamber = clean_system
    _request_pending(openamber)
    openamber.set_binary_sensor("defrost_active_sensor", True)
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("custom_defrost_status") == "Ontdooien"
    openamber.set_binary_sensor("error_compressor_start_timeout", True)
    _assert_safety_stop_keeps_standby(openamber)
