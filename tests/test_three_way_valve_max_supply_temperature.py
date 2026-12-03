"""3-way valve check during DHW: maximum supply temperature of zone 1 (TO04).

While DHW heats, the 3-way valve must keep the hot DHW water out of the heating circuit. The check compares Tc with
an absolute limit, "Maximale aanvoertemperatuur zone 1" (max_supply_temperature_zone1, default 50 °C), like the
maximum zone supply temperature of the original controller:

- Tc above the limit for 2 minutes during a DHW run (compressor or backup heater on) raises TO04 and stops;
- Tc at the limit, or above it for a shorter time, does nothing;
- the heating setpoint and Tuo play no part, so a warm Tc near the valve during a hot water draw does not trip it;
- when Tc is already above the limit as the run starts (water left from heating at a higher supply temperature),
  Tc must rise 3 °C above its lowest value of the run; the next run starts from the configured limit again;
- once Tc has cooled to the maximum during such a run, the configured maximum applies again;
- with mixing valves on both zones the limit is the higher of the two zone maximums; otherwise it is the zone 1
  maximum (Tc is the zone 1 supply, held at that maximum while heating);
- space heating above the maximum raises TO11, not TO04 (test_max_supply_temperature_heating.py).
"""

from helpers import advance_until_state, start_space_heating

VALVE_CHECK_TIME_S = 120


def _start_dhw_run(openamber, tc=30.0):
    """Start a DHW run from idle and advance until the compressor runs for DHW."""
    openamber.set_sensor("heat_cool_temperature_tc", tc)
    openamber.set_sensor("outlet_temperature_tuo", 45.0)
    openamber.set_sensor("inlet_temperature_tui", 40.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 40.0)
    openamber.step(ms=50)
    assert openamber.get_entity("dhw_demand_active_sensor") is True
    assert advance_until_state(openamber, "state_machine_state_main", "DHW", max_s=300), (
        f"Never switched to DHW (main: {openamber.get_entity('state_machine_state_main')})"
    )
    # Wait for the compressor to really run (measured frequency): only then the valve check takes its Tc start
    # value, so a Tc set by the test afterwards is never taken as the start value.
    for _ in range(60):
        if int(openamber.get_entity("compressor_control_select") or 0) > 0 and \
                float(openamber.get_entity("current_compressor_frequency") or 0) > 0:
            break
        openamber.advance_time(seconds=5, step_s=5)
        openamber.step(ms=50)
    assert float(openamber.get_entity("current_compressor_frequency") or 0) > 0, (
        f"Compressor never started for DHW (DHW state: {openamber.get_entity('state_machine_state_dhw')})"
    )
    # A few controller updates with the compressor running, so the check has its start value.
    openamber.advance_time(seconds=10, step_s=5)
    openamber.step(ms=50)
    assert openamber.get_entity("three_way_valve_dhw_switch") is True


def _set_temperatures(openamber, tc, tuo, tui):
    openamber.set_sensor("heat_cool_temperature_tc", tc)
    openamber.set_sensor("outlet_temperature_tuo", tuo)
    openamber.set_sensor("inlet_temperature_tui", tui)
    openamber.step(ms=50)


def _advance(openamber, seconds, step_s=5):
    openamber.advance_time(seconds=seconds, step_s=step_s)
    openamber.step(ms=50)


def _to04(openamber):
    return openamber.get_entity("error_three_way_valve_state_timeout")


def _assert_stopped_by_to04(openamber):
    assert _to04(openamber) is True, "TO04 expected"
    assert openamber.get_entity("error_active") is True
    assert openamber.get_entity("state_machine_state_dhw") == "Idle", "DHW must stop on TO04"
    # The compressor is requested off at once; the outdoor unit runs down.
    assert int(openamber.get_entity("compressor_control_select") or 0) == 0


def test_hot_water_draw_with_warm_tc_does_not_trip(clean_system):
    """Hot water is drawn during the DHW run: the tank cools, Tuo drops towards Tc, while Tc near the valve is warm
    by conduction. With a low heating setpoint this tripped the previous check (Tc above setpoint + stop delta + 5 °C
    with Tuo - Tc below 5 °C). Tc stays below the maximum supply temperature, so no TO04."""
    openamber = clean_system
    # Low heating setpoint (mild weather): 30 °C target, 2 °C stop delta.
    openamber.set_climate("pid_heat_temperature_control", target_temperature=30.0)
    _start_dhw_run(openamber, tc=32.0)

    # Normal DHW heating: Tc warms up near the valve.
    _set_temperatures(openamber, tc=40.0, tuo=48.0, tui=43.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False

    # Showering: cold water enters the tank, Tw, Tui and Tuo drop; Tc stays warm.
    openamber.set_sensor("dhw_temperature_tw_sensor", 36.0)
    _set_temperatures(openamber, tc=41.0, tuo=42.0, tui=37.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False
    assert openamber.get_entity("error_active") is False
    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0, "DHW keeps heating"

    # Tc creeps up to the limit itself: still fine.
    _set_temperatures(openamber, tc=50.0, tuo=51.0, tui=46.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False


def test_valve_stuck_on_heating_circuit_raises_to04(clean_system):
    """The valve stays on the heating circuit: the DHW water flows through the floor and Tc follows Tuo above the
    maximum. TO04 after 2 minutes, not earlier, and the run stops."""
    openamber = clean_system
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=46.0, tuo=48.0, tui=43.0)
    _advance(openamber, 180)
    assert _to04(openamber) is False, "Below the maximum: no TO04"

    _set_temperatures(openamber, tc=53.0, tuo=55.0, tui=50.0)
    _advance(openamber, VALVE_CHECK_TIME_S - 20)
    assert _to04(openamber) is False, "TO04 must wait 2 minutes"

    _advance(openamber, 40)
    _assert_stopped_by_to04(openamber)


def test_tc_at_the_maximum_does_not_trip(clean_system):
    """Precisely the maximum is allowed; 1 °C above it is not."""
    openamber = clean_system
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=50.0, tuo=53.0, tui=48.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False

    _set_temperatures(openamber, tc=51.0, tuo=53.0, tui=48.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_short_excursions_above_the_maximum_do_not_trip(clean_system):
    """Tc above the maximum for less than 2 minutes at a time restarts the wait each time it drops below."""
    openamber = clean_system
    _start_dhw_run(openamber, tc=30.0)

    for _ in range(3):
        _set_temperatures(openamber, tc=53.0, tuo=54.0, tui=49.0)
        _advance(openamber, 90)
        assert _to04(openamber) is False
        _set_temperatures(openamber, tc=47.0, tuo=54.0, tui=49.0)
        _advance(openamber, 30)
        assert _to04(openamber) is False

    assert openamber.get_entity("state_machine_state_main") == "DHW"
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0


def test_configured_maximum_is_used(clean_system):
    """A low maximum (floor heating) trips at a lower Tc; a high maximum (radiators) allows a hotter Tc."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 60.0)
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=55.0, tuo=57.0, tui=52.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False, "55 °C is below a maximum of 60 °C"

    # Lowered during the run: the new value applies at once.
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    _set_temperatures(openamber, tc=42.0, tuo=57.0, tui=52.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_space_heating_above_the_maximum_gives_no_to04(clean_system):
    """The 3-way valve check belongs to DHW: space heating above the maximum raises the heating error TO11
    (test_max_supply_temperature_heating.py), not TO04."""
    openamber = clean_system
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    start_space_heating(openamber, tc=38.0, target=44.0)
    _set_temperatures(openamber, tc=43.0, tuo=45.0, tui=41.0)
    _advance(openamber, 300, step_s=10)
    assert _to04(openamber) is False
    assert openamber.get_entity("error_supply_temperature_too_high") is True


def _hot_switch_with_tc_above_the_maximum(openamber):
    """Heating with a mixing valve in zone 1 (Tv1 at 35 °C) while Tc is 43 °C, above the zone 1 maximum of 40 °C:
    the zone is protected by its mixing valve, so the compressor keeps running. Then DHW takes it over (hot switch)
    and the check takes Tc 43 °C as its start value: limit 46 °C."""
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    openamber.set_switch("mixing_valve_zone1_enabled", True)
    openamber.set_sensor("heat_cool_temperature_tv1", 35.0)
    openamber.set_sensor("dhw_temperature_tw_sensor", 51.0)
    start_space_heating(openamber, tc=38.0, target=44.0)
    _set_temperatures(openamber, tc=43.0, tuo=45.0, tui=41.0)
    _advance(openamber, 60, step_s=10)
    assert openamber.get_entity("state_machine_state_heat_cool") == "Compressor running"

    # DHW demand: hot switch, the compressor keeps running.
    openamber.set_sensor("dhw_temperature_tw_sensor", 38.0)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_main", "DHW", max_s=300)
    assert int(openamber.get_entity("compressor_control_select") or 0) > 0
    # Let the DHW controller run with the hot heating water at Tc, so the check takes 43 °C as its start value.
    _advance(openamber, 10)


def test_hot_switch_with_tc_above_the_maximum_needs_a_rise(clean_system):
    """The heating water at Tc only cools down with the valve on DHW: no TO04 within 3 °C of its lowest value. A
    rise of more than 3 °C still shows a valve that lets the DHW water through."""
    openamber = clean_system
    _hot_switch_with_tc_above_the_maximum(openamber)

    _set_temperatures(openamber, tc=46.0, tuo=48.0, tui=43.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False
    _set_temperatures(openamber, tc=42.0, tuo=48.0, tui=43.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False

    # Tc follows the DHW water: TO04.
    _set_temperatures(openamber, tc=48.0, tuo=50.0, tui=45.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_start_margin_ends_once_tc_has_cooled_to_the_maximum(clean_system):
    """Once the heating water has cooled to the maximum, the configured maximum applies again for the rest of the
    run: a later rise above it trips, also within 3 °C of the start value."""
    openamber = clean_system
    _hot_switch_with_tc_above_the_maximum(openamber)

    _set_temperatures(openamber, tc=39.0, tuo=48.0, tui=43.0)
    _advance(openamber, 30)
    assert _to04(openamber) is False

    _set_temperatures(openamber, tc=42.0, tuo=48.0, tui=43.0)
    _advance(openamber, VALVE_CHECK_TIME_S - 20)
    assert _to04(openamber) is False, "TO04 must wait 2 minutes"
    _advance(openamber, 40)
    _assert_stopped_by_to04(openamber)


def test_rise_after_cooling_above_the_maximum_trips(clean_system):
    """The margin counts from the lowest Tc of the run: the heating water cools to 41 °C (still above the maximum of
    40 °C). A rise to 44 °C stays within the margin, a rise to 45 °C does not: TO04, although the start value of
    43 °C plus the margin would allow 46 °C."""
    openamber = clean_system
    _hot_switch_with_tc_above_the_maximum(openamber)

    _set_temperatures(openamber, tc=41.0, tuo=48.0, tui=43.0)
    _advance(openamber, 60)
    _set_temperatures(openamber, tc=44.0, tuo=48.0, tui=43.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    assert _to04(openamber) is False, "44 °C is within 3 °C of the lowest Tc of 41 °C"

    _set_temperatures(openamber, tc=45.0, tuo=50.0, tui=45.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_next_run_starts_from_the_configured_maximum(clean_system):
    """The Tc start value of a run does not carry over: a later run from idle trips at the configured maximum."""
    openamber = clean_system
    _hot_switch_with_tc_above_the_maximum(openamber)

    # First run: hot switch with Tc 43 °C, the limit is 46 °C. The run ends normally.
    _set_temperatures(openamber, tc=45.0, tuo=48.0, tui=43.0)
    _advance(openamber, 300)
    assert _to04(openamber) is False
    openamber.set_switch("heat_demand_switch", False)
    openamber.set_sensor("dhw_temperature_tw_sensor", 52.0)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_dhw", "Idle", max_s=900)
    assert advance_until_state(openamber, "state_machine_state_main", "Heat/Cool", max_s=900)
    assert _to04(openamber) is False

    # Wait out the minimum off time, then a new run from idle with a cool Tc.
    _advance(openamber, 300, step_s=10)
    _start_dhw_run(openamber, tc=30.0)
    _set_temperatures(openamber, tc=43.0, tuo=48.0, tui=43.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_to04_reset_allows_a_new_run(clean_system):
    """After TO04 and a reset, a new DHW run with the valve in order runs without a new error."""
    openamber = clean_system
    _start_dhw_run(openamber, tc=30.0)
    _set_temperatures(openamber, tc=53.0, tuo=55.0, tui=50.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)

    _set_temperatures(openamber, tc=30.0, tuo=35.0, tui=32.0)
    openamber.set_switch("reset_start_timeout_errors_switch", True)
    openamber.step(ms=50)
    assert _to04(openamber) is False
    _advance(openamber, 300, step_s=10)

    _start_dhw_run(openamber, tc=30.0)
    _set_temperatures(openamber, tc=38.0, tuo=48.0, tui=43.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False
    assert openamber.get_entity("state_machine_state_main") == "DHW"


def test_start_just_below_or_at_the_maximum_uses_the_maximum(clean_system):
    """The start margin only applies when Tc starts above the maximum: a run starting just below or exactly at
    it trips at the configured maximum."""
    openamber = clean_system
    for start_tc in (49.0, 50.0):
        _start_dhw_run(openamber, tc=start_tc)
        _set_temperatures(openamber, tc=51.0, tuo=53.0, tui=48.0)
        _advance(openamber, VALVE_CHECK_TIME_S + 20)
        _assert_stopped_by_to04(openamber)

        # Reset and let the system come back to idle for the next start value.
        _set_temperatures(openamber, tc=30.0, tuo=35.0, tui=32.0)
        openamber.set_sensor("dhw_temperature_tw_sensor", 55.0)
        openamber.set_switch("reset_start_timeout_errors_switch", True)
        openamber.step(ms=50)
        assert _to04(openamber) is False
        _advance(openamber, 400, step_s=10)


def _set_mixing_valves(openamber, zone1, zone2):
    openamber.set_switch("mixing_valve_zone1_enabled", zone1)
    openamber.set_switch("mixing_valve_zone2_enabled", zone2)
    openamber.set_sensor("heat_cool_temperature_tv1", 28.0)
    openamber.set_sensor("heat_cool_temperature_tv2", 28.0)
    openamber.step(ms=50)


def test_both_zones_mixed_use_the_higher_maximum(clean_system):
    """Mixing valves on both zones: Tc heats for the hottest zone and each valve mixes down, so Tc may reach the
    higher maximum (zone 2 radiators) although zone 1 (floor heating) has a low maximum."""
    openamber = clean_system
    _set_mixing_valves(openamber, zone1=True, zone2=True)
    assert openamber.set_number("max_supply_temperature_zone1", 35.0)
    assert openamber.set_number("max_supply_temperature_zone2", 55.0)
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=50.0, tuo=56.0, tui=51.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False, "50 °C is below the zone 2 maximum of 55 °C"

    _set_temperatures(openamber, tc=57.0, tuo=58.0, tui=53.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_both_zones_mixed_with_zone1_the_higher_maximum(clean_system):
    """Mixing valves on both zones with the higher maximum on zone 1: that one is the limit."""
    openamber = clean_system
    _set_mixing_valves(openamber, zone1=True, zone2=True)
    assert openamber.set_number("max_supply_temperature_zone1", 45.0)
    assert openamber.set_number("max_supply_temperature_zone2", 35.0)
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=42.0, tuo=50.0, tui=45.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False, "42 °C is below the zone 1 maximum of 45 °C"

    _set_temperatures(openamber, tc=47.0, tuo=50.0, tui=45.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_only_zone2_mixed_uses_the_zone1_maximum(clean_system):
    """Only zone 2 has a mixing valve: Tc is the zone 1 supply, held at the zone 1 maximum while heating, so the
    zone 1 maximum is the limit. A lower or higher zone 2 maximum does not change it."""
    openamber = clean_system
    _set_mixing_valves(openamber, zone1=False, zone2=True)
    assert openamber.set_number("max_supply_temperature_zone1", 50.0)
    assert openamber.set_number("max_supply_temperature_zone2", 35.0)
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=45.0, tuo=52.0, tui=47.0)
    _advance(openamber, 600)
    assert _to04(openamber) is False, "45 °C is above the zone 2 maximum but below the zone 1 maximum"

    # A higher zone 2 maximum does not raise the limit either.
    assert openamber.set_number("max_supply_temperature_zone2", 65.0)
    _set_temperatures(openamber, tc=53.0, tuo=56.0, tui=51.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_only_zone1_mixed_uses_the_zone1_maximum(clean_system):
    """Only zone 1 has a mixing valve: the zone 1 maximum is the limit, the zone 2 maximum plays no part."""
    openamber = clean_system
    _set_mixing_valves(openamber, zone1=True, zone2=False)
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    assert openamber.set_number("max_supply_temperature_zone2", 60.0)
    _start_dhw_run(openamber, tc=30.0)

    _set_temperatures(openamber, tc=43.0, tuo=50.0, tui=45.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)


def test_lowering_the_maximum_during_a_run_adds_no_start_margin(clean_system):
    """The start margin is decided at the run start: a run that started below the maximum keeps the plain maximum
    when the maximum is lowered below Tc during the run."""
    openamber = clean_system
    _start_dhw_run(openamber, tc=45.0)
    assert openamber.set_number("max_supply_temperature_zone1", 40.0)
    _set_temperatures(openamber, tc=45.0, tuo=52.0, tui=47.0)
    _advance(openamber, VALVE_CHECK_TIME_S + 20)
    _assert_stopped_by_to04(openamber)
