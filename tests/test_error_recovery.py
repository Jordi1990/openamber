"""Automatic recovery after an error ("Automatisch herstel na fout", ErrorRecovery).

OpenAmber's own errors that are safe to retry (TO01-TO03, TO05-TO10) are reset after the wait time, at most the
configured number of times per error in 24 h; after that the error stays active until it is reset by hand.
TO04 (3-way valve) and TO11 (zone supply too high) are never reset automatically.

The attempts are kept per error for the lifetime of the firmware, so every test uses its own error.
"""

from helpers import advance_until_state


def _enable(openamber, delay_min=5, max_attempts=3):
    openamber.set_number("error_recovery_delay", delay_min)
    openamber.set_number("error_recovery_max_attempts", max_attempts)
    openamber.set_switch("error_recovery_enabled", True)


def _raise(openamber, error_id):
    assert openamber.set_binary_sensor(error_id, True) is True
    openamber.step(ms=100)
    assert openamber.get_entity(error_id) is True
    assert openamber.get_entity("error_active") is True


def test_error_is_reset_after_the_wait_time(clean_system):
    """TO08 stays active during the wait time, is reset after it, and heating may start again."""
    openamber = clean_system
    _enable(openamber, delay_min=5)
    _raise(openamber, "error_water_delta_t_too_high")

    openamber.advance_time(seconds=270, step_s=5)
    openamber.step(ms=100)
    assert openamber.get_entity("error_water_delta_t_too_high") is True, "The error must stay active during the wait"

    assert advance_until_state(openamber, "error_water_delta_t_too_high", False, max_s=60, step=5), (
        "The error must be reset once it has been active for the wait time"
    )
    assert openamber.get_entity("error_active") is False


def test_attempts_per_24h_are_limited(clean_system):
    """With 2 attempts per 24 h TO07 is reset twice; the third occurrence stays until a manual reset."""
    openamber = clean_system
    _enable(openamber, delay_min=5, max_attempts=2)
    for attempt in (1, 2):
        _raise(openamber, "error_compressor_unexpected_stop")
        assert advance_until_state(openamber, "error_compressor_unexpected_stop", False, max_s=330, step=5), (
            f"Attempt {attempt} must reset the error"
        )

    _raise(openamber, "error_compressor_unexpected_stop")
    openamber.advance_time(seconds=1200, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("error_compressor_unexpected_stop") is True, (
        "After the attempts of 24 h are used up the error must stay active"
    )

    # Raising the limit does not reset an error that was already given up: it needs a person.
    openamber.set_number("error_recovery_max_attempts", 5)
    openamber.advance_time(seconds=60, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("error_compressor_unexpected_stop") is True

    openamber.set_switch("reset_start_timeout_errors_switch", True)
    openamber.step(ms=100)
    assert openamber.get_entity("error_compressor_unexpected_stop") is False


def test_attempts_expire_after_24h(clean_system):
    """An attempt older than 24 h no longer counts: TO10 is reset again the next day."""
    openamber = clean_system
    _enable(openamber, delay_min=5, max_attempts=1)
    _raise(openamber, "error_defrost_start_timeout")
    assert advance_until_state(openamber, "error_defrost_start_timeout", False, max_s=330, step=5)

    # Within 24 h: the single attempt is used.
    _raise(openamber, "error_defrost_start_timeout")
    openamber.advance_time(seconds=600, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("error_defrost_start_timeout") is True
    openamber.set_switch("reset_start_timeout_errors_switch", True)

    openamber.advance_time(seconds=24 * 3600, step_s=60)
    _raise(openamber, "error_defrost_start_timeout")
    assert advance_until_state(openamber, "error_defrost_start_timeout", False, max_s=330, step=5), (
        "After 24 h the error must be reset automatically again"
    )


def test_no_recovery_when_disabled(clean_system):
    """With the switch off TO09 stays active; turning it on resets it once the wait time has passed."""
    openamber = clean_system
    _enable(openamber, delay_min=5)
    openamber.set_switch("error_recovery_enabled", False)
    _raise(openamber, "error_pump_flow_missing")

    openamber.advance_time(seconds=900, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("error_pump_flow_missing") is True, "No automatic reset with the switch off"

    openamber.set_switch("error_recovery_enabled", True)
    assert advance_until_state(openamber, "error_pump_flow_missing", False, max_s=30, step=5)


def test_valve_and_max_supply_errors_are_not_recovered(clean_system):
    """TO04 and TO11 protect the heating circuit against too hot water and always need a manual reset."""
    openamber = clean_system
    _enable(openamber, delay_min=5)
    _raise(openamber, "error_three_way_valve_state_timeout")
    _raise(openamber, "error_supply_temperature_too_high")

    openamber.advance_time(seconds=1800, step_s=10)
    openamber.step(ms=100)
    assert openamber.get_entity("error_three_way_valve_state_timeout") is True
    assert openamber.get_entity("error_supply_temperature_too_high") is True


def test_modbus_timeout_waits_for_the_connection(clean_system):
    """TO05 is only reset once both units answer again, not while the connection is still down."""
    openamber = clean_system
    _enable(openamber, delay_min=5)
    try:
        assert openamber.set_switch("mock_modbus_inside_offline", True)
        assert advance_until_state(openamber, "error_modbus_connection_timeout", True, max_s=300, step=5)

        openamber.advance_time(seconds=900, step_s=10)
        openamber.step(ms=100)
        assert openamber.get_entity("error_modbus_connection_timeout") is True, (
            "TO05 must stay active while the connection is down"
        )

        openamber.set_switch("mock_modbus_inside_offline", False)
        assert advance_until_state(openamber, "error_modbus_connection_timeout", False, max_s=120, step=5), (
            "TO05 must be reset once the connection is back"
        )
    finally:
        openamber.set_switch("mock_modbus_inside_offline", False)
        openamber.advance_time(seconds=30, step_s=5)


def test_display_settings_page(clean_system):
    """The settings page under Algemeen > Automatisch herstel follows the entities."""
    openamber = clean_system
    _enable(openamber, delay_min=20, max_attempts=4)
    openamber.step(ms=100)
    assert openamber.get_label("set_error_recovery_delay_val") == "20 min"
    assert openamber.get_label("set_error_recovery_max_val") == "4"
