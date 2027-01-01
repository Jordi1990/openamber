"""Flow switch that drops out slowly after a pump stop (TO03).

Pump P0 stops on its PWM command, but the flow switch (1212) can keep reporting flow for minutes. After
PUMP_STOP_TIMEOUT_S (120 s) the controller goes idle anyway and raises TO03. TO03 is a warning, not an error:
it must not block heating or DHW, and it clears itself once the flow switch drops out.
"""

from helpers import advance_until_state, start_space_heating

STUCK = "mock_flow_switch_stuck"
WARNING = "error_pump_stop_timeout"


def _stop_heating_until_idle(openamber):
    openamber.set_switch("heat_demand_switch", False)
    openamber.step(ms=50)
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Wait pump stop", max_s=1800, step=5), (
        f"Never reached 'Wait pump stop' (state: {openamber.get_entity('state_machine_state_heat_cool')})"
    )
    assert openamber.get_entity(WARNING) is False, "No TO03 before the timeout"
    assert advance_until_state(openamber, "state_machine_state_heat_cool", "Idle", max_s=180, step=5), (
        f"Never went idle after the pump stop timeout (state: {openamber.get_entity('state_machine_state_heat_cool')})"
    )


def _cleanup(openamber):
    openamber.set_switch(STUCK, False)
    openamber.set_switch("heat_demand_switch", False)
    openamber.set_switch("reset_start_timeout_errors_switch", True)
    openamber.advance_time(seconds=30, step_s=5)
    openamber.step(ms=50)


def test_slow_flow_switch_raises_warning_not_error_and_clears_itself(clean_system):
    """The flow switch stays high after the pump stop: TO03 is a warning, and it clears when the switch drops."""
    openamber = clean_system
    start_space_heating(openamber)
    try:
        openamber.set_switch(STUCK, True)
        openamber.step(ms=50)
        _stop_heating_until_idle(openamber)

        assert openamber.get_entity(WARNING) is True, "TO03 after the pump stop timeout"
        assert openamber.get_entity("warning_active") is True, "TO03 is a warning"
        assert openamber.get_entity("error_active") is False, "TO03 must not be an error"

        # The flow switch drops out: the warning clears itself, no reset needed.
        openamber.set_switch(STUCK, False)
        openamber.advance_time(seconds=5, step_s=1)
        openamber.step(ms=50)
        assert openamber.get_entity(WARNING) is False, "TO03 must clear once the flow switch drops out"
        assert openamber.get_entity("warning_active") is False
    finally:
        _cleanup(openamber)


def test_heating_starts_again_while_flow_switch_still_high(clean_system):
    """With TO03 active and the flow switch still high, new heat demand starts the compressor again."""
    openamber = clean_system
    start_space_heating(openamber)
    try:
        openamber.set_switch(STUCK, True)
        openamber.step(ms=50)
        _stop_heating_until_idle(openamber)
        assert openamber.get_entity(WARNING) is True

        openamber.set_switch("heat_demand_switch", True)
        openamber.step(ms=50)
        assert advance_until_state(openamber, "state_machine_state_heat_cool", "Compressor running", max_s=1800), (
            f"Heating must start again with TO03 active (state: {openamber.get_entity('state_machine_state_heat_cool')})"
        )
        assert openamber.get_entity(WARNING) is True, "The warning stays until the flow switch drops out"
    finally:
        _cleanup(openamber)
