"""Automated tests for the fan around freezing (UpdateOutdoorFanFreezeBand).

Outdoor unit firmware v1.18 runs the fan faster at 0 <= Ta < 4 °C. On older firmware OpenAmber emulates that, as
part of "Buitenunit optimalisaties": in the band it writes 3303 = 3304 and 3305 = 3306, outside it the previous
values go back. The band is left below -0.5 °C or from 4.5 °C.
"""

LOW = "outdoor_unit_fan_param_3303"
LOW_TARGET = "outdoor_unit_fan_param_3304"
MID = "outdoor_unit_fan_param_3305"
MID_TARGET = "outdoor_unit_fan_param_3306"


def _stock_fan_table(openamber):
    openamber.set_number(LOW, 560)
    openamber.set_number(LOW_TARGET, 620)
    openamber.set_number(MID, 680)
    openamber.set_number(MID_TARGET, 720)
    openamber.step(ms=50)


def _set_ta(openamber, ta):
    openamber.set_sensor("temperature_outside_ta", ta)
    # The controller runs every 5 s.
    openamber.advance_time(seconds=10, step_s=5)


def _fan(openamber):
    return float(openamber.get_entity(LOW)), float(openamber.get_entity(MID))


def test_fan_freeze_band_enter_and_leave(clean_system):
    openamber = clean_system
    _stock_fan_table(openamber)
    _set_ta(openamber, 7.0)
    assert _fan(openamber) == (560.0, 680.0)

    _set_ta(openamber, 2.0)
    assert _fan(openamber) == (620.0, 720.0)

    # Hysteresis: 4.2 and -0.3 °C keep the band.
    _set_ta(openamber, 4.2)
    assert _fan(openamber) == (620.0, 720.0)
    _set_ta(openamber, -0.3)
    assert _fan(openamber) == (620.0, 720.0)

    # Below -0.5 °C the previous values go back.
    _set_ta(openamber, -2.0)
    assert _fan(openamber) == (560.0, 680.0)

    # Not entered below 0 °C, entered again at 0 °C, left again from 4.5 °C.
    _set_ta(openamber, -0.2)
    assert _fan(openamber) == (560.0, 680.0)
    _set_ta(openamber, 0.0)
    assert _fan(openamber) == (620.0, 720.0)
    _set_ta(openamber, 4.5)
    assert _fan(openamber) == (560.0, 680.0)


def test_fan_freeze_band_ends_when_optimizations_turned_off(clean_system):
    openamber = clean_system
    _stock_fan_table(openamber)
    _set_ta(openamber, 2.0)
    assert _fan(openamber) == (620.0, 720.0)

    openamber.set_switch("outdoor_unit_optimizations_enabled", False)
    openamber.advance_time(seconds=10, step_s=5)
    assert _fan(openamber) == (560.0, 680.0)

    # Not entered again while the optimizations are off.
    _set_ta(openamber, 3.0)
    assert _fan(openamber) == (560.0, 680.0)

    openamber.set_switch("outdoor_unit_optimizations_enabled", True)
    openamber.advance_time(seconds=10, step_s=5)
    assert _fan(openamber) == (620.0, 720.0)

    _set_ta(openamber, 7.0)
    assert _fan(openamber) == (560.0, 680.0)


def test_fan_freeze_band_keeps_user_values(clean_system):
    openamber = clean_system
    _stock_fan_table(openamber)
    # A value already above the v1.18 speed is not lowered.
    openamber.set_number(MID, 760)
    openamber.step(ms=50)
    _set_ta(openamber, 2.0)
    assert _fan(openamber) == (620.0, 760.0)

    # A change by the user in the band stays after the band.
    openamber.set_number(LOW, 600)
    openamber.step(ms=50)
    _set_ta(openamber, 7.0)
    assert _fan(openamber) == (600.0, 760.0)

    _stock_fan_table(openamber)
