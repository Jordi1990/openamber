"""External energy meter as power source (power_meter component + power_meter_package, simulator: mock/power_meter_mock.yaml).

Three simulated meters answer with the JSON of the real ones: a Shelly Pro 3EM (Gen2+, 192.168.1.50), a Shelly 3EM
(Gen1, 192.168.1.51) and a HomeWizard kWh meter (192.168.1.52). All report mock_power_meter_power, split 50/30/20 %
over L1/L2/L3. power_usage ("Stroomverbruik") follows power_source_select ("Vermogensbron"): Geschat, Energiemeter
or Extern, and falls back to the estimate without a value from the chosen source."""

import pytest

FOUND_SHELLY_GEN2, FOUND_SHELLY_GEN1, FOUND_HOMEWIZARD = 0, 1, 2


@pytest.fixture
def meter_page(clean_system):
    """Settings page open, so Connectiviteit -> Energiemeter can be shown; back to the home page afterwards."""
    assert clean_system.click("nav_settings")
    clean_system.step(ms=100)
    yield clean_system
    clean_system.click("nav_home")
    clean_system.step(ms=100)


def _open_meter_page(openamber):
    """Opens Settings -> Connectiviteit -> Energiemeter, which starts a search."""
    assert openamber.click("conn_stab_power_meter")
    openamber.step(ms=100)


def _search_and_pair(openamber, index):
    """Opens the Energiemeter page (starts a search) and pairs found meter `index`."""
    _open_meter_page(openamber)
    openamber.advance_time(seconds=3, step_s=1)
    assert openamber.is_visible(f"power_meter_found_row_{index}")
    openamber.click(f"power_meter_found_pair_{index}")
    openamber.advance_time(seconds=12, step_s=1)


def test_estimate_is_default_source(clean_system):
    openamber = clean_system
    openamber.advance_time(seconds=65, step_s=5)
    assert openamber.get_entity("power_usage") == pytest.approx(openamber.get_entity("estimated_power_usage"), abs=1)


def test_search_lists_meters_and_pairing_reads_power(meter_page):
    openamber = meter_page
    _open_meter_page(openamber)
    openamber.advance_time(seconds=3, step_s=1)
    for i in range(3):
        assert openamber.is_visible(f"power_meter_found_row_{i}")
    assert "shellypro3em-mock" in openamber.get_label("power_meter_found_label_0")
    assert "Shelly Gen2+" in openamber.get_label("power_meter_found_label_0")
    assert openamber.is_hidden("power_meter_paired_row")

    openamber.click("power_meter_found_pair_0")
    openamber.advance_time(seconds=12, step_s=1)
    assert openamber.get_entity("power_meter_type_select") == "Shelly Gen2+"
    assert openamber.get_entity("power_meter_power") == pytest.approx(1000, abs=1)
    assert openamber.is_visible("power_meter_paired_row")
    assert "1000 W" in openamber.get_label("power_meter_paired_label")
    # The paired meter is no longer in the found list.
    assert openamber.is_hidden("power_meter_found_row_0")

    # Pairing alone does not change the power source; choosing it does.
    assert openamber.get_entity("power_source_select") == "Geschat"
    openamber.set_select("power_source_select", "Energiemeter")
    openamber.set_number("mock_power_meter_power", 2400)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(2400, abs=1)
    assert "shellypro3em-mock" in openamber.get_widget("set_power_source_dd")["text"]


@pytest.mark.parametrize(
    "index, type_option",
    [(FOUND_SHELLY_GEN2, "Shelly Gen2+"), (FOUND_SHELLY_GEN1, "Shelly Gen1"), (FOUND_HOMEWIZARD, "HomeWizard")],
)
def test_channels_per_meter_type(meter_page, index, type_option):
    openamber = meter_page
    _search_and_pair(openamber, index)
    assert openamber.get_entity("power_meter_type_select") == type_option
    assert openamber.get_entity("power_meter_power") == pytest.approx(1000, abs=1)
    for channel, expected in (("L1 / kanaal 1", 500), ("L2 / kanaal 2", 300), ("L3 / kanaal 3", 200)):
        openamber.set_select("power_meter_channel_select", channel)
        openamber.advance_time(seconds=12, step_s=1)
        assert openamber.get_entity("power_meter_power") == pytest.approx(expected, abs=1), channel


def test_meter_offline_falls_back_to_estimate(meter_page):
    openamber = meter_page
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    openamber.set_select("power_source_select", "Energiemeter")
    openamber.advance_time(seconds=12, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(1000, abs=1)

    # The meter stops answering: the last reading stays in use for a minute, then the estimate takes over.
    openamber.set_number("mock_power_meter_power", -1)
    openamber.advance_time(seconds=30, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(1000, abs=1)
    openamber.advance_time(seconds=45, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(openamber.get_entity("estimated_power_usage"), abs=1)
    assert "Niet bereikbaar" in openamber.get_label("power_meter_paired_label")
    # The source stays the meter and is used again once it answers.
    assert openamber.get_entity("power_source_select") == "Energiemeter"
    openamber.set_number("mock_power_meter_power", 1800)
    openamber.advance_time(seconds=15, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(1800, abs=1)


def test_meter_with_password_is_reported(meter_page):
    openamber = meter_page
    openamber.set_switch("mock_power_meter_password", True)
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    assert "wachtwoord" in openamber.get_label("power_meter_paired_label")
    assert openamber.get_entity("power_meter_power") is None


def test_unpair_moves_source_back_to_estimate(meter_page):
    openamber = meter_page
    _search_and_pair(openamber, FOUND_HOMEWIZARD)
    openamber.set_select("power_source_select", "Energiemeter")
    openamber.advance_time(seconds=2, step_s=1)
    openamber.click("power_meter_unpair_button")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.get_entity("power_meter_type_select") == "Geen"
    assert openamber.get_entity("power_source_select") == "Geschat"
    assert openamber.is_hidden("power_meter_paired_row")


def test_meter_cannot_be_chosen_without_pairing(clean_system):
    openamber = clean_system
    openamber.set_select("power_source_select", "Energiemeter")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.get_entity("power_source_select") == "Geschat"


def test_external_power_from_home_assistant(clean_system):
    openamber = clean_system
    openamber.set_select("power_source_select", "Extern")
    openamber.set_number("external_power_usage", 1500)
    openamber.advance_time(seconds=12, step_s=1)
    assert openamber.get_entity("power_usage") == pytest.approx(1500, abs=1)
    assert openamber.get_widget("set_power_source_dd")["text"] == "Extern"


def test_channel_on_sources_page_only_with_meter(meter_page):
    openamber = meter_page
    openamber.step(ms=1100)
    assert openamber.get_widget("power_meter_channel_row")["hidden"] is True
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    # Algemeen -> Meetbronnen
    openamber.click("nav_home")
    openamber.step(ms=100)
    openamber.click("nav_settings")
    openamber.step(ms=100)
    openamber.click("stab_general")
    openamber.step(ms=100)
    openamber.click("general_stab_meetbronnen")
    openamber.step(ms=1100)
    assert openamber.get_widget("power_meter_channel_row")["hidden"] is False
    assert openamber.set_dropdown("power_meter_channel_dd", 1)
    openamber.advance_time(seconds=12, step_s=1)
    assert openamber.get_entity("power_meter_channel_select") == "L1 / kanaal 1"
    assert openamber.get_entity("power_meter_power") == pytest.approx(500, abs=1)


def test_search_keeps_found_list_on_one_screen(meter_page):
    """The page does not scroll: at most three found meters, all visible."""
    openamber = meter_page
    _open_meter_page(openamber)
    openamber.advance_time(seconds=11, step_s=1)
    assert "3 " in openamber.get_label("power_meter_discovery_status_label")
