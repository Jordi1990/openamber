"""External energy meter as power source (power_meter component + power_meter_package, simulator: mock/power_meter_mock.yaml).

Three simulated meters answer with the JSON of the real ones: a Shelly Pro 3EM (Gen2+, 192.168.1.50), a Shelly 3EM
(Gen1, 192.168.1.51) and a HomeWizard kWh meter (192.168.1.52). All report mock_power_meter_power, split 50/30/20 %
over L1/L2/L3. power_usage ("Stroomverbruik") follows power_source_select ("Vermogensbron"): Geschat, Energiemeter
or Extern, and falls back to the estimate without a value from the chosen source."""

import json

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
    assert openamber.boot_defaults == {
        "power_source_select": "Geschat", "flow_cal_power_source_select": "Handmatig", "flow_cal_manual_power": 2600}
    openamber.advance_time(seconds=65, step_s=5)
    assert openamber.get_entity("power_usage") == pytest.approx(openamber.get_entity("estimated_power_usage"), abs=1)


def test_search_lists_meters_and_pairing_reads_power(meter_page):
    """The mock network also has Shelly dimmers, relays and plugs, which are found first and must not be listed."""
    openamber = meter_page
    _open_meter_page(openamber)
    openamber.advance_time(seconds=3, step_s=1)
    for i in range(3):
        assert openamber.is_visible(f"power_meter_found_row_{i}")
    for i, name in enumerate(("shellypro3em-mock", "shellyem3-mock", "homewizard-mock")):
        assert name in openamber.get_label(f"power_meter_found_label_{i}")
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
def test_total_per_meter_type(meter_page, index, type_option):
    openamber = meter_page
    _search_and_pair(openamber, index)
    assert openamber.get_entity("power_meter_type_select") == type_option
    assert openamber.get_entity("power_meter_power") == pytest.approx(1000, abs=1)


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


def _open_sources_page(openamber):
    """Opens Settings -> Algemeen -> Meetbronnen and lets the 1 s display update run."""
    for widget in ("nav_home", "nav_settings", "stab_general", "general_stab_meetbronnen"):
        openamber.click(widget)
        openamber.step(ms=100)
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.is_visible("set_power_source_dd")


def test_sources_page_shows_power_in_use(meter_page):
    """The effect of another source is visible on the page itself."""
    openamber = meter_page
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    _open_sources_page(openamber)
    estimate = openamber.get_entity("estimated_power_usage")
    assert openamber.get_label("power_meter_now_value") == f"{estimate:.0f} W"
    assert openamber.get_label("power_meter_now_info") == "Schatting van OpenAmber"

    openamber.set_select("power_source_select", "Energiemeter")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.get_label("power_meter_now_value") == "1000 W"
    assert openamber.get_label("power_meter_now_info") == "Gemeten door de energiemeter"

    openamber.set_number("mock_power_meter_power", -1)
    openamber.advance_time(seconds=75, step_s=1)
    assert "schatting" in openamber.get_label("power_meter_now_info")

    openamber.set_number("external_power_usage", 1500)
    openamber.set_select("power_source_select", "Extern")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.get_label("power_meter_now_value") == "1500 W"
    assert openamber.get_label("power_meter_now_info") == "Waarde uit Home Assistant"


def _assert_rows_on_page(openamber, rows):
    bottom = openamber.get_widget("panel_wifi_page_power_meter")["y2"]
    for row_id, button_id in rows:
        row, button = openamber.get_widget(row_id), openamber.get_widget(button_id)
        assert row["visible"] and row["y2"] <= bottom, row_id
        assert row["y1"] <= button["y1"] and button["y2"] <= row["y2"], button_id


@pytest.mark.parametrize("language", ["Nederlands", "English", "Deutsch"])
def test_search_keeps_found_list_on_one_screen(meter_page, language):
    """The page does not scroll: at most three meters, the paired one included, all within the page."""
    openamber = meter_page
    openamber.set_select("display_language_select", language)
    try:
        _open_meter_page(openamber)
        openamber.advance_time(seconds=11, step_s=1)
        assert "3 " in openamber.get_label("power_meter_discovery_status_label")
        found = [(f"power_meter_found_row_{i}", f"power_meter_found_pair_{i}") for i in range(3)]
        _assert_rows_on_page(openamber, found)

        # A paired meter that is not in the results takes the place of the last one.
        openamber.set_text("Energiemeter adres", "127.0.0.1:9")
        openamber.set_select("power_meter_type_select", "Shelly Gen2+")
        openamber.advance_time(seconds=2, step_s=1)
        _assert_rows_on_page(openamber, [("power_meter_paired_row", "power_meter_unpair_button")] + found[:2])
        assert openamber.is_hidden(found[2][0])
    finally:
        openamber.set_select("display_language_select", "Nederlands")


def test_address_entered_by_hand_drops_the_paired_meters_identity(meter_page):
    """Otherwise the hostname lookup after failed requests would put the old meter's address back."""
    openamber = meter_page
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    assert openamber.get_entity("Energiemeter hostnaam") == "shellypro3em-mock"
    openamber.set_text("Energiemeter adres", "192.168.1.52")
    assert openamber.get_entity("Energiemeter hostnaam") == ""
    assert openamber.get_entity("Energiemeter naam") == ""
    # Pairing stores the identity of the new meter.
    openamber.set_text("Energiemeter adres", "")
    _search_and_pair(openamber, FOUND_HOMEWIZARD)
    assert openamber.get_entity("Energiemeter hostnaam") == "homewizard-mock"
    assert openamber.get_entity("Energiemeter adres") == "192.168.1.52"


def _read_raw_meter(openamber, body, headers="", meter_type="Shelly Gen2+"):
    """Power read from a meter that answers with `body`, None without a valid value."""
    answer = f"HTTP/1.0 200 OK\r\n{headers}\r\n{body}"
    openamber.set_text("Mock energiemeter antwoord", answer)
    assert openamber.get_entity("Mock energiemeter antwoord") == answer
    openamber.set_text("Energiemeter adres", "192.168.1.60")
    openamber.set_select("power_meter_type_select", meter_type)
    openamber.advance_time(seconds=12, step_s=1)
    power = openamber.get_entity("power_meter_power")
    openamber.set_select("power_meter_type_select", "Geen")
    return power


def test_shelly_total_needs_every_channel(clean_system):
    """A channel with a measurement error (null) makes the total invalid, not too low."""
    openamber = clean_system
    good = json.dumps({"em1:0": {"act_power": 1000}, "em1:1": {"act_power": 200}, "switch:0": {"output": True}})
    broken = json.dumps({"em1:0": {"act_power": 1000}, "em1:1": {"act_power": None}})
    assert _read_raw_meter(openamber, good) == pytest.approx(1200, abs=1)
    assert _read_raw_meter(openamber, broken) is None


def test_gen1_channel_marked_invalid_is_rejected(clean_system):
    def status(valid):
        return json.dumps({"emeters": [{"power": 700, "is_valid": True}, {"power": 0, "is_valid": valid}], "total_power": 700})

    assert _read_raw_meter(clean_system, status(True), meter_type="Shelly Gen1") == pytest.approx(700, abs=1)
    assert _read_raw_meter(clean_system, status(False), meter_type="Shelly Gen1") is None


def test_address_fits_longest_hostname(clean_system):
    address = "s" * 63 + ".local:8080"
    clean_system.set_text("Energiemeter adres", address)
    assert clean_system.get_entity("Energiemeter adres") == address
    clean_system.set_text("Energiemeter adres", "")


METER_JSON = '{"em1:0":{"act_power":700}}'
CHUNKED = "Transfer-Encoding: chunked\r\n"


def _chunk(size, data):
    return f"{size}\r\n{data}\r\n"


def test_chunked_answer_is_read(clean_system):
    rest = METER_JSON[5:]
    body = _chunk("5;x=1", METER_JSON[:5]) + _chunk(f"{len(rest):X}", rest) + _chunk("0", "")
    assert _read_raw_meter(clean_system, body, headers=CHUNKED) == pytest.approx(700, abs=1)


@pytest.mark.parametrize("size", ["+5", "0x5"])
def test_malformed_chunk_size_is_rejected(clean_system, size):
    """Read as 5 these would give the 700 W of the JSON."""
    rest = METER_JSON[5:]
    body = _chunk(size, METER_JSON[:5]) + _chunk(f"{len(rest):X}", rest) + _chunk("0", "")
    assert _read_raw_meter(clean_system, body, headers=CHUNKED) is None


@pytest.mark.parametrize("size", ["-6", "ffffffffffffffff", "", "zz"])
def test_invalid_last_chunk_size_is_rejected(clean_system, size):
    """The JSON before it is complete, so taking the size for the closing 0 would give 700 W."""
    body = _chunk(f"{len(METER_JSON):X}", METER_JSON) + _chunk(size, "")
    assert _read_raw_meter(clean_system, body, headers=CHUNKED) is None
