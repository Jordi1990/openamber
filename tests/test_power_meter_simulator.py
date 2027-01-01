"""External energy meter as power source (power_meter component + power_meter_package, simulator: mock/power_meter_mock.yaml).

Three simulated meters answer with the JSON of the real ones: a Shelly Pro 3EM (Gen2+, 192.168.1.50), a Shelly 3EM
(Gen1, 192.168.1.51) and a HomeWizard kWh meter (192.168.1.52). All report mock_power_meter_power, split 50/30/20 %
over L1/L2/L3. power_usage ("Stroomverbruik") follows power_source_select ("Vermogensbron"): Geschat, Energiemeter
or Extern, and falls back to the estimate without a value from the chosen source."""

import contextlib
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import threading
import time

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


def _open_sources_page(openamber):
    """Opens Settings -> Algemeen -> Meetbronnen and lets the 1 s display update run."""
    for widget in ("nav_home", "nav_settings", "stab_general", "general_stab_meetbronnen"):
        openamber.click(widget)
        openamber.step(ms=100)
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.is_visible("set_power_source_dd")


def test_channel_on_sources_page_only_with_meter_as_source(meter_page):
    openamber = meter_page
    _open_sources_page(openamber)
    assert openamber.is_hidden("power_meter_channel_row")
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    _open_sources_page(openamber)
    # Paired, but the source is still Geschat.
    assert openamber.is_hidden("power_meter_channel_row")
    openamber.set_select("power_source_select", "Extern")
    assert openamber.is_hidden("power_meter_channel_row")
    openamber.set_select("power_source_select", "Energiemeter")
    assert openamber.is_visible("power_meter_channel_row")
    assert openamber.set_dropdown("power_meter_channel_dd", 1)
    openamber.advance_time(seconds=12, step_s=1)
    assert openamber.get_entity("power_meter_channel_select") == "L1 / kanaal 1"
    assert openamber.get_entity("power_meter_power") == pytest.approx(500, abs=1)

    openamber.set_select("power_meter_type_select", "Geen")
    openamber.advance_time(seconds=2, step_s=1)
    assert openamber.is_visible("set_power_source_dd")
    assert openamber.is_hidden("power_meter_channel_row")


def test_sources_page_shows_power_in_use(meter_page):
    """The effect of another source or channel is visible on the page itself."""
    openamber = meter_page
    _search_and_pair(openamber, FOUND_SHELLY_GEN2)
    _open_sources_page(openamber)
    estimate = openamber.get_entity("estimated_power_usage")
    assert openamber.get_label("power_meter_now_value") == f"{estimate:.0f} W"
    assert openamber.get_label("power_meter_now_info") == "Schatting van OpenAmber"

    openamber.set_select("power_source_select", "Energiemeter")
    for index, expected in ((0, "1000 W"), (1, "500 W"), (2, "300 W"), (3, "200 W")):
        openamber.set_dropdown("power_meter_channel_dd", index)
        openamber.advance_time(seconds=2, step_s=1)
        assert openamber.get_label("power_meter_now_value") == expected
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


@contextlib.contextmanager
def _http_meter(body, chunked=False):
    """A meter on localhost that answers every request with `body`; yields its "host:port"."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            if chunked:
                self.send_header("Transfer-Encoding", "chunked")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        yield f"127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        server.server_close()


def _read_http_meter(openamber, body, channel="Totaal", chunked=False):
    """Power read from a Shelly Gen2+ that answers with `body`, None without a valid value."""
    with _http_meter(body, chunked) as address:
        openamber.set_select("power_meter_channel_select", channel)
        openamber.set_text("Energiemeter adres", address)
        openamber.set_select("power_meter_type_select", "Shelly Gen2+")
        # Real time for the sockets: the request runs over the network stack, not in virtual time.
        deadline = time.time() + 1
        while time.time() < deadline:
            openamber.step()
            time.sleep(0.02)
        openamber.advance_time(seconds=11)
        power = openamber.get_entity("power_meter_power")
        openamber.set_select("power_meter_type_select", "Geen")
        return power


def test_shelly_total_needs_every_channel(clean_system):
    """A channel with a measurement error (null) makes the total invalid, not too low."""
    openamber = clean_system
    good = json.dumps({"em1:0": {"act_power": 1000}, "em1:1": {"act_power": 200}, "switch:0": {"output": True}}).encode()
    broken = json.dumps({"em1:0": {"act_power": 1000}, "em1:1": {"act_power": None}}).encode()
    assert _read_http_meter(openamber, good) == pytest.approx(1200, abs=1)
    assert _read_http_meter(openamber, broken) is None
    assert _read_http_meter(openamber, broken, channel="L1 / kanaal 1") == pytest.approx(1000, abs=1)


@pytest.mark.parametrize("size", [b"-6", b"+5", b"0x5", b"ffffffffffffffff", b"", b"zz"])
def test_invalid_chunk_size_is_rejected(clean_system, size):
    openamber = clean_system
    assert _read_http_meter(openamber, b"1\r\n{\r\n" + size + b"\r\n}\r\n0\r\n\r\n", chunked=True) is None
    body = b'{"em1:0":{"act_power":700}}'
    valid = b"5;x=1\r\n" + body[:5] + b"\r\n%X\r\n" % len(body[5:]) + body[5:] + b"\r\n0\r\n\r\n"
    assert _read_http_meter(openamber, valid, chunked=True) == pytest.approx(700, abs=1)
