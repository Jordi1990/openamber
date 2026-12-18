"""Firmware update via the display: download progress, retries and the error in the update overlay.

The ESP downloads the firmware itself. A download that stops (e.g. a WiFi dropout on a weak signal) fails; the
display retries it and, when every attempt failed, keeps the overlay open with the reason and a close button
instead of hiding it without feedback.
"""

import pytest

OVERLAY = "service_update_progress_overlay"


@pytest.fixture
def update_available(clean_system):
    openamber = clean_system
    openamber.set_select("firmware_update_channel", "Beta")
    openamber.set_select("mock_firmware_versions", "Nieuwe beta")
    openamber.step(ms=100)
    yield openamber
    openamber.set_switch("mock_update_install_fails", False)
    if openamber.is_visible("service_update_progress_close_button"):
        openamber.click("service_update_progress_close_button")
    openamber.set_select("firmware_update_channel", "Stabiel")
    # Re-checks the versions, which also ends the simulated install.
    openamber.set_select("mock_firmware_versions", "Geen update")
    openamber.step(ms=100)


def start_update(openamber):
    assert openamber.click("nav_system")
    openamber.step(ms=100)
    assert openamber.click("service_update_button")
    openamber.step(ms=100)
    assert openamber.is_visible("service_confirm_modal")
    assert openamber.click("service_confirm_button")
    openamber.step(ms=100)
    assert openamber.is_visible(OVERLAY)


def test_progress_is_shown_while_downloading(update_available):
    openamber = update_available
    start_update(openamber)
    assert openamber.get_label("service_update_progress_status") == "Downloaden..."
    assert openamber.is_hidden("service_update_progress_close_button")

    openamber.set_number("mock_update_progress", 42)
    openamber.step(ms=100)
    assert openamber.get_label("service_update_progress_status") == "Downloaden... 42%"

    # An install that never ends (no reboot, no failure) still releases the overlay after the guard time.
    openamber.advance_time(seconds=610, step_s=10)
    openamber.step(ms=100)
    assert openamber.is_hidden(OVERLAY)


def test_failed_download_is_retried_then_reported(update_available):
    openamber = update_available
    openamber.set_switch("mock_update_install_fails", True)
    start_update(openamber)

    # The first attempt fails after 2 s; the retry follows 5 s later.
    openamber.advance_time(seconds=8, step_s=1)
    openamber.step(ms=100)
    assert openamber.is_visible(OVERLAY)
    assert openamber.get_label("service_update_progress_status") == "Download mislukt, opnieuw proberen (2/3)..."
    assert openamber.is_hidden("service_update_progress_close_button")

    openamber.advance_time(seconds=15, step_s=1)
    openamber.step(ms=100)
    assert openamber.is_visible(OVERLAY), "A failed update must stay visible until it is closed"
    assert openamber.get_label("service_update_progress_title") == "Update mislukt"
    assert "WiFi-verbinding" in openamber.get_label("service_update_progress_status")
    assert openamber.is_visible("service_update_progress_close_button")
    assert openamber.is_hidden("service_update_progress_bar")

    # The 5 s UI loop must not hide the error by itself.
    openamber.advance_time(seconds=30, step_s=5)
    openamber.step(ms=100)
    assert openamber.is_visible(OVERLAY)

    assert openamber.click("service_update_progress_close_button")
    openamber.step(ms=100)
    assert openamber.is_hidden(OVERLAY)
