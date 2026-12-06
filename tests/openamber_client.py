import json
import math
import socket
import time
from typing import Any, Callable, Dict, Optional


class OpenAmberClient:
    """Client for controlling and testing OpenAmber via TestBridge socket."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8888, timeout: float = 5.0, raise_on_error: bool = True):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.raise_on_error = raise_on_error
        self.sock: Optional[socket.socket] = None

    def _check_status(self, res: Dict[str, Any], action: str) -> bool:
        ok = res.get("status") == "ok"
        if not ok and self.raise_on_error:
            msg = res.get("message", "unknown error")
            raise RuntimeError(f"OpenAmber command '{action}' failed: {msg}")
        return ok

    def connect(self, retries: int = 40, delay: float = 0.5) -> bool:
        """Connect to the TestBridge server."""
        for _ in range(retries):
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(self.timeout)
                self.sock.connect((self.host, self.port))
                return True
            except (ConnectionRefusedError, socket.timeout, OSError):
                time.sleep(delay)
        raise TimeoutError(f"Could not connect to OpenAmber test bridge at {self.host}:{self.port}")

    def close(self):
        """Close connection to server."""
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def send_cmd(self, cmd_dict: Dict[str, Any]) -> Dict[str, Any]:
        """Send command dict and receive JSON response."""
        for attempt in range(2):
            if not self.sock:
                self.connect(retries=10, delay=0.2)

            payload = json.dumps(cmd_dict) + "\n"
            sent = False
            try:
                self.sock.sendall(payload.encode("utf-8"))
                sent = True

                buf = b""
                while not buf.endswith(b"\n"):
                    chunk = self.sock.recv(4096)
                    if not chunk:
                        raise ConnectionResetError("Connection closed by OpenAmber")
                    buf += chunk

                resp = json.loads(buf.decode("utf-8").strip())
                return resp
            except (socket.timeout, TimeoutError, ConnectionResetError, BrokenPipeError, OSError):
                self.close()
                if attempt == 1 or sent:
                    raise
                time.sleep(0.3)

    def ping(self) -> bool:
        """Check server connectivity."""
        res = self.send_cmd({"cmd": "ping"})
        return res.get("status") == "ok"

    def click(self, widget_id: str) -> bool:
        """Simulate clicking an LVGL widget."""
        res = self.send_cmd({"cmd": "click", "id": widget_id})
        return self._check_status(res, f"click({widget_id})")

    def get_widget(self, widget_id: str) -> Dict[str, Any]:
        """Query widget status (visible, hidden, text, checked, disabled).

        Raises when the widget does not exist, so a typo in a widget id can never
        make an is_hidden()/not is_visible() assertion pass vacuously.
        """
        res = self.send_cmd({"cmd": "get_widget", "id": widget_id})
        self._check_status(res, f"get_widget({widget_id})")
        return res

    def set_dropdown(self, widget_id: str, selected: int) -> bool:
        """Set selected index of a dropdown widget and trigger LV_EVENT_VALUE_CHANGED."""
        res = self.send_cmd({"cmd": "set_dropdown", "id": widget_id, "selected": int(selected)})
        return self._check_status(res, f"set_dropdown({widget_id}, {selected})")

    def is_visible(self, widget_id: str) -> bool:
        """Check if widget is visible."""
        w = self.get_widget(widget_id)
        return bool(w.get("visible", False))

    def is_hidden(self, widget_id: str) -> bool:
        """Check if widget is hidden."""
        w = self.get_widget(widget_id)
        return bool(w.get("hidden", True))

    def is_disabled(self, widget_id: str) -> bool:
        """Check if widget is disabled."""
        w = self.get_widget(widget_id)
        return bool(w.get("disabled", False))

    def get_label(self, widget_id: str) -> str:
        """Get text of a label widget."""
        w = self.get_widget(widget_id)
        return str(w.get("text", ""))

    def set_sensor(self, sensor_id: str, value: float) -> bool:
        """Publish a new float state to a sensor. NaN is sent as null and published as NAN (unavailable)."""
        value = float(value)
        res = self.send_cmd({"cmd": "set_sensor", "id": sensor_id, "value": None if math.isnan(value) else value})
        return self._check_status(res, f"set_sensor({sensor_id}, {value})")

    def set_number(self, number_id: str, value: float) -> bool:
        """Publish a new float state to a number entity."""
        res = self.send_cmd({"cmd": "set_number", "id": number_id, "value": float(value)})
        return self._check_status(res, f"set_number({number_id}, {value})")

    def set_switch(self, switch_id: str, value: bool) -> bool:
        """Turn switch on (True) or off (False)."""
        res = self.send_cmd({"cmd": "set_switch", "id": switch_id, "value": bool(value)})
        return self._check_status(res, f"set_switch({switch_id}, {value})")

    def press_button(self, button_id: str) -> bool:
        """Press a button entity."""
        res = self.send_cmd({"cmd": "press_button", "id": button_id})
        return self._check_status(res, f"press_button({button_id})")

    def set_binary_sensor(self, sensor_id: str, value: bool) -> bool:
        """Publish state to a binary sensor."""
        res = self.send_cmd({"cmd": "set_binary_sensor", "id": sensor_id, "value": bool(value)})
        return self._check_status(res, f"set_binary_sensor({sensor_id}, {value})")

    def set_select(self, select_id: str, option: str) -> bool:
        """Set the active option of a select entity."""
        res = self.send_cmd({"cmd": "set_select", "id": select_id, "option": str(option)})
        return self._check_status(res, f"set_select({select_id}, {option})")

    def set_text(self, text_id: str, value: str) -> bool:
        """Set the value of a text entity (as Home Assistant does)."""
        res = self.send_cmd({"cmd": "set_text", "id": text_id, "value": str(value)})
        return self._check_status(res, f"set_text({text_id}, {value})")

    def set_time(self, time_id: str, hour: int, minute: int, second: int = 0) -> bool:
        """Set time on a datetime entity."""
        res = self.send_cmd({"cmd": "set_time", "id": time_id, "hour": int(hour), "minute": int(minute), "second": int(second)})
        return self._check_status(res, f"set_time({time_id})")

    def set_climate(
        self,
        climate_id: str,
        target_temperature: Optional[float] = None,
        mode: Optional[str] = None,
    ) -> bool:
        """Set target temperature or mode on a climate entity."""
        cmd: Dict[str, Any] = {"cmd": "set_climate", "id": climate_id}
        if target_temperature is not None:
            cmd["target_temperature"] = float(target_temperature)
        if mode is not None:
            cmd["mode"] = str(mode)
        res = self.send_cmd(cmd)
        return self._check_status(res, f"set_climate({climate_id})")

    def advance_time(self, seconds: float = 0, ms: int = 0, step_s: float = 0) -> int:
        """Advance virtual time by the given amount (in seconds or ms).
        If step_s > 0, advances in increments to trigger polling component update cycles.
        """
        total_ms = int(ms + seconds * 1000)
        if step_s > 0 and total_ms > int(step_s * 1000):
            chunk_ms = int(step_s * 1000)
            elapsed = 0
            offset = 0
            while elapsed < total_ms:
                slice_ms = min(chunk_ms, total_ms - elapsed)
                res = self.send_cmd({"cmd": "advance_time", "ms": slice_ms})
                self.step(ms=10)
                offset = res.get("offset_ms", 0)
                elapsed += slice_ms
            return offset

        res = self.send_cmd({"cmd": "advance_time", "ms": total_ms})
        # Give host event loop a chance to process timers/scheduler
        self.step(ms=30)
        return res.get("offset_ms", 0)

    def reset_time(self) -> bool:
        """Reset virtual time offset to 0."""
        res = self.send_cmd({"cmd": "reset_time"})
        self.step(ms=30)
        return res.get("status") == "ok"

    def set_clock(self, epoch: Optional[int] = None) -> bool:
        """Set the simulated wall clock (date and time); default the fixed start, Friday 2026-10-09 12:00 UTC.

        Unlike reset_time this leaves millis() alone, so the controller timers are not affected.
        """
        cmd: Dict[str, Any] = {"cmd": "set_clock"}
        if epoch is not None:
            cmd["epoch"] = epoch
        res = self.send_cmd(cmd)
        self.step(ms=30)
        return self._check_status(res, "set_clock")

    def get_time(self) -> Dict[str, Any]:
        """Query current virtual time and offset."""
        return self.send_cmd({"cmd": "get_time"})

    def get_entity(self, entity_id: str) -> Any:
        """Get state of any registered entity.

        Raises when the entity does not exist. A missing entity used to return None,
        which made assertions such as `int(x or 0) == 0` or `x is not True` pass on a typo.
        A sensor without a value (NaN) still returns None.
        """
        res = self.send_cmd({"cmd": "get_entity", "id": entity_id})
        self._check_status(res, f"get_entity({entity_id})")
        if res.get("type") == "climate":
            return res
        return res.get("state")

    def step(self, ms: int = 100) -> bool:
        """Round-trip to the bridge so at least one ESPHome loop iteration runs.

        The bridge answers from its own loop(), so every other component has had a loop() call
        by the time the next command is handled; no sleep is needed. `ms` is ignored and only
        kept for existing callers: no time passes, use advance_time for that.
        """
        res = self.send_cmd({"cmd": "step", "ms": ms})
        return res.get("status") == "ok"

    def wait_for_condition(
        self,
        predicate: Callable[["OpenAmberClient"], bool],
        timeout: float = 3.0,
        poll_interval: float = 0.1,
    ) -> bool:
        """Poll until predicate returns True or timeout is reached."""
        start = time.time()
        while time.time() - start < timeout:
            if predicate(self):
                return True
            time.sleep(poll_interval)
        return False

    def eebus_request(self, action: str, **kwargs) -> bool:
        """Send a fake EEBUS command (boost, dim, limit, connect, disconnect)."""
        cmd_dict = {"cmd": "eebus_request", "action": action, **kwargs}
        res = self.send_cmd(cmd_dict)
        self.step(ms=30)
        return self._check_status(res, f"eebus_{action}")

    def eebus_request_boost(self, active: bool = True) -> bool:
        """Request EEBUS boost (e.g. EVCC/CEM optional consumption)."""
        return self.eebus_request("boost", active=active)

    def eebus_request_dim(self, active: bool = True) -> bool:
        """Request EEBUS dimming (§14a limit)."""
        return self.eebus_request("dim", active=active)

    def eebus_set_limit(self, limit_w: float) -> bool:
        """Set EEBUS power consumption limit in Watts."""
        return self.eebus_request("limit", limit=limit_w)

    def eebus_connect(self, ems: str = "EVCC (192.168.1.100)") -> bool:
        """Simulate EEBUS EMS connection."""
        return self.eebus_request("connect", ems=ems)

    def eebus_disconnect(self) -> bool:
        """Simulate EEBUS EMS disconnection."""
        return self.eebus_request("disconnect")

    def eebus_power_estimate(self) -> float:
        """Read the power estimate (W) the EEBUS component reports to the EMS."""
        res = self.send_cmd({"cmd": "eebus_request", "action": "power_estimate"})
        self._check_status(res, "eebus_power_estimate")
        return res.get("value")

    def exit(self):
        """Ask OpenAmber to exit."""
        try:
            self.send_cmd({"cmd": "exit"})
        except Exception:
            pass
        self.close()
