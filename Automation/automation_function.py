"""
USB CDC Automation Control Module for STM32F103 (EV Charger F1 Controller).

Implements:
1. Auto-detection of the STM32 F1 Virtual COM Port (VID 0x0483 / PID 0x5740).
2. Automation-defined USB control functions for switches, relays, INA219 sensors,
   heartbeat, and auto mode via the firmware ASCII protocol.
3. Flash configuration save/erase and controller reboot functions.
"""

from __future__ import annotations

import time
from typing import Dict, List, Optional, Union

try:
    import serial
    import serial.tools.list_ports
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "pyserial is required. Install it with: pip install pyserial"
    ) from exc


# USB descriptors from USB_DEVICE/App/usbd_desc.c
STM32_VID = 0x0483  # 1155
STM32_PID = 0x5740  # 22336
STM32_MANUFACTURER = "STMicroelectronics"
STM32_PRODUCT = "STM32 Virtual ComPort"


def list_available_ports() -> List[Dict[str, Optional[str]]]:
    """Return metadata for all currently connected serial COM ports."""
    ports = []
    for port in serial.tools.list_ports.comports():
        ports.append(
            {
                "device": port.device,
                "description": port.description,
                "manufacturer": port.manufacturer,
                "hwid": port.hwid,
                "vid": f"0x{port.vid:04X}" if port.vid is not None else None,
                "pid": f"0x{port.pid:04X}" if port.pid is not None else None,
            }
        )
    return ports


def find_f1_com_port(
    vid: int = STM32_VID,
    pid: int = STM32_PID,
    baudrate: int = 115200,
    verify_protocol: bool = False,
) -> str:
    """
    Automatically detect and return the COM port name of the STM32 F1 controller.

    Matches first by USB VID/PID (0x0483:0x5740), then falls back to STM32
    descriptor strings. Optionally probes the port with `r stats` to verify.
    """
    ports = list(serial.tools.list_ports.comports())
    exact_matches = [p for p in ports if p.vid == vid and p.pid == pid]

    string_matches = []
    for p in ports:
        if p in exact_matches:
            continue
        haystack = " ".join(
            str(x) for x in (p.description, p.manufacturer, p.product, p.hwid) if x
        ).lower()
        if any(
            token in haystack
            for token in ("stm32", "stmicroelectronics", "virtual comport")
        ):
            string_matches.append(p)

    candidates = exact_matches + string_matches
    if not candidates:
        available = ", ".join(f"{p.device} ({p.description})" for p in ports) or "none"
        raise RuntimeError(
            f"STM32 F1 controller COM port not found (VID=0x{vid:04X}, PID=0x{pid:04X}). "
            f"Available ports: {available}"
        )

    if not verify_protocol:
        return candidates[0].device

    for candidate in candidates:
        try:
            with serial.Serial(candidate.device, baudrate=baudrate, timeout=1.5) as ser:
                ser.reset_input_buffer()
                ser.write(b"r stats\n")
                reply = ser.readline().decode("ascii", errors="ignore").strip()
                if reply.startswith("rx="):
                    return candidate.device
        except serial.SerialException:
            continue

    raise RuntimeError(
        "Found candidate STM32 port(s), but none responded to the F1 ASCII protocol."
    )


class F1Controller:
    """High-level USB CDC automation client for the STM32 F1 EV Charger board."""

    def __init__(
        self,
        port: Optional[str] = None,
        baudrate: int = 115200,
        timeout: float = 2.5,
        auto_connect: bool = False,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial: Optional[serial.Serial] = None
        if auto_connect:
            self.connect()

    def __enter__(self) -> "F1Controller":
        if not self.is_connected:
            self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def connect(self, port: Optional[str] = None, verify_protocol: bool = False) -> str:
        """Open the USB serial connection, auto-detecting the COM port if omitted."""
        if self.is_connected:
            self.close()

        target_port = port or self.port or find_f1_com_port(
            baudrate=self.baudrate, verify_protocol=verify_protocol
        )
        self._serial = serial.Serial(
            port=target_port,
            baudrate=self.baudrate,
            timeout=self.timeout,
            write_timeout=self.timeout,
        )
        self._serial.reset_input_buffer()
        self._serial.reset_output_buffer()
        self.port = target_port
        return target_port

    def close(self) -> None:
        """Close the USB serial connection if open."""
        if self._serial is not None:
            try:
                if self._serial.is_open:
                    self._serial.close()
            finally:
                self._serial = None

    def _ensure_connected(self) -> serial.Serial:
        if not self.is_connected:
            self.connect()
        assert self._serial is not None
        return self._serial

    @staticmethod
    def _append_checksum(cmd: str) -> str:
        checksum = 0
        for ch in cmd.encode("ascii"):
            checksum ^= ch
        return f"{cmd}*{checksum}"

    def send_command(
        self,
        command: str,
        multiline: bool = False,
        use_checksum: bool = False,
        idle_wait: float = 0.15,
    ) -> Union[str, List[str]]:
        """Send an ASCII command terminated with LF and return the response line(s)."""
        ser = self._ensure_connected()
        ser.reset_input_buffer()

        payload = command.strip()
        if use_checksum:
            payload = self._append_checksum(payload)
        ser.write((payload + "\n").encode("ascii"))
        ser.flush()

        if not multiline:
            raw = ser.readline()
            if not raw:
                raise TimeoutError(f"No response from F1 controller for '{command}'.")
            return raw.decode("ascii", errors="replace").strip()

        lines: List[str] = []
        first = ser.readline()
        if not first:
            raise TimeoutError(f"No response from F1 controller for '{command}'.")
        lines.append(first.decode("ascii", errors="replace").strip())

        # Drain remaining lines in a multi-line response (e.g. `ina` or `help`)
        deadline = time.monotonic() + idle_wait
        while time.monotonic() < deadline:
            if ser.in_waiting > 0:
                line = ser.readline().decode("ascii", errors="replace").strip()
                if line:
                    lines.append(line)
                deadline = time.monotonic() + idle_wait
            else:
                time.sleep(0.02)
        return lines

    def _exec_action(self, action_name: str) -> str:
        resp = str(self.send_command(action_name))
        if resp.endswith("not a function"):
            raise ValueError(f"Firmware rejected command '{action_name}': {resp}")
        return resp

    # ------------------------------------------------------------------
    # Switch and Relay USB Control Functions
    # ------------------------------------------------------------------

    def all_on(self) -> str:
        """Turn ON all switches (1..4) and all relays (1..3)."""
        return self._exec_action("all_on")

    def all_off(self) -> str:
        """Turn OFF all switches (1..4) and all relays (1..3)."""
        return self._exec_action("all_off")

    def switch_all_on(self) -> str:
        """Turn ON switches 1..4."""
        return self._exec_action("switch_on")

    def switch_all_off(self) -> str:
        """Turn OFF switches 1..4."""
        return self._exec_action("switch_off")

    def set_switch(self, switch_id: int, state: bool) -> str:
        """Turn a single switch (1..4) ON or OFF."""
        if switch_id not in (1, 2, 3, 4):
            raise ValueError(f"switch_id must be 1..4, got {switch_id}")
        cmd = f"switch_{switch_id}_{'on' if state else 'off'}"
        return self._exec_action(cmd)

    def get_switch_status(self, switch_id: int) -> str:
        """Return 'ON' or 'OFF' for switch 1..4."""
        if switch_id not in (1, 2, 3, 4):
            raise ValueError(f"switch_id must be 1..4, got {switch_id}")
        return str(self.read_variable(f"switch_{switch_id}_status"))

    def set_relay(self, relay_id: int, state: bool) -> str:
        """Turn a single relay (1..3) ON or OFF."""
        if relay_id not in (1, 2, 3):
            raise ValueError(f"relay_id must be 1..3, got {relay_id}")
        cmd = f"relay_{relay_id}_{'on' if state else 'off'}"
        return self._exec_action(cmd)

    def get_relay_status(self, relay_id: int) -> str:
        """Return 'ON' or 'OFF' for relay 1..3."""
        if relay_id not in (1, 2, 3):
            raise ValueError(f"relay_id must be 1..3, got {relay_id}")
        return str(self.read_variable(f"relay_{relay_id}_status"))

    def get_all_relay_status(self) -> str:
        """Query combined relay status (`relay status`)."""
        return str(self.send_command("relay status"))

    # ------------------------------------------------------------------
    # Variable & INA219 Sensor Reading Functions
    # ------------------------------------------------------------------

    def read_variable(self, name: str) -> Union[float, bool, str]:
        """Query a firmware variable (e.g. vbus1, current2, INA219_status1, switch_1_status)."""
        resp = str(self.send_command(name))
        if "=" not in resp:
            raise ValueError(f"Unexpected response for '{name}': {resp}")
        _, raw_val = resp.split("=", 1)
        val = raw_val.strip()

        if name.startswith("INA219_status"):
            return val == "1"
        if val in ("ON", "OFF"):
            return val
        try:
            return float(val)
        except ValueError:
            return val

    def read_ina(self, channel: Optional[int] = None) -> Union[str, List[str]]:
        """Read formatted INA219 output for one channel (1..4) or all 4 channels."""
        if channel is None:
            return self.send_command("ina", multiline=True)
        if channel not in (1, 2, 3, 4):
            raise ValueError(f"INA channel must be 1..4, got {channel}")
        return str(self.send_command(f"ina {channel}"))

    def get_ina_channel(self, channel: int) -> Dict[str, Union[float, bool, str]]:
        """Read vbus, vshunt, current, and power variables for channel 1..5."""
        if channel not in (1, 2, 3, 4, 5):
            raise ValueError(f"channel must be 1..5, got {channel}")
        return {
            "vbus": self.read_variable(f"vbus{channel}"),
            "vshunt": self.read_variable(f"vshunt{channel}"),
            "current": self.read_variable(f"current{channel}"),
            "power": self.read_variable(f"power{channel}"),
        }

    # ------------------------------------------------------------------
    # System Configuration: Heartbeat, Auto Mode, Save, Erase, Reboot
    # ------------------------------------------------------------------

    def set_heartbeat(self, timing_ms: int) -> str:
        """Set heartbeat LED blink interval in milliseconds."""
        if timing_ms < 0:
            raise ValueError("timing_ms must be >= 0")
        return str(self.send_command(f"heartbeat {int(timing_ms)}"))

    def get_heartbeat(self) -> int:
        """Return current heartbeat timing in milliseconds."""
        resp = str(self.send_command("r heartbeat"))
        return int(resp)

    def set_auto_mode(self, enable: bool) -> str:
        """Enable or disable automatic water sensor control mode."""
        return str(self.send_command(f"w auto {1 if enable else 0}"))

    def get_auto_mode(self) -> bool:
        """Return True if auto mode is enabled."""
        return str(self.send_command("r auto")).strip() == "1"

    def get_stats(self) -> str:
        """Return USB rx/tx/overrun statistics."""
        return str(self.send_command("r stats"))

    def save(self) -> bool:
        """Save current configuration (heartbeat, relays, limits) to STM32 Flash."""
        resp = str(self.send_command("save"))
        if "Configuration saved" in resp:
            return True
        raise RuntimeError(f"Failed to save configuration: {resp}")

    def erase_config(self) -> bool:
        """Erase saved flash configuration and restore defaults."""
        resp = str(self.send_command("se"))
        if "Configuration erased" in resp:
            return True
        raise RuntimeError(f"Failed to erase configuration: {resp}")

    def reboot(
        self, wait_for_reconnect: bool = False, reconnect_timeout: float = 10.0
    ) -> bool:
        """
        Reboot the STM32 F1 controller (`reboot` -> NVIC_SystemReset).

        Closes the USB serial handle cleanly because USB CDC re-enumerates
        when the MCU resets. Optionally waits and reconnects once back online.
        """
        resp = str(self.send_command("reboot"))
        if "Rebooting" not in resp:
            raise RuntimeError(f"Unexpected reboot response: {resp}")

        self.close()
        if not wait_for_reconnect:
            return True

        time.sleep(1.0)
        deadline = time.monotonic() + reconnect_timeout
        while time.monotonic() < deadline:
            try:
                self.connect()
                return True
            except (RuntimeError, serial.SerialException):
                time.sleep(0.3)

        raise TimeoutError(
            f"Controller did not re-enumerate within {reconnect_timeout:.1f}s after reboot."
        )


# ----------------------------------------------------------------------
# Standalone Automation Functions
# ----------------------------------------------------------------------


def save_config(port: Optional[str] = None, controller: Optional[F1Controller] = None) -> bool:
    """Save configuration to STM32 F1 Flash (auto-detects COM port if controller omitted)."""
    if controller is not None:
        return controller.save()
    with F1Controller(port=port, auto_connect=True) as ctrl:
        return ctrl.save()


def reboot_controller(
    port: Optional[str] = None,
    controller: Optional[F1Controller] = None,
    wait_for_reconnect: bool = False,
    reconnect_timeout: float = 10.0,
) -> bool:
    """Reboot the STM32 F1 controller (auto-detects COM port if controller omitted)."""
    if controller is not None:
        return controller.reboot(
            wait_for_reconnect=wait_for_reconnect,
            reconnect_timeout=reconnect_timeout,
        )
    with F1Controller(port=port, auto_connect=True) as ctrl:
        return ctrl.reboot(
            wait_for_reconnect=wait_for_reconnect,
            reconnect_timeout=reconnect_timeout,
        )


if __name__ == "__main__":
    detected_port = find_f1_com_port()
    print(f"Detected F1 controller on: {detected_port}")
    with F1Controller(port=detected_port, auto_connect=True) as f1:
        print("Stats:", f1.get_stats())
        print("Relays:", f1.get_all_relay_status())
        print("INA219:", f1.read_ina())
