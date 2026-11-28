"""Serial link to the bench firmware: reader thread, request ids, heartbeat."""

from __future__ import annotations

import itertools
import subprocess
import sys
import threading
import time
from collections.abc import Callable

import serial
from PySide6.QtCore import QObject, QThread, QTimer, Signal

from . import protocol

AckCallback = Callable[[protocol.Ack], None]
HEARTBEAT_MS = 200
ACK_TIMEOUT_S = 3.0


class _Reader(QThread):
    line = Signal(str)
    failed = Signal(str)

    def __init__(self, port: serial.Serial) -> None:
        super().__init__()
        self._port = port
        self._running = True

    def stop(self) -> None:
        self._running = False

    def run(self) -> None:
        buf = b""
        while self._running:
            try:
                chunk = self._port.read(4096)
            except (serial.SerialException, OSError) as exc:
                self.failed.emit(str(exc))
                return
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                self.line.emit(raw.decode("utf-8", errors="replace").rstrip("\r"))


class SerialLink(QObject):
    """Owns the port. All signals are delivered on the GUI thread."""

    connected = Signal(str)
    disconnected = Signal(str)
    line_received = Signal(str)
    line_sent = Signal(str)
    telemetry = Signal(object)  # protocol.Telemetry
    param = Signal(object)  # protocol.Param
    param_end = Signal(str)  # source: defaults / nvs / ...
    info = Signal(object)  # protocol.KeyValueLine
    status = Signal(object)  # STAT KeyValueLine
    test_summary = Signal(object)  # TEST KeyValueLine
    ack = Signal(object)  # protocol.Ack

    def __init__(self) -> None:
        super().__init__()
        self._port: serial.Serial | None = None
        self._reader: _Reader | None = None
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self._pending: dict[str, tuple[float, AckCallback | None]] = {}
        self._hb = QTimer(self)
        self._hb.setInterval(HEARTBEAT_MS)
        self._hb.timeout.connect(self._heartbeat)
        self._sweep = QTimer(self)
        self._sweep.setInterval(250)
        self._sweep.timeout.connect(self._expire)
        self._failing = False
        self.rx_lines = 0  # lines received since open, for "no data" diagnostics

    @property
    def is_open(self) -> bool:
        return self._port is not None and self._port.is_open

    def open(self, port_name: str, lines_low: bool = False) -> None:
        """Open like common serial monitors (DTR/RTS asserted) unless `lines_low`.

        Bench finding (2026-11-25): forcing DTR/RTS low on open reset the ESP32-S3
        through its USB-Serial-JTAG (rst:0x15) and host->board commands then went
        unanswered; the default line state is what the working serial tools use.
        """
        self.close()
        port = serial.Serial()
        port.port = port_name
        port.baudrate = 115200
        port.timeout = 0.05
        port.write_timeout = 0.5
        if lines_low:
            port.dtr = False
            port.rts = False
        port.open()
        self._claim_exclusive(port)
        self._port = port
        self._failing = False
        self.rx_lines = 0
        self._reader = _Reader(port)
        self._reader.line.connect(self._on_line)
        self._reader.failed.connect(self._on_failure)
        self._reader.start()
        self._hb.start()
        self._sweep.start()
        self.connected.emit(port_name)

    @staticmethod
    def _claim_exclusive(port: serial.Serial) -> None:
        """TIOCEXCL: later open() calls by other programs fail with EBUSY.

        Bench finding (2026-11-25): another host tool kept opening the same
        ESP32 port, splitting incoming lines and writing stray bytes.
        """
        if sys.platform == "win32":
            return  # Windows already opens COM ports exclusively
        import fcntl
        import termios

        try:
            fcntl.ioctl(port.fd, termios.TIOCEXCL)
        except OSError:
            pass

    @staticmethod
    def other_holders(port_name: str) -> list[str]:
        """Processes (other than this one) that currently have the port open."""
        # Virtual ptys (the simulator) are always held by their creator; skip them.
        if sys.platform == "win32" or port_name.startswith(("/dev/ttys", "/dev/pts/")):
            return []
        try:
            out = subprocess.run(["lsof", "-F", "pc", port_name], capture_output=True, text=True, timeout=3).stdout
        except (OSError, subprocess.SubprocessError):
            return []
        import os

        holders, pid = [], None
        for line in out.splitlines():
            if line.startswith("p"):
                pid = line[1:]
            elif line.startswith("c") and pid and pid != str(os.getpid()):
                holders.append(f"{line[1:]} (PID {pid})")
        return holders

    def close(self, reason: str = "已断开") -> None:
        self._hb.stop()
        self._sweep.stop()
        if self._reader:
            self._reader.stop()
            self._reader.wait(500)
            self._reader = None
        if self._port:
            try:
                self._port.close()
            except serial.SerialException:
                pass
            self._port = None
            for cb in [cb for _, cb in self._pending.values() if cb]:
                cb(protocol.Ack("", False, reason))
            self._pending.clear()
            self.disconnected.emit(reason)

    def _write(self, data: bytes) -> bool:
        if not self.is_open:
            return False
        with self._lock:
            try:
                self._port.write(data)
                return True
            except (serial.SerialException, OSError) as exc:
                # Bind the message now: `exc` is unbound once the except block ends.
                message = f"写入失败（{type(exc).__name__}）: {exc}"
                if not self._failing:
                    self._failing = True
                    QTimer.singleShot(0, lambda: self.close(message))
                return False

    def estop(self) -> None:
        """Raw '!' byte: the firmware stops the motor wherever it appears."""
        self._write(b"!\n")
        self.line_sent.emit("! (急停)")

    def send_raw(self, text: str) -> None:
        if self._write((text + "\n").encode()):
            self.line_sent.emit(text)

    def request(self, command: str, callback: AckCallback | None = None) -> str:
        """Send with a fresh request id; callback receives the matching ACK."""
        rid = format(next(self._ids), "x")
        line = protocol.with_id(rid, command)
        self._pending[rid] = (time.monotonic() + ACK_TIMEOUT_S, callback)
        if not self._write((line + "\n").encode()):
            self._pending.pop(rid, None)
            if callback:
                callback(protocol.Ack(rid, False, "未连接"))
        else:
            self.line_sent.emit(line)
        return rid

    def _heartbeat(self) -> None:
        self._write(b"hb\n")

    def _expire(self) -> None:
        now = time.monotonic()
        for rid in [r for r, (deadline, _) in self._pending.items() if deadline < now]:
            _, cb = self._pending.pop(rid)
            if cb:
                cb(protocol.Ack(rid, False, "应答超时"))

    def _on_failure(self, message: str) -> None:
        self.close(f"串口错误: {message}")

    def _on_line(self, line: str) -> None:
        self.rx_lines += 1
        self.line_received.emit(line)
        if line.startswith("TLM,"):
            if (t := protocol.parse_telemetry(line)) is not None:
                self.telemetry.emit(t)
        elif line.startswith("ACK,"):
            if (a := protocol.parse_ack(line)) is not None:
                _, cb = self._pending.pop(a.request_id, (0.0, None))
                self.ack.emit(a)
                if cb:
                    cb(a)
        elif line.startswith("PARAM,"):
            if (p := protocol.parse_param(line)) is not None:
                self.param.emit(p)
        elif line.startswith("PARAM_END,"):
            parts = line.split(",")
            self.param_end.emit(parts[2] if len(parts) > 2 else "")
        elif line.startswith(("STAT,", "TEST,", "INFO,")):
            kv = protocol.parse_key_values(line)
            if kv is None:
                return
            {"STAT": self.status, "TEST": self.test_summary, "INFO": self.info}[kv.kind].emit(kv)
