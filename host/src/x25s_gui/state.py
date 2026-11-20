"""Shared GUI state: latest telemetry, parameters, ring buffers, command sequencer."""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from PySide6.QtCore import QObject, QTimer, Signal

from . import protocol
from .link import SerialLink

HISTORY_S = 15.0
CAPACITY = 2000


class Ring:
    """Fixed-size time series for the plot panel."""

    def __init__(self, names: list[str], capacity: int = CAPACITY) -> None:
        self.t = np.full(capacity, np.nan)
        self.data = {n: np.full(capacity, np.nan) for n in names}
        self.i = 0
        self.capacity = capacity

    def push(self, t: float, **values: float) -> None:
        k = self.i % self.capacity
        self.t[k] = t
        for n, v in values.items():
            self.data[n][k] = v
        self.i += 1

    def view(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        n = min(self.i, self.capacity)
        start = self.i - n
        idx = np.arange(start, self.i) % self.capacity
        return self.t[idx], self.data[name][idx]

    def clear(self) -> None:
        self.t[:] = np.nan
        for a in self.data.values():
            a[:] = np.nan
        self.i = 0


class AppState(QObject):
    telemetry_changed = Signal(object)
    params_changed = Signal()
    info_changed = Signal(object)
    reason_changed = Signal(str)

    def __init__(self, link: SerialLink) -> None:
        super().__init__()
        self.link = link
        self.latest: protocol.Telemetry | None = None
        self.params: dict[str, protocol.Param] = {}
        self.param_source = ""
        self.info: protocol.KeyValueLine | None = None
        self.reason = "none"
        self.selected_mode = "mit"
        self.ring = Ring(["out", "target", "rpm", "target_rpm", "current", "predicted", "tau"])
        self._t0 = time.monotonic()
        self._seq = None
        self.lost = 0
        link.telemetry.connect(self._on_telemetry)
        link.param.connect(self._on_param)
        link.param_end.connect(self._on_param_end)
        link.info.connect(self._on_info)
        link.status.connect(self._on_status)

    # Model constants from the firmware parameter table (defaults until loaded).
    def value(self, name: str, default: float) -> float:
        p = self.params.get(name)
        return p.value if p else default

    @property
    def ratio(self) -> float:
        return self.value("mot.ratio", 50.0)

    @property
    def nm_per_amp(self) -> float:
        return protocol.output_torque_per_amp(self.value("mot.kt", 0.042), self.ratio, self.value("mot.eff", 0.6))

    @property
    def stage(self) -> str:
        return self.latest.stage_name if self.latest else "?"

    def _on_telemetry(self, t: protocol.Telemetry) -> None:
        if self._seq is not None and t.seq > self._seq + 1:
            self.lost += t.seq - self._seq - 1
        self._seq = t.seq
        self.latest = t
        r = self.ratio
        armed = t.stage_name == "ARMED"
        self.ring.push(
            time.monotonic() - self._t0,
            out=t.output_deg(r),
            target=t.target_output_deg(r) if armed else np.nan,
            rpm=t.rpm,
            target_rpm=t.target_rpm if armed else np.nan,
            current=t.current,
            predicted=t.predicted if armed else np.nan,
            tau=t.tau,
        )
        self.telemetry_changed.emit(t)

    def _on_param(self, p: protocol.Param) -> None:
        self.params[p.name] = p

    def _on_param_end(self, source: str) -> None:
        self.param_source = source
        self.params_changed.emit()

    def _on_info(self, kv: protocol.KeyValueLine) -> None:
        self.info = kv
        self.info_changed.emit(kv)

    def _on_status(self, kv: protocol.KeyValueLine) -> None:
        if len(kv.head) >= 3:
            self.selected_mode = kv.head[2]
        reason = kv.values.get("reason", "none")
        if reason != self.reason:
            self.reason = reason
            self.reason_changed.emit(reason)


@dataclass
class Step:
    """Either a command (waits for ACK OK) or a wait on the live telemetry."""

    description: str
    command: str | None = None
    until: Callable[[], bool] | None = None
    timeout_s: float = 3.0


class Sequencer(QObject):
    """Runs mode/arm/start chains so the operator presses one button."""

    progress = Signal(str)
    finished = Signal(bool, str)

    def __init__(self, link: SerialLink) -> None:
        super().__init__()
        self.link = link
        self._steps: list[Step] = []
        self._deadline = 0.0
        self._waiting = False
        self._poll = QTimer(self)
        self._poll.setInterval(50)
        self._poll.timeout.connect(self._tick)

    @property
    def busy(self) -> bool:
        return bool(self._steps)

    def run(self, steps: list[Step]) -> None:
        if self.busy:
            self.finished.emit(False, "上一个操作尚未完成")
            return
        self._steps = list(steps)
        self._next()

    def cancel(self, why: str = "已取消") -> None:
        if self._steps:
            self._steps = []
            self._poll.stop()
            self.finished.emit(False, why)

    def _next(self) -> None:
        if not self._steps:
            self._poll.stop()
            self.finished.emit(True, "完成")
            return
        step = self._steps[0]
        self.progress.emit(step.description)
        self._deadline = time.monotonic() + step.timeout_s
        if step.command:
            self._waiting = True
            self.link.request(step.command, self._on_ack)
        else:
            self._poll.start()

    def _on_ack(self, ack: protocol.Ack) -> None:
        if not self._steps or not self._waiting:
            return
        self._waiting = False
        if not ack.ok:
            self.cancel(f"{self._steps[0].description}失败: {ack.message}")
            return
        step = self._steps[0]
        if step.until is None:
            self._steps.pop(0)
            self._next()
        else:
            self._poll.start()

    def _tick(self) -> None:
        if not self._steps:
            self._poll.stop()
            return
        step = self._steps[0]
        if step.until and step.until():
            self._poll.stop()
            self._steps.pop(0)
            self._next()
        elif time.monotonic() > self._deadline:
            self.cancel(f"{step.description}超时")
