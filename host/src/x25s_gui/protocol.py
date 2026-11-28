"""Line protocol of the X25S bench firmware (see README "host link").

Pure functions only: everything here is unit-tested without Qt or a serial port.
Protocol units are rotor side; output-side values divide by the gear ratio.
"""

from __future__ import annotations

from dataclasses import dataclass, field

COUNTS_PER_TURN = 2097152
STAGES = ["IDLE", "WAIT_STOP", "WAIT_SEED", "WAIT_RUN", "ARMED", "STOPPING", "FAULT"]
RUNS = ["none", "test", "live"]
APPS = ["none", "servo", "torque", "admit"]
APP_FLAGS = {
    1 << 0: "前馈饱和",
    1 << 1: "设定值限幅",
    1 << 2: "位置窗口",
    1 << 3: "速度限幅",
    1 << 4: "电流饱和",
}


def counts_to_deg(counts: int) -> float:
    return counts * 360.0 / COUNTS_PER_TURN


@dataclass(frozen=True)
class Telemetry:
    seq: int
    ms: int
    stage: int
    run: int
    app: int
    position: int  # rotor counts, absolute
    rpm: float  # rotor
    current: float  # A
    target: int  # rotor counts
    target_rpm: float
    predicted: float  # A, MIT model of the last target
    tau: float  # output N*m (app estimate or measured)
    flags: int
    anchor: int
    drops: int

    @property
    def stage_name(self) -> str:
        return STAGES[self.stage] if 0 <= self.stage < len(STAGES) else "?"

    @property
    def app_name(self) -> str:
        return APPS[self.app] if 0 <= self.app < len(APPS) else "?"

    @property
    def faulted(self) -> bool:
        return bool(self.flags & 1)

    @property
    def live(self) -> bool:
        return bool(self.flags & 2)

    @property
    def app_flags(self) -> list[str]:
        bits = self.flags >> 8
        return [name for bit, name in APP_FLAGS.items() if bits & bit]

    def rotor_deg(self) -> float:
        return counts_to_deg(self.position - self.anchor)

    def target_rotor_deg(self) -> float:
        return counts_to_deg(self.target - self.anchor)

    def output_deg(self, ratio: float) -> float:
        return self.rotor_deg() / ratio

    def target_output_deg(self, ratio: float) -> float:
        return self.target_rotor_deg() / ratio


@dataclass(frozen=True)
class Ack:
    request_id: str
    ok: bool
    message: str


@dataclass
class Param:
    index: int
    name: str
    value: float
    minimum: float
    maximum: float
    default: float
    unit: str
    integer: bool

    def format(self, value: float | None = None) -> str:
        v = self.value if value is None else value
        return str(int(round(v))) if self.integer else f"{v:.6g}"


@dataclass
class KeyValueLine:
    kind: str
    head: list[str] = field(default_factory=list)
    values: dict[str, str] = field(default_factory=dict)


def _ints(parts: list[str]) -> list[int]:
    return [int(p) for p in parts]


def parse_telemetry(line: str) -> Telemetry | None:
    parts = line.strip().split(",")
    if len(parts) != 16 or parts[0] != "TLM":
        return None
    try:
        v = _ints(parts[1:])
    except ValueError:
        return None
    return Telemetry(
        seq=v[0], ms=v[1], stage=v[2], run=v[3], app=v[4], position=v[5], rpm=v[6] / 10.0,
        current=v[7] / 1000.0, target=v[8], target_rpm=v[9] / 10.0, predicted=v[10] / 1000.0,
        tau=v[11] / 1000.0, flags=v[12], anchor=v[13], drops=v[14],
    )


def parse_ack(line: str) -> Ack | None:
    parts = line.strip().split(",", 3)
    if len(parts) < 3 or parts[0] != "ACK" or parts[2] not in ("OK", "ERR"):
        return None
    return Ack(parts[1], parts[2] == "OK", parts[3] if len(parts) > 3 else "")


def parse_param(line: str) -> Param | None:
    parts = line.strip().split(",")
    if len(parts) != 9 or parts[0] != "PARAM":
        return None
    try:
        return Param(int(parts[1]), parts[2], float(parts[3]), float(parts[4]), float(parts[5]),
                     float(parts[6]), parts[7], parts[8] == "1")
    except ValueError:
        return None


def parse_key_values(line: str) -> KeyValueLine | None:
    """STAT / TEST / INFO / FB lines: leading positional fields then k=v pairs."""
    parts = line.strip().split(",")
    if not parts or parts[0] not in ("STAT", "TEST", "INFO", "FB", "TRACE_END"):
        return None
    out = KeyValueLine(parts[0])
    for p in parts[1:]:
        if "=" in p:
            k, v = p.split("=", 1)
            out.values[k] = v
        else:
            out.head.append(p)
    return out


def with_id(request_id: str, command: str) -> str:
    """Prefix a command with a request id; '!' is the firmware's e-stop byte."""
    if "!" in command or "\n" in command:
        raise ValueError("commands may not contain '!' or newlines")
    if not request_id.isalnum() or not 1 <= len(request_id) <= 8:
        raise ValueError("request id must be 1-8 alphanumerics")
    return f"#{request_id} {command}"


def output_to_rotor_deg(output_deg: float, ratio: float) -> float:
    return output_deg * ratio


def output_torque_per_amp(kt: float, ratio: float, eff: float) -> float:
    return kt * ratio * eff
