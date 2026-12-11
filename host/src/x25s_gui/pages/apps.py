"""控制样例: position servo, torque control and admittance, running on the ESP32."""

from __future__ import annotations

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QSlider,
    QTabWidget, QVBoxLayout, QWidget,
)

from .. import protocol
from ..state import AppState, Sequencer, Step
from .params import LABELS

APP_PARAMS = {
    "servo": ["servo.kp", "servo.kd", "servo.vmax", "servo.acc", "servo.comp"],
    "torque": ["torque.kd", "torque.vmax_rpm", "torque.window", "torque.comp"],
    "admit": ["admit.m", "admit.b", "admit.k", "admit.dead", "admit.lpf_hz", "admit.kp", "admit.kd",
              "admit.range", "admit.maxerr", "admit.comp", "admit.vmax_rpm"],
}
DESCRIPTIONS = {
    "servo": "梯形速度规划生成目标位置与目标转速，经 MIT（Kp/Kd + 摩擦/齿槽前馈）跟踪。"
             "目标为输出端角度，相对本次使能起点。转子在齿槽处卡顿时，目标被限制在电流预算内并暂停推进（显示“电流饱和”），"
             "跟上后继续，不再停机。",
    "torque": "Kp=0、目标位置固定在起点，前馈 = 指令力矩 + 摩擦/齿槽补偿，Kd 提供阻尼。"
              "静止时按指令方向加起步补偿；转速超过上限的 80% 后逐步减小力矩，120% 才停机；"
              "到达位置窗口后向外的力矩被撤除，需施加反向力矩才能回来。",
    "admit": "用电流与摩擦/齿槽模型之差估算外力矩（无力传感器），驱动虚拟 M/B/K 模型，"
             "其位置由 MIT 内环跟踪。用手推动输出轴即可看到柔顺跟随，松手后回到平衡点；"
             "推力超过电流预算时以恒定最大力矩让位（显示“电流饱和”），不再停机。",
}


class ParamBox(QGroupBox):
    """Editors for one app's runtime parameters (written with param set, IDLE only)."""

    def __init__(self, state: AppState, names: list[str]) -> None:
        super().__init__("样例参数（需 IDLE 才能写入）")
        self.state = state
        self.names = names
        self.editors: dict[str, QDoubleSpinBox | QCheckBox] = {}
        form = QFormLayout(self)
        for n in names:
            if n.endswith(".comp"):
                w = QCheckBox("启用")
                w.setChecked(True)
            else:
                w = QDoubleSpinBox()
                w.setDecimals(4)
                w.setRange(-1e6, 1e6)
            self.editors[n] = w
            form.addRow(LABELS.get(n, n), w)
        row = QHBoxLayout()
        self.apply = QPushButton("写入参数")
        self.status = QLabel("")
        self.status.setObjectName("muted")
        row.addWidget(self.apply)
        row.addWidget(self.status)
        row.addStretch()
        form.addRow(row)
        self.apply.clicked.connect(self.write)
        state.params_changed.connect(self.load)

    def load(self) -> None:
        for n, w in self.editors.items():
            p = self.state.params.get(n)
            if not p:
                continue
            if isinstance(w, QCheckBox):
                w.setChecked(p.value != 0)
            else:
                w.setRange(p.minimum, p.maximum)
                w.setValue(p.value)
                w.setSuffix(f" {p.unit}" if p.unit else "")

    def write(self) -> None:
        pending = []
        for n, w in self.editors.items():
            p = self.state.params.get(n)
            value = (1.0 if w.isChecked() else 0.0) if isinstance(w, QCheckBox) else w.value()
            if p is None or abs(value - p.value) > 1e-12:
                pending.append((n, value))
        if not pending:
            self.status.setText("无修改")
            return
        results: list[str] = []

        def send(i: int) -> None:
            if i == len(pending):
                self.status.setText("；".join(results))
                self.state.link.request("param list")
                return
            n, v = pending[i]
            self.state.link.request(f"param set {n} {v:.6g}",
                                    lambda a, n=n: (results.append(f"{n} {'✓' if a.ok else a.message}"), send(i + 1)))

        send(0)


class AppTab(QWidget):
    def __init__(self, state: AppState, app: str, title: str) -> None:
        super().__init__()
        self.state = state
        self.app = app
        self.seq = Sequencer(state.link)
        root = QHBoxLayout(self)
        left = QVBoxLayout()
        desc = QLabel(DESCRIPTIONS[app])
        desc.setWordWrap(True)
        desc.setObjectName("muted")
        left.addWidget(desc)

        run = QGroupBox(f"{title}运行")
        rv = QVBoxLayout(run)
        btns = QHBoxLayout()
        self.btn_start = QPushButton("启动（切换 MIT → 使能 → 启动）")
        self.btn_start.setObjectName("primary")
        self.btn_stop = QPushButton("停止")
        btns.addWidget(self.btn_start)
        btns.addWidget(self.btn_stop)
        rv.addLayout(btns)
        self.setpoint_box = QFormLayout()
        rv.addLayout(self.setpoint_box)
        self.live = QLabel("未运行")
        self.live.setWordWrap(True)
        rv.addWidget(self.live)
        self.progress = QLabel("")
        self.progress.setObjectName("muted")
        rv.addWidget(self.progress)
        left.addWidget(run)
        left.addStretch()
        root.addLayout(left, 3)
        self.params = ParamBox(state, APP_PARAMS[app])
        root.addWidget(self.params, 2)

        self.btn_start.clicked.connect(self.start)
        self.btn_stop.clicked.connect(lambda: state.link.request("app stop"))
        self.seq.progress.connect(lambda s: self.progress.setText(f"进行中：{s}"))
        self.seq.finished.connect(self._finished)
        state.telemetry_changed.connect(self._on_tlm)
        self._pending_set: tuple[str, float] | None = None
        self._throttle = QTimer(self)
        self._throttle.setInterval(100)
        self._throttle.timeout.connect(self._flush)
        self._throttle.start()

    @property
    def running(self) -> bool:
        t = self.state.latest
        return bool(t and t.live and t.app_name == self.app)

    def start(self) -> None:
        st = self.state
        steps = []
        if st.stage == "FAULT":
            steps.append(Step("清除故障", "clear", lambda: st.stage == "IDLE"))
        if st.stage == "ARMED":
            steps.append(Step("停止", "stop", lambda: st.stage == "IDLE"))
        steps += [
            Step("切换 MIT 模式", "mode mit", lambda: st.stage == "IDLE" and st.selected_mode == "mit"),
            Step("使能", "arm", lambda: st.stage == "ARMED"),
            Step("启动样例", f"app {self.app} start", lambda: self.running),
        ]
        self.seq.run(steps)

    def _finished(self, ok: bool, msg: str) -> None:
        self.progress.setText("已启动" if ok else f"失败：{msg}")
        if ok:
            self.on_started()

    def on_started(self) -> None:
        """Push the current setpoint once the app is live."""

    def queue_set(self, key: str, value: float) -> None:
        self._pending_set = (key, value)

    def _flush(self) -> None:
        if self._pending_set and self.running:
            key, value = self._pending_set
            self._pending_set = None
            self.state.link.request(f"app set {key} {value:.5g}")

    def _on_tlm(self, t: protocol.Telemetry) -> None:
        if not self.running:
            self.live.setText(f"未运行（{t.stage_name}）")
            return
        flags = "、".join(t.app_flags) or "无"
        if "位置窗口" in t.app_flags and self.app == "torque":
            flags += "（已到达位置窗口：向外的力矩已撤除，请减小或施加反向力矩）"
        self.live.setText(
            f"运行中｜输出 {t.output_deg(self.state.ratio):+.3f}°｜目标 {t.target_output_deg(self.state.ratio):+.3f}°｜"
            f"力矩 {t.tau:+.3f} N·m｜电流 {t.current:+.3f} A（预测 {t.predicted:+.3f}）｜标志：{flags}")


def slider_pair(lo: float, hi: float, decimals: int, suffix: str) -> tuple[QDoubleSpinBox, QSlider]:
    spin = QDoubleSpinBox()
    spin.setRange(lo, hi)
    spin.setDecimals(decimals)
    spin.setSuffix(" " + suffix)
    spin.setSingleStep(10 ** -decimals * 10)
    slider = QSlider(Qt.Horizontal)
    scale = 10 ** decimals
    slider.setRange(int(lo * scale), int(hi * scale))
    slider.valueChanged.connect(lambda v: spin.setValue(v / scale))

    def follow(v: float) -> None:
        slider.blockSignals(True)
        slider.setValue(int(round(v * scale)))
        slider.blockSignals(False)

    spin.valueChanged.connect(follow)
    return spin, slider


class ServoTab(AppTab):
    def __init__(self, state: AppState) -> None:
        super().__init__(state, "servo", "位置伺服")
        self.goal, slider = slider_pair(-60, 60, 2, "° 输出")
        self.setpoint_box.addRow("目标位置", self.goal)
        self.setpoint_box.addRow("", slider)
        quick = QHBoxLayout()
        for v in (-10, -2, 0, 2, 10):
            b = QPushButton(f"{v:+d}°" if v else "0°")
            b.clicked.connect(lambda _=False, v=v: self.goal.setValue(v))
            quick.addWidget(b)
        self.setpoint_box.addRow("快捷", quick)
        self.sweep = QCheckBox("自动往复")
        self.amp = QDoubleSpinBox(); self.amp.setRange(0.1, 60); self.amp.setValue(5); self.amp.setSuffix(" °")
        self.period = QDoubleSpinBox(); self.period.setRange(1, 60); self.period.setValue(4); self.period.setSuffix(" s")
        row = QHBoxLayout(); row.addWidget(self.sweep); row.addWidget(QLabel("幅值")); row.addWidget(self.amp)
        row.addWidget(QLabel("周期")); row.addWidget(self.period)
        self.setpoint_box.addRow("演示", row)
        self.goal.valueChanged.connect(lambda v: self.queue_set("goal", v))
        self._sign = 1
        self._sweep_timer = QTimer(self)
        self._sweep_timer.timeout.connect(self._toggle)
        self.sweep.toggled.connect(self._sweep_toggled)

    def on_started(self) -> None:
        self.queue_set("goal", self.goal.value())

    def _sweep_toggled(self, on: bool) -> None:
        if on:
            self._sweep_timer.start(int(self.period.value() * 500))
        else:
            self._sweep_timer.stop()

    def _toggle(self) -> None:
        self._sign = -self._sign
        self.goal.setValue(self._sign * self.amp.value())


class TorqueTab(AppTab):
    def __init__(self, state: AppState) -> None:
        super().__init__(state, "torque", "力矩控制")
        self.tau, slider = slider_pair(-0.8, 0.8, 3, "N·m 输出")
        self.setpoint_box.addRow("指令力矩", self.tau)
        self.setpoint_box.addRow("", slider)
        zero = QPushButton("归零")
        zero.clicked.connect(lambda: self.tau.setValue(0))
        self.setpoint_box.addRow("", zero)
        self.cap = QLabel("")
        self.cap.setObjectName("muted")
        self.setpoint_box.addRow("", self.cap)
        self.tau.valueChanged.connect(lambda v: self.queue_set("tau", v))
        state.params_changed.connect(self._update_cap)

    def _update_cap(self) -> None:
        cap = self.state.value("lim.ff_a", 0.5) * self.state.nm_per_amp
        self.cap.setText(f"上限约 ±{cap:.2f} N·m（= 前馈上限 × Kt × 减速比 × 效率，含补偿量）；X25S 实测约 0.2 N·m 起转")

    def on_started(self) -> None:
        self.tau.setValue(0)
        self.queue_set("tau", 0)


class AdmitTab(AppTab):
    def __init__(self, state: AppState) -> None:
        super().__init__(state, "admit", "导纳控制")
        self.x0, slider = slider_pair(-30, 30, 2, "° 输出")
        self.setpoint_box.addRow("平衡位置", self.x0)
        self.setpoint_box.addRow("", slider)
        self.hint = QLabel("")
        self.hint.setWordWrap(True)
        self.hint.setObjectName("muted")
        self.setpoint_box.addRow("", self.hint)
        self.x0.valueChanged.connect(lambda v: self.queue_set("x0", v))
        state.params_changed.connect(self._update_hint)
        self._update_hint()

    def _update_hint(self) -> None:
        # Firmware app budget: 0.8 x predicted-current ceiling (0.85 x lim.fb_a).
        budget = 0.8 * 0.85 * self.state.value("lim.fb_a", 1.0)
        self.hint.setText(f"提示：先用小 K、大 B 试推；推力超过电流预算（约 {budget:.2f} A，输出端约 "
                          f"{budget * self.state.nm_per_amp:.2f} N·m）时电机会让位而不是停机。")

    def on_started(self) -> None:
        self.queue_set("x0", self.x0.value())


class AppsPage(QWidget):
    def __init__(self, state: AppState) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        tabs = QTabWidget()
        self.servo = ServoTab(state)
        self.torque = TorqueTab(state)
        self.admit = AdmitTab(state)
        tabs.addTab(self.servo, "位置伺服")
        tabs.addTab(self.torque, "力矩控制")
        tabs.addTab(self.admit, "导纳控制")
        self.tabs = tabs
        root.addWidget(tabs)
