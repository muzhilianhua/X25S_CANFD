"""命令发送: mode / arm / stop / clear and one-shot tests in the three motor modes."""

from __future__ import annotations

from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QPushButton, QSpinBox, QStackedWidget, QVBoxLayout, QWidget,
)

from .. import protocol
from ..state import AppState, Sequencer, Step

MODES = [("mit", "MIT 运控"), ("pos", "位置模式"), ("speed", "速度模式")]


def spin(lo: float, hi: float, val: float, step: float, decimals: int = 3, suffix: str = "") -> QDoubleSpinBox:
    s = QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(decimals)
    s.setSingleStep(step)
    s.setValue(val)
    if suffix:
        s.setSuffix(" " + suffix)
    return s


class CommandsPage(QWidget):
    def __init__(self, state: AppState) -> None:
        super().__init__()
        self.state = state
        self.link = state.link
        self.seq = Sequencer(self.link)
        root = QVBoxLayout(self)

        ctl = QGroupBox("电机控制")
        g = QGridLayout(ctl)
        self.mode = QComboBox()
        for key, label in MODES:
            self.mode.addItem(label, key)
        self.btn_mode = QPushButton("切换模式")
        self.btn_arm = QPushButton("使能 (arm)")
        self.btn_arm.setObjectName("primary")
        self.btn_stop = QPushButton("停止")
        self.btn_clear = QPushButton("清除故障")
        self.trace = QCheckBox("逐帧 trace")
        self.tlm = QComboBox()
        for hz in ("100", "50", "0"):
            self.tlm.addItem(f"遥测 {hz} Hz" if hz != "0" else "遥测关闭", hz)
        g.addWidget(QLabel("模式"), 0, 0)
        g.addWidget(self.mode, 0, 1)
        g.addWidget(self.btn_mode, 0, 2)
        g.addWidget(self.btn_arm, 0, 3)
        g.addWidget(self.btn_stop, 0, 4)
        g.addWidget(self.btn_clear, 0, 5)
        g.addWidget(self.trace, 1, 1)
        g.addWidget(self.tlm, 1, 2)
        self.stage = QLabel("状态：—")
        self.reason = QLabel("原因：none")
        self.reason.setObjectName("muted")
        g.addWidget(self.stage, 1, 3, 1, 2)
        g.addWidget(self.reason, 2, 0, 1, 6)
        root.addWidget(ctl)

        test = QGroupBox("单次测试（协议单位为转子侧；结束后自动停止）")
        v = QVBoxLayout(test)
        self.stack = QStackedWidget()
        # MIT
        mit = QWidget(); f = QFormLayout(mit)
        self.mit_delta = spin(-3600, 3600, 5, 1, 2, "° 转子")
        self.mit_rpm = spin(-2000, 2000, 0, 10, 1, "rpm")
        self.mit_kp = spin(0, 0.008, 0.008, 0.001, 4)
        self.mit_kd = spin(0, 1, 1, 0.1, 2)
        self.mit_ff = spin(-0.6, 0.6, 0, 0.01, 3, "A")
        self.mit_ms = QSpinBox(); self.mit_ms.setRange(100, 3000); self.mit_ms.setValue(1000); self.mit_ms.setSuffix(" ms")
        for label, w in [("相对角度", self.mit_delta), ("目标转速", self.mit_rpm), ("Kp", self.mit_kp),
                         ("Kd", self.mit_kd), ("前馈电流", self.mit_ff), ("时长", self.mit_ms)]:
            f.addRow(label, w)
        self.mit_hint = QLabel(); self.mit_hint.setObjectName("muted"); f.addRow("", self.mit_hint)
        # Position
        pos = QWidget(); f2 = QFormLayout(pos)
        self.pos_delta = spin(-3600, 3600, 15, 1, 2, "° 转子")
        self.pos_field = spin(0, 3000, 0, 10, 1, "rpm")
        self.pos_ms = QSpinBox(); self.pos_ms.setRange(100, 3000); self.pos_ms.setValue(2000); self.pos_ms.setSuffix(" ms")
        f2.addRow("相对角度", self.pos_delta); f2.addRow("速度字段", self.pos_field); f2.addRow("时长", self.pos_ms)
        n2 = QLabel("位置模式为内部阶跃，起步电流约 0.03 A/度误差；速度字段实测不限速（厂家：内部限速 3000 rpm）。")
        n2.setObjectName("muted"); n2.setWordWrap(True); f2.addRow("", n2)
        # Speed
        spd = QWidget(); f3 = QFormLayout(spd)
        self.spd_rpm = spin(-2000, 2000, 120, 10, 1, "rpm")
        self.spd_ms = QSpinBox(); self.spd_ms.setRange(100, 3000); self.spd_ms.setValue(2000); self.spd_ms.setSuffix(" ms")
        f3.addRow("目标转速", self.spd_rpm); f3.addRow("时长", self.spd_ms)
        self.spd_hint = QLabel(); self.spd_hint.setObjectName("muted"); f3.addRow("", self.spd_hint)
        for w in (mit, pos, spd):
            self.stack.addWidget(w)
        v.addWidget(self.stack)
        row = QHBoxLayout()
        self.btn_run = QPushButton("一键执行（切换→使能→测试）")
        self.btn_run.setObjectName("primary")
        self.btn_send = QPushButton("仅发送测试（需已 ARMED）")
        row.addWidget(self.btn_run); row.addWidget(self.btn_send); row.addStretch()
        v.addLayout(row)
        self.progress = QLabel(""); self.progress.setObjectName("muted")
        v.addWidget(self.progress)
        root.addWidget(test)

        summary = QGroupBox("最近一次测试摘要（TEST）")
        sv = QVBoxLayout(summary)
        self.summary = QLabel("—"); self.summary.setWordWrap(True)
        sv.addWidget(self.summary)
        root.addWidget(summary)
        root.addStretch()

        self.mode.currentIndexChanged.connect(self.stack.setCurrentIndex)
        self.btn_mode.clicked.connect(lambda: self._req(f"mode {self.mode.currentData()}"))
        self.btn_arm.clicked.connect(lambda: self._req("arm"))
        self.btn_stop.clicked.connect(lambda: self._req("stop"))
        self.btn_clear.clicked.connect(lambda: self._req("clear"))
        self.trace.toggled.connect(lambda on: self._req(f"trace {'on' if on else 'off'}"))
        self.tlm.currentIndexChanged.connect(lambda: self._req(f"tlm {self.tlm.currentData()}"))
        self.btn_send.clicked.connect(lambda: self._req(self._test_command()))
        self.btn_run.clicked.connect(self._run_chain)
        self.seq.progress.connect(lambda s: self.progress.setText(f"进行中：{s}"))
        self.seq.finished.connect(lambda ok, msg: self.progress.setText(("完成" if ok else "失败：") + ("" if ok else msg)))
        state.telemetry_changed.connect(self._on_tlm)
        state.reason_changed.connect(lambda r: self.reason.setText(f"原因：{r}"))
        self.link.test_summary.connect(self._on_test)
        for w in (self.mit_delta, self.mit_rpm, self.mit_kp, self.mit_kd, self.mit_ff, self.spd_rpm):
            w.valueChanged.connect(self._hints)
        self._hints()

    def _req(self, cmd: str) -> None:
        self.link.request(cmd, lambda a: self.progress.setText(a.message or ("OK" if a.ok else "失败")))

    def _test_command(self) -> str:
        m = self.mode.currentData()
        if m == "mit":
            return (f"mit {self.mit_delta.value():g} {self.mit_rpm.value():g} {self.mit_kp.value():g} "
                    f"{self.mit_kd.value():g} {self.mit_ff.value():g} {self.mit_ms.value()}")
        if m == "pos":
            return f"pos {self.pos_delta.value():g} {self.pos_field.value():g} {self.pos_ms.value()}"
        return f"speed {self.spd_rpm.value():g} {self.spd_ms.value()}"

    def _run_chain(self) -> None:
        st = self.state
        mode = self.mode.currentData()
        steps = []
        if st.stage == "FAULT":
            steps.append(Step("清除故障", "clear", lambda: st.stage == "IDLE"))
        if st.stage == "ARMED":
            steps.append(Step("停止", "stop", lambda: st.stage == "IDLE"))
        steps += [
            Step("切换模式", f"mode {mode}", lambda: st.stage == "IDLE" and st.selected_mode == mode),
            Step("使能", "arm", lambda: st.stage == "ARMED"),
            Step("测试", self._test_command()),
        ]
        self.link.request("status")  # refresh selected mode from STAT
        self.seq.run(steps)

    def _hints(self) -> None:
        ratio = self.state.ratio
        kp_a_deg = self.mit_kp.value() / 0.001115 * 3.14159265 / 180
        start = kp_a_deg * abs(self.mit_delta.value()) + abs(self.mit_ff.value())
        self.mit_hint.setText(
            f"输出端约 {self.mit_delta.value() / ratio:+.3f}°；Kp 约 {kp_a_deg:.3f} A/度，起步电流约 {start:.2f} A"
            + ("（超过 1.0 A 保护！）" if start > 1.0 else ""))
        self.spd_hint.setText(f"输出端约 {self.spd_rpm.value() / ratio:+.2f} rpm；低于约 300 rpm 时齿槽转矩造成明显转速波动")

    def _on_tlm(self, t: protocol.Telemetry) -> None:
        self.stage.setText(f"状态：{t.stage_name}　运行：{protocol.RUNS[t.run] if t.run < 3 else t.run}　模式：{self.state.selected_mode}")

    def _on_test(self, kv: protocol.KeyValueLine) -> None:
        v = kv.values
        if v.get("samples", "0") == "0":
            return
        self.summary.setText(
            f"模式 {kv.head[1] if len(kv.head) > 1 else ''}｜样本 {v.get('samples')}｜峰值转速 {v.get('peak_rpm')} rpm｜"
            f"峰值电流 {v.get('peak_A')} A｜最大位移 {v.get('peak_delta_deg')}° 转子｜"
            f"{'保护触发：' + v.get('reason', '') if v.get('trip') == '1' else '未触发保护'}")
