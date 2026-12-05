"""参数读写: ESP32 runtime parameters (NVS) and read-only motor info."""

from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QBrush, QColor
from PySide6.QtWidgets import (
    QFileDialog, QFormLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPushButton,
    QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from .. import protocol, theme
from ..state import AppState

GROUPS = {"lim": "保护限幅", "live": "连续控制", "mot": "电机模型", "comp": "摩擦/齿槽补偿",
          "servo": "位置伺服", "torque": "力矩控制", "admit": "导纳控制"}
LABELS = {
    "lim.cmd_rpm": "目标转速上限（转子）", "lim.fb_rpm": "反馈转速保护阈值", "lim.fb_a": "反馈电流保护阈值",
    "lim.ff_a": "前馈电流上限", "lim.kp": "Kp 上限", "lim.kd": "Kd 上限",
    "lim.target_deg": "目标相对使能起点范围（转子）", "lim.travel_deg": "行程保护（转子）",
    "lim.test_ms": "单次测试最长时间", "lim.session_ms": "单次使能有效期", "lim.spd_ramp": "速度测试加速度（转子，0=阶跃）",
    "live.max_ms": "样例单次最长运行时间", "live.host_ms": "上位机心跳超时", "live.step_deg": "每周期目标最大变化（转子）",
    "live.period_ms": "样例目标发送周期",
    "mot.ratio": "减速比", "mot.kt": "扭矩常数（转子）", "mot.eff": "减速器效率（力矩换算）",
    "comp.fric_c": "库仑摩擦电流", "comp.fric_b": "粘滞摩擦（每千转）", "comp.fric_gain": "摩擦补偿增益",
    "comp.fric_v0": "摩擦 tanh 过渡转速", "comp.cog_gain": "齿槽补偿增益",
    "comp.cog9_a": "齿槽 9 次幅值", "comp.cog9_ph": "齿槽 9 次相位", "comp.cog10_a": "齿槽 10 次幅值",
    "comp.cog10_ph": "齿槽 10 次相位", "comp.cog19_a": "齿槽 19 次幅值", "comp.cog19_ph": "齿槽 19 次相位",
    "comp.fade_rpm": "齿槽补偿淡出转速", "comp.lat_ms": "齿槽补偿角度预估延迟",
    "servo.kp": "伺服 Kp", "servo.kd": "伺服 Kd", "servo.vmax": "最大速度（输出）", "servo.acc": "加速度（输出）",
    "servo.comp": "叠加摩擦/齿槽补偿", "torque.kd": "阻尼 Kd", "torque.vmax_rpm": "转速保护（转子）",
    "torque.window": "位置窗口（输出）", "torque.comp": "叠加摩擦/齿槽补偿",
    "admit.m": "虚拟惯量 M（输出）", "admit.b": "虚拟阻尼 B", "admit.k": "虚拟刚度 K", "admit.dead": "外力矩死区",
    "admit.lpf_hz": "外力矩低通", "admit.kp": "内环 Kp", "admit.kd": "内环 Kd", "admit.range": "运动范围（输出）",
    "admit.maxerr": "跟踪误差保护（输出）", "admit.comp": "叠加摩擦/齿槽补偿",
    "admit.vmax_rpm": "虚拟速度上限（转子）",
}
INFO_FIELDS = [("fw", "固件"), ("motor", "电机"), ("family", "协议型号"), ("node", "节点"), ("osc", "晶振 MHz"),
               ("params", "参数来源"), ("type", "电机型号码"), ("cal", "编码器校准状态"), ("mode", "电机当前模式")]
COLS = ["分组", "参数", "说明", "当前值", "范围", "默认", "单位"]


class ParamsPage(QWidget):
    def __init__(self, state: AppState) -> None:
        super().__init__()
        self.state = state
        self.link = state.link
        self._rows: dict[str, int] = {}
        self._loading = False
        root = QVBoxLayout(self)

        info = QGroupBox("电机与固件信息（只读）")
        form = QFormLayout(info)
        self.info_labels = {}
        for key, label in INFO_FIELDS:
            lab = QLabel("—")
            self.info_labels[key] = lab
            form.addRow(label, lab)
        root.addWidget(info)

        bar = QHBoxLayout()
        self.btn_read = QPushButton("读取全部")
        self.btn_write = QPushButton("写入修改项")
        self.btn_write.setObjectName("primary")
        self.btn_save = QPushButton("保存到 Flash")
        self.btn_reset = QPushButton("恢复默认")
        self.btn_export = QPushButton("导出 JSON")
        self.btn_import = QPushButton("导入 JSON")
        for b in (self.btn_read, self.btn_write, self.btn_save, self.btn_reset, self.btn_export, self.btn_import):
            bar.addWidget(b)
        bar.addStretch()
        self.note = QLabel("修改参数需电机处于 IDLE/FAULT；数值不能超过固件硬上限。")
        self.note.setObjectName("muted")
        root.addLayout(bar)
        root.addWidget(self.note)

        self.table = QTableWidget(0, len(COLS))
        self.table.setHorizontalHeaderLabels(COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.table.itemChanged.connect(self._mark_dirty)
        root.addWidget(self.table)

        self.btn_read.clicked.connect(self.read_all)
        self.btn_write.clicked.connect(self.write_dirty)
        self.btn_save.clicked.connect(lambda: self._simple("param save"))
        self.btn_reset.clicked.connect(self._reset)
        self.btn_export.clicked.connect(self._export)
        self.btn_import.clicked.connect(self._import)
        state.params_changed.connect(self._fill)
        state.info_changed.connect(self._show_info)

    def read_all(self) -> None:
        self.link.request("info")
        self.link.request("param list", lambda a: None if a.ok else self.note.setText(f"读取失败: {a.message}"))

    def _show_info(self, kv: protocol.KeyValueLine) -> None:
        for key, lab in self.info_labels.items():
            v = kv.values.get(key, "—")
            if key == "type":
                v = {"1": "1（30 mm）", "2": "2（25 mm）", "3": "3（20 mm）", "4": "4（16 mm）"}.get(v, v)
            if key == "cal":
                v = {"0": "0 空闲（厂家确认出厂已校准）", "1": "1 校准中", "2": "2 完成", "3": "3 错误"}.get(v, v)
            if key == "mode":
                v = {"0": "MIT", "1": "速度", "2": "位置"}.get(v, v)
            lab.setText(v)

    def _fill(self) -> None:
        self._loading = True
        params = sorted(self.state.params.values(), key=lambda p: p.index)
        self.table.setRowCount(len(params))
        self._rows.clear()
        for row, p in enumerate(params):
            self._rows[p.name] = row
            cells = [GROUPS.get(p.name.split(".")[0], ""), p.name, LABELS.get(p.name, ""), p.format(),
                     f"{p.minimum:g} … {p.maximum:g}", f"{p.default:g}", p.unit]
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                if col != 3:
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                if col in (0, 4, 5, 6):
                    item.setForeground(QBrush(QColor(theme.MUTED)))
                self.table.setItem(row, col, item)
        self._loading = False
        self.note.setText(f"共 {len(params)} 项，来源：{self.state.param_source or '—'}")

    def _mark_dirty(self, item: QTableWidgetItem) -> None:
        if self._loading or item.column() != 3:
            return
        item.setForeground(QBrush(QColor(theme.ACCENT)))

    def _dirty(self) -> list[tuple[str, str]]:
        out = []
        for name, row in self._rows.items():
            text = self.table.item(row, 3).text().strip()
            p = self.state.params[name]
            try:
                if float(text) != p.value:
                    out.append((name, text))
            except ValueError:
                out.append((name, text))
        return out

    def write_dirty(self) -> None:
        changes = self._dirty()
        if not changes:
            self.note.setText("没有修改项")
            return
        results: list[str] = []

        def send(i: int) -> None:
            if i == len(changes):
                self.note.setText("；".join(results))
                self.read_all()
                return
            name, value = changes[i]

            def done(ack: protocol.Ack, name=name) -> None:
                results.append(f"{name}: {'成功' if ack.ok else ack.message}")
                send(i + 1)

            self.link.request(f"param set {name} {value}", done)

        send(0)

    def _simple(self, cmd: str) -> None:
        self.link.request(cmd, lambda a: self.note.setText(a.message or ("成功" if a.ok else "失败")))

    def _reset(self) -> None:
        if QMessageBox.question(self, "恢复默认", "恢复全部默认值？（仅改内存，需再点“保存到 Flash”才持久化）") == QMessageBox.Yes:
            self.link.request("param reset", lambda a: (self.note.setText(a.message), self.read_all()))

    def _export(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "导出参数", "x25s_params.json", "JSON (*.json)")
        if path:
            data = {n: p.value for n, p in self.state.params.items()}
            Path(path).write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
            self.note.setText(f"已导出 {len(data)} 项到 {path}")

    def _import(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "导入参数", "", "JSON (*.json)")
        if not path:
            return
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        for name, value in data.items():
            if name in self._rows:
                self.table.item(self._rows[name], 3).setText(str(value))
        self.note.setText("已载入到表格，点击“写入修改项”下发")
