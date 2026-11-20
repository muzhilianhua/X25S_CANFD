"""Live plot panel: position, speed, current, torque (one axis per chart)."""

from __future__ import annotations

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from .. import theme
from ..state import HISTORY_S, AppState

# (title, unit, [(ring key, legend name, color, dashed)])
CHARTS = [
    ("输出端位置", "deg", [("out", "实测", theme.SERIES[0], False), ("target", "目标", theme.SERIES[1], True)]),
    ("转子转速", "rpm", [("rpm", "实测", theme.SERIES[0], False), ("target_rpm", "目标", theme.SERIES[1], True)]),
    ("电流", "A", [("current", "实测", theme.SERIES[0], False), ("predicted", "MIT 模型预测", theme.SERIES[1], True)]),
    ("输出端力矩", "N·m", [("tau", "估算/指令", theme.SERIES[2], False)]),
]


class PlotPanel(QWidget):
    def __init__(self, state: AppState) -> None:
        super().__init__()
        self.state = state
        pg.setConfigOptions(antialias=True, background=theme.BG, foreground=theme.MUTED)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        bar = QHBoxLayout()
        title = QLabel("实时曲线（最近 15 s）")
        title.setObjectName("muted")
        self.pause = QCheckBox("暂停")
        clear = QPushButton("清空")
        clear.clicked.connect(state.ring.clear)
        self.readout = QLabel("")
        self.readout.setObjectName("muted")
        bar.addWidget(title)
        bar.addStretch()
        bar.addWidget(self.readout)
        bar.addWidget(self.pause)
        bar.addWidget(clear)
        layout.addLayout(bar)
        self.view = pg.GraphicsLayoutWidget()
        layout.addWidget(self.view)
        self.curves: list[tuple[str, pg.PlotDataItem]] = []
        first = None
        for row, (name, unit, series) in enumerate(CHARTS):
            plot = self.view.addPlot(row=row, col=0)
            plot.getAxis("left").setLabel(f"{name} ({unit})")
            plot.getAxis("left").enableAutoSIPrefix(False)
            plot.showGrid(x=True, y=True, alpha=0.15)
            plot.setMouseEnabled(x=False, y=True)
            if len(series) > 1:
                plot.addLegend(offset=(6, 4), labelTextColor=theme.INK)
            if first is None:
                first = plot
            else:
                plot.setXLink(first)
            if row < len(CHARTS) - 1:
                plot.getAxis("bottom").setStyle(showValues=False)
            else:
                plot.setLabel("bottom", "时间 (s)")
            for key, legend, color, dashed in series:
                pen = pg.mkPen(color, width=2, style=pg.QtCore.Qt.DashLine if dashed else pg.QtCore.Qt.SolidLine)
                self.curves.append((key, plot.plot([], [], pen=pen, name=legend, connect="finite")))
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()

    def refresh(self) -> None:
        if self.pause.isChecked():
            return
        ring = self.state.ring
        if ring.i == 0:
            for _, c in self.curves:
                c.setData([], [])
            return
        for key, curve in self.curves:
            t, y = ring.view(key)
            mask = t >= (t[-1] - HISTORY_S)
            curve.setData(t[mask], y[mask], connect="finite")
        t = self.state.latest
        if t is not None:
            self.readout.setText(
                f"输出 {t.output_deg(self.state.ratio):+.2f}°  转速 {t.rpm:+.0f} rpm  "
                f"电流 {t.current:+.3f} A  丢帧 {self.state.lost + t.drops}"
            )

    @staticmethod
    def finite(a: np.ndarray) -> np.ndarray:
        return a[np.isfinite(a)]
