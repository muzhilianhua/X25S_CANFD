"""Main window: connection bar, four pages, live plots."""

from __future__ import annotations

import argparse
import sys

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QSplitter,
    QTabWidget, QVBoxLayout, QWidget,
)
from serial.tools import list_ports

from . import protocol, theme
from .link import SerialLink
from .pages.apps import AppsPage
from .pages.commands import CommandsPage
from .pages.console import ConsolePage
from .pages.params import ParamsPage
from .pages.plots import PlotPanel
from .state import AppState


class MainWindow(QMainWindow):
    def __init__(self, port: str | None = None) -> None:
        super().__init__()
        self.setWindowTitle("X25S CAN FD 调试上位机")
        self.resize(1480, 900)
        self.link = SerialLink()
        self.state = AppState(self.link)

        central = QWidget()
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        bar = QHBoxLayout()
        self.ports = QComboBox()
        self.ports.setEditable(True)
        self.ports.setMinimumWidth(260)
        refresh = QPushButton("刷新")
        self.lines_low = QCheckBox("打开时拉低 DTR/RTS")
        self.lines_low.setToolTip("默认与常用串口工具一致（不改动）。拉低在本板上会复位 ESP32-S3，仅用于排查。")
        self.btn_connect = QPushButton("连接")
        self.btn_connect.setObjectName("primary")
        self.chip = QLabel("未连接")
        self.chip.setObjectName("chip")
        self.reason = QLabel("")
        self.reason.setObjectName("muted")
        self.btn_clear = QPushButton("清除故障")
        self.btn_estop = QPushButton("急停  (Esc)")
        self.btn_estop.setObjectName("estop")
        bar.addWidget(QLabel("串口"))
        bar.addWidget(self.ports)
        bar.addWidget(refresh)
        bar.addWidget(self.lines_low)
        bar.addWidget(self.btn_connect)
        bar.addSpacing(16)
        bar.addWidget(self.chip)
        bar.addWidget(self.reason, 1)
        bar.addWidget(self.btn_clear)
        bar.addWidget(self.btn_estop)
        root.addLayout(bar)

        self.tabs = QTabWidget()
        self.params = ParamsPage(self.state)
        self.commands = CommandsPage(self.state)
        self.apps = AppsPage(self.state)
        self.console = ConsolePage(self.state)
        self.tabs.addTab(self.params, "参数读写")
        self.tabs.addTab(self.commands, "命令发送")
        self.tabs.addTab(self.apps, "控制样例")
        self.tabs.addTab(self.console, "串口")
        self.plots = PlotPanel(self.state)
        split = QSplitter(Qt.Horizontal)
        split.addWidget(self.tabs)
        split.addWidget(self.plots)
        split.setSizes([820, 660])
        root.addWidget(split, 1)
        self.setCentralWidget(central)

        refresh.clicked.connect(self.refresh_ports)
        self.btn_connect.clicked.connect(self.toggle)
        self.btn_estop.clicked.connect(self.link.estop)
        self.btn_clear.clicked.connect(lambda: self.link.request("clear"))
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self.link.estop)
        self.link.connected.connect(self._on_connected)
        self.link.disconnected.connect(self._on_disconnected)
        self.state.telemetry_changed.connect(self._on_tlm)
        self.state.reason_changed.connect(lambda r: self.reason.setText("" if r == "none" else f"原因：{r}"))
        self._stale = QTimer(self)
        self._stale.setInterval(500)
        self._stale.timeout.connect(self._check_stale)
        self._last_seq = -1
        self.refresh_ports()
        if port:
            self.ports.setCurrentText(port)
            QTimer.singleShot(0, self.toggle)

    def refresh_ports(self) -> None:
        current = self.ports.currentText()
        self.ports.clear()
        # macOS lists both /dev/cu.* and /dev/tty.*; the cu (call-out) node is the one to use.
        for p in sorted(list_ports.comports(), key=lambda p: (not p.device.startswith("/dev/cu."), p.device)):
            if "Bluetooth" in p.device:
                continue
            self.ports.addItem(p.device, p.device)
        if current:
            self.ports.setCurrentText(current)

    def toggle(self) -> None:
        if self.link.is_open:
            self.link.close()
            return
        port = self.ports.currentText().strip()
        holders = self.link.other_holders(port)
        if holders and QMessageBox.question(
            self, "串口被占用",
            f"{port} 正被其他程序打开：\n" + "\n".join(holders)
            + "\n\n多个程序同时读同一串口会互相抢数据（表现为无遥测、命令无响应）。"
              "建议先关闭这些程序。仍要连接吗？连接后本程序会独占该串口。") != QMessageBox.Yes:
            return
        try:
            self.link.open(port, lines_low=self.lines_low.isChecked())
        except Exception as exc:  # serial errors vary by platform
            QMessageBox.warning(self, "连接失败", f"{port}\n{exc}")

    def _on_connected(self, port: str) -> None:
        self.btn_connect.setText("断开")
        self._set_chip("已连接", theme.MUTED)
        for cmd in ("stream off", "tlm 100", "info", "status", "param list"):
            self.link.request(cmd)
        self._stale.start()

    def _on_disconnected(self, reason: str) -> None:
        self.btn_connect.setText("连接")
        self._set_chip("未连接", theme.MUTED)
        self.reason.setText(reason)
        self._stale.stop()
        if reason not in ("已断开",):
            QMessageBox.warning(self, "串口已断开", reason)

    def _set_chip(self, text: str, color: str) -> None:
        self.chip.setText(text)
        self.chip.setStyleSheet(f"background: {color}; color: #111;")

    def _on_tlm(self, t: protocol.Telemetry) -> None:
        label = t.stage_name + (f" · {t.app_name}" if t.live else "")
        self._set_chip(label, theme.STAGE_COLORS.get(t.stage_name, theme.MUTED))

    def _check_stale(self) -> None:
        t = self.state.latest
        seq = t.seq if t else -1
        if seq == self._last_seq:
            self._set_chip("无遥测", theme.WARN)
            if self.link.rx_lines == 0:
                self.reason.setText("串口没有收到任何数据：确认端口正确、其他串口工具已关闭、开发板已上电且运行本固件")
            else:
                self.reason.setText("收到数据但没有 TLM 遥测：固件可能不是带上位机协议的新版本（串口页可看到原始输出）")
        self._last_seq = seq

    def closeEvent(self, event) -> None:  # noqa: N802 (Qt API)
        t = self.state.latest
        if self.link.is_open and t and t.stage_name == "ARMED":
            self.link.request("stop")
        self.link.close()
        super().closeEvent(event)


def main() -> None:
    parser = argparse.ArgumentParser(description="X25S CAN FD bench host GUI")
    parser.add_argument("--port", help="serial port to open on start (e.g. /dev/cu.usbmodem*, or the simulator pty)")
    args = parser.parse_args()
    app = QApplication(sys.argv)
    theme.apply(app)
    win = MainWindow(args.port)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
