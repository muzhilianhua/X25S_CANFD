"""串口: raw line console with filters, history and log saving."""

from __future__ import annotations

import time
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QTextCursor
from PySide6.QtWidgets import (
    QCheckBox, QFileDialog, QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget,
)

from ..state import AppState

QUICK = ["help", "status", "info", "diag", "feedback", "param list", "stream on", "stream off"]


class ConsolePage(QWidget):
    def __init__(self, state: AppState) -> None:
        super().__init__()
        self.link = state.link
        self._history: list[str] = []
        self._hist_i = 0
        self._log: list[str] = []
        root = QVBoxLayout(self)
        filters = QHBoxLayout()
        self.hide_tlm = QCheckBox("隐藏 TLM 遥测")
        self.hide_tlm.setChecked(True)
        self.hide_trace = QCheckBox("隐藏 T 逐帧行")
        self.hide_trace.setChecked(True)
        self.stamp = QCheckBox("时间戳")
        self.stamp.setChecked(True)
        self.show_tx = QCheckBox("显示发送")
        self.show_tx.setChecked(True)
        save = QPushButton("保存日志")
        clear = QPushButton("清屏")
        for w in (self.hide_tlm, self.hide_trace, self.stamp, self.show_tx):
            filters.addWidget(w)
        filters.addStretch()
        filters.addWidget(save)
        filters.addWidget(clear)
        root.addLayout(filters)
        self.view = QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(5000)
        self.view.setStyleSheet("font-family: Menlo, Consolas, monospace; font-size: 12px;")
        root.addWidget(self.view)
        quick = QHBoxLayout()
        for cmd in QUICK:
            b = QPushButton(cmd)
            b.clicked.connect(lambda _=False, c=cmd: self.send(c))
            quick.addWidget(b)
        quick.addStretch()
        root.addLayout(quick)
        row = QHBoxLayout()
        self.input = QLineEdit()
        self.input.setPlaceholderText("输入命令，回车发送（↑↓ 历史）；'!' 为急停字符")
        send = QPushButton("发送")
        row.addWidget(QLabel(">"))
        row.addWidget(self.input)
        row.addWidget(send)
        root.addLayout(row)
        send.clicked.connect(lambda: self.send(self.input.text()))
        self.input.returnPressed.connect(lambda: self.send(self.input.text()))
        save.clicked.connect(self._save)
        clear.clicked.connect(self.view.clear)
        self.link.line_received.connect(self._rx)
        self.link.line_sent.connect(self._tx)

    def keyPressEvent(self, event) -> None:  # noqa: N802 (Qt API)
        if self.input.hasFocus() and event.key() in (Qt.Key_Up, Qt.Key_Down) and self._history:
            self._hist_i = max(0, min(len(self._history) - 1, self._hist_i + (-1 if event.key() == Qt.Key_Up else 1)))
            self.input.setText(self._history[self._hist_i])
            return
        super().keyPressEvent(event)

    def send(self, text: str) -> None:
        text = text.strip()
        if not text:
            return
        self._history.append(text)
        self._hist_i = len(self._history)
        self.input.clear()
        self.link.send_raw(text)

    def _append(self, text: str) -> None:
        stamp = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d} "
        line = (stamp if self.stamp.isChecked() else "") + text
        self._log.append(stamp + text)
        if len(self._log) > 200000:
            del self._log[:50000]
        self.view.appendPlainText(line)
        self.view.moveCursor(QTextCursor.End)

    def _rx(self, line: str) -> None:
        if self.hide_tlm.isChecked() and line.startswith("TLM,"):
            self._log.append(line)
            return
        if self.hide_trace.isChecked() and line.startswith("T,"):
            self._log.append(line)
            return
        self._append(line)

    def _tx(self, line: str) -> None:
        if line == "hb":
            return
        if self.show_tx.isChecked():
            self._append(f">> {line}")

    def _save(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "保存日志", time.strftime("x25s_%Y%m%d_%H%M%S.txt"), "Text (*.txt)")
        if path:
            Path(path).write_text("\n".join(self._log) + "\n", encoding="utf-8")
