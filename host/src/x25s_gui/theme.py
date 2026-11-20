"""Dark theme (user preference: dark first)."""

from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication

BG = "#1c1a18"
PANEL = "#24211e"
RAISED = "#2e2a26"
INK = "#ece6de"
MUTED = "#a59a8f"
RULE = "#3a3530"
ACCENT = "#e08a6c"
# Validated categorical series (dark surface): blue, orange, aqua, yellow.
SERIES = ["#3987e5", "#d95926", "#199e70", "#c98500"]
GOOD = "#0ca30c"
WARN = "#fab219"
CRITICAL = "#d03b3b"

STAGE_COLORS = {
    "IDLE": MUTED, "WAIT_STOP": WARN, "WAIT_SEED": WARN, "WAIT_RUN": WARN,
    "ARMED": GOOD, "STOPPING": WARN, "FAULT": CRITICAL,
}

STYLE = f"""
QWidget {{ background: {BG}; color: {INK}; font-size: 13px; }}
QTabWidget::pane {{ border: 1px solid {RULE}; top: -1px; }}
QTabBar::tab {{ background: {PANEL}; color: {MUTED}; padding: 7px 16px; border: 1px solid {RULE};
  border-bottom: none; margin-right: 2px; }}
QTabBar::tab:selected {{ background: {RAISED}; color: {INK}; }}
QGroupBox {{ border: 1px solid {RULE}; border-radius: 6px; margin-top: 14px; padding: 10px 8px 8px 8px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 10px; padding: 0 4px; color: {MUTED}; }}
QPushButton {{ background: {RAISED}; border: 1px solid {RULE}; border-radius: 5px; padding: 6px 12px; }}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:disabled {{ color: #6b625a; }}
QPushButton#estop {{ background: {CRITICAL}; color: white; font-weight: 700; font-size: 15px;
  border: none; padding: 8px 22px; }}
QPushButton#primary {{ background: #2a5c9a; border: none; }}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QPlainTextEdit, QTableWidget {{
  background: {PANEL}; border: 1px solid {RULE}; border-radius: 4px; padding: 3px; }}
QHeaderView::section {{ background: {RAISED}; color: {MUTED}; border: none; padding: 5px; }}
QTableWidget {{ gridline-color: {RULE}; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#chip {{ border-radius: 9px; padding: 3px 10px; font-weight: 600; }}
QSlider::groove:horizontal {{ height: 4px; background: {RULE}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: {ACCENT}; width: 14px; margin: -6px 0; border-radius: 7px; }}
QCheckBox {{ spacing: 6px; }}
"""


def apply(app: QApplication) -> None:
    app.setStyle("Fusion")
    pal = QPalette()
    for role, color in [
        (QPalette.Window, BG), (QPalette.WindowText, INK), (QPalette.Base, PANEL),
        (QPalette.AlternateBase, RAISED), (QPalette.Text, INK), (QPalette.Button, RAISED),
        (QPalette.ButtonText, INK), (QPalette.Highlight, "#2a5c9a"), (QPalette.HighlightedText, INK),
        (QPalette.ToolTipBase, RAISED), (QPalette.ToolTipText, INK), (QPalette.PlaceholderText, MUTED),
    ]:
        pal.setColor(role, QColor(color))
    app.setPalette(pal)
    app.setStyleSheet(STYLE)
