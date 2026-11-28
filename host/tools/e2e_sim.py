"""End-to-end check against the pty simulator (real firmware + motor model).

Starts tools/sim/x25s-sim, drives the GUI headlessly through every page and the
three control examples, saves screenshots, and verifies the heartbeat trip.

    QT_QPA_PLATFORM=offscreen uv run python tools/e2e_sim.py --out /tmp/shots
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from x25s_gui import theme
from x25s_gui.app import MainWindow

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "tools" / "sim" / "x25s-sim"


def start_sim() -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([str(SIM)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    assert line.startswith("SIM_PORT "), line
    return proc, line.split()[1]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sim, port = start_sim()
    app = QApplication(sys.argv)
    theme.apply(app)
    win = MainWindow(port)
    win.resize(1480, 900)
    win.show()
    results: dict[str, object] = {}
    st = win.state

    def shot(name: str) -> None:
        win.grab().save(str(out / f"{name}.png"))

    def out_deg() -> float:
        return st.latest.output_deg(st.ratio) if st.latest else float("nan")

    steps: list[tuple[float, callable]] = []

    def at(t: float, fn) -> None:
        steps.append((t, fn))

    at(1.5, lambda: (results.__setitem__("params_loaded", len(st.params)), win.tabs.setCurrentIndex(0)))
    at(2.0, lambda: shot("1_params"))
    # Commands page: one-click MIT 5 deg rotor test.
    at(2.2, lambda: win.tabs.setCurrentIndex(1))
    at(2.4, lambda: win.commands.btn_run.click())
    at(5.0, lambda: (results.__setitem__("cmd_test_summary", win.commands.summary.text()), shot("2_commands")))
    # Servo: start, goal 10 deg output, sweep.
    at(5.5, lambda: (win.tabs.setCurrentIndex(2), win.apps.tabs.setCurrentIndex(0), win.apps.servo.btn_start.click()))
    at(7.5, lambda: win.apps.servo.goal.setValue(10))
    at(10.5, lambda: (results.__setitem__("servo_out_deg", round(out_deg(), 3)), shot("3_servo")))
    at(10.8, lambda: win.apps.servo.btn_stop.click())
    # Torque: 0.25 N*m with default 30 deg window.
    at(11.5, lambda: (win.apps.tabs.setCurrentIndex(1), win.apps.torque.btn_start.click()))
    at(13.5, lambda: win.apps.torque.tau.setValue(0.25))
    at(15.5, lambda: (results.__setitem__("torque_out_deg", round(out_deg(), 3)), shot("4_torque")))
    at(15.8, lambda: win.apps.torque.tau.setValue(0))
    at(16.2, lambda: win.apps.torque.btn_stop.click())
    # Admittance: a simulated hand pushes 0.4 N*m on the output, then lets go.
    def push(nm: float) -> None:
        sim.stdin.write(f"push {nm}\n")
        sim.stdin.flush()

    at(17.0, lambda: (win.apps.tabs.setCurrentIndex(2), win.apps.admit.btn_start.click()))
    peak = {"v": 0.0}

    def track() -> None:
        if st.latest and st.latest.live and st.latest.app_name == "admit":
            peak["v"] = max(peak["v"], abs(out_deg()))

    tracker = QTimer()
    tracker.timeout.connect(track)
    tracker.start(50)
    at(20.0, lambda: push(0.4))
    at(24.0, lambda: (results.__setitem__("admit_pushed_out_deg", round(out_deg(), 3)), push(0)))
    at(29.0, lambda: (results.__setitem__("admit_released_out_deg", round(out_deg(), 3)),
                      results.__setitem__("admit_peak_out_deg", round(peak["v"], 3)),
                      results.__setitem__("admit_live", bool(st.latest and st.latest.live)), shot("5_admit")))
    # Heartbeat loss: drop the link mid-run, reconnect, read the trip reason.
    at(29.5, lambda: win.link.close("e2e: simulated USB loss"))
    at(31.0, lambda: win.toggle())
    at(32.5, lambda: (results.__setitem__("after_loss_stage", st.stage),
                      results.__setitem__("after_loss_reason", st.reason)))
    at(32.8, lambda: (win.tabs.setCurrentIndex(3), shot("6_console")))
    at(33.2, lambda: app.quit())
    t0 = time.monotonic()
    for t, fn in steps:
        QTimer.singleShot(int(t * 1000), fn)
    app.exec()
    sim.terminate()
    results["elapsed_s"] = round(time.monotonic() - t0, 1)
    for k, v in results.items():
        print(f"{k}: {v}")
    pushed = float(results.get("admit_pushed_out_deg", 0))
    ok = (results.get("params_loaded", 0) == 51 and 9.5 < float(results.get("servo_out_deg", 0)) < 10.5
          and float(results.get("torque_out_deg", 0)) > 1 and pushed > 2
          and abs(float(results.get("admit_released_out_deg", 99))) < 0.5 * pushed
          and results.get("admit_live") is True
          and results.get("after_loss_reason") == "host heartbeat lost")
    print("E2E", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    sys.exit(main())
