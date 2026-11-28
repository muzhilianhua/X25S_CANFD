"""Serial link diagnostic: which port answers, and does writing work?

Opens each USB serial port with the GUI's settings, listens passively, then sends
only read-only queries ("#d1 info", "#d2 status"). Never sends motion commands.

    uv run python tools/serial_diag.py            # all USB serial ports
    uv run python tools/serial_diag.py --port /dev/cu.usbmodem11101
"""

from __future__ import annotations

import argparse
import subprocess
import time

import serial
from serial.tools import list_ports


def holders(device: str) -> str:
    try:
        out = subprocess.run(["lsof", device], capture_output=True, text=True, timeout=5).stdout.strip()
        return out or "无"
    except (OSError, subprocess.SubprocessError):
        return "lsof 不可用"


def probe(device: str, listen_s: float, lines_low: bool) -> None:
    print(f"\n=== {device}  ({'DTR/RTS 拉低' if lines_low else 'DTR/RTS 默认'})")
    print(f"占用进程: {holders(device)}")
    port = serial.Serial()
    port.port = device
    port.baudrate = 115200
    port.timeout = 0.05
    port.write_timeout = 0.5
    if lines_low:
        port.dtr = False
        port.rts = False
    try:
        port.open()
    except serial.SerialException as exc:
        print(f"打开失败: {exc}")
        return
    try:
        t0 = time.monotonic()
        passive = b""
        while time.monotonic() - t0 < listen_s:
            passive += port.read(4096)
        print(f"被动接收 {listen_s:.1f} s: {len(passive)} 字节"
              + ("（打开时芯片被复位）" if b"rst:" in passive else ""))
        if passive:
            print("  开头: " + passive[:300].decode("utf-8", "replace").replace("\n", "\\n"))
        for cmd in ("#d1 info", "#d2 status"):
            try:
                n = port.write((cmd + "\n").encode())
                port.flush()
                print(f"发送 '{cmd}': 写入 {n} 字节")
            except (serial.SerialException, OSError) as exc:
                print(f"发送 '{cmd}' 失败（{type(exc).__name__}）: {exc}")
        t0 = time.monotonic()
        reply = b""
        while time.monotonic() - t0 < 1.5:
            reply += port.read(4096)
        lines = reply.decode("utf-8", "replace").splitlines()
        print(f"发送后 1.5 s 收到 {len(reply)} 字节，{len(lines)} 行")
        for line in lines:
            if line.startswith(("ACK", "INFO", "STAT", "ERR", "PARAMS", "CMD")):
                print("  " + line[:200])
        if any(l.startswith("ACK,d1") for l in lines):
            print("结论: 此端口运行带上位机协议的新固件，GUI 应选择此端口")
        elif any("ERR unknown command" in l or l.startswith("STAT") for l in lines):
            print("结论: 固件有响应但不认识上位机协议，需烧录新固件")
        elif not reply and not passive:
            print("结论: 此端口无任何输出（不是固件的 Serial 端口，或板子未运行）")
    finally:
        port.close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--listen", type=float, default=2.5)
    args = ap.parse_args()
    ports = [args.port] if args.port else [p.device for p in list_ports.comports() if "usbmodem" in p.device or "usbserial" in p.device]
    for p in list_ports.comports():
        if p.device in ports:
            print(f"{p.device}: {p.description} ({p.hwid})")
    for device in ports:
        for lines_low in (False, True):
            probe(device, args.listen, lines_low)
            time.sleep(1.0)


if __name__ == "__main__":
    main()
