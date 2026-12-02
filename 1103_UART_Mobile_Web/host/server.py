#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PC gateway for the STM32 serial telemetry experiment.

The PC owns the only serial connection. A background thread reads USART1 and
parses ENV / ERR / ACK / TIME text lines. The HTTP service (default 8765)
serves a mobile page and a cached JSON snapshot. GET /api/data never opens the
serial port and never triggers a new sample. POST /api/sync only queues a time
sync task and answers 202; success is decided later by the board's TIME,OK.

Usage:
    py -m pip install pyserial
    py server.py --list
    py server.py --port COM3 --http 8765

Same PC:      http://127.0.0.1:8765/
Phone (LAN):  http://<PC-LAN-IP>:8765/
"""

import argparse
import datetime as dt
import json
import os
import queue
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial，请先运行: py -m pip install pyserial", file=sys.stderr)
    raise SystemExit(1)

HERE = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(HERE, "web")

BAUDRATE = 115200
STALE_SECONDS = 7.0
HISTORY_LIMIT = 180
SYNC_DEADLINE = 3.0
PROBE_BYTE = 0xFF


def iso(t):
    return t.isoformat(timespec="milliseconds") if t else None


class TelemetryState:
    """Thread-safe cache shared by the serial reader, sync worker and HTTP."""

    def __init__(self, port, baud=BAUDRATE):
        self.baud = baud
        self.lock = threading.RLock()
        self.events = queue.Queue()          # parsed ACK/TIME lines for sync worker
        self.sync_request = threading.Event()
        self.serial_lock = threading.Lock()  # protects serial writes

        self.port = port
        self.connected = False
        self.latest = None                   # last VALID ENV sample
        self.sensor_status = {
            "state": "unknown", "code": None, "message": "等待首个采样", "since": iso(dt.datetime.now())
        }
        self.history = []                    # at most 180 valid samples, memory only
        self.ack = {"count": None, "received_at": None}
        self.last_seq = None
        self.counts = {"env": 0, "err": 0, "ack": 0, "time_ok": 0, "time_invalid": 0, "lines": 0}
        self.sync = {
            "status": "idle", "message": "尚未校时", "started_at": None,
            "finished_at": None, "packet": None
        }

    # ---------------- helpers ----------------
    def clear_sync_hint(self, reason):
        """Boot or sequence rollback clears the previous sync prompt."""
        with self.lock:
            if self.sync["status"] not in ("running", "queued"):
                self.sync["status"] = "idle"
                self.sync["message"] = reason
                self.sync["packet"] = None

    def handle_line(self, line, when):
        """Parse one LF-terminated line coming from USART1."""
        line = line.strip()
        if not line:
            return
        parts = line.split(",")
        with self.lock:
            self.counts["lines"] += 1

            if parts[0] == "ENV" and len(parts) == 5 and parts[4] == "OK":
                try:
                    seq = int(parts[1])
                    temp = float(parts[2])
                    hum = float(parts[3])
                except ValueError:
                    return
                if self.last_seq is not None and seq < self.last_seq:
                    self.clear_sync_hint("收到序号回退，已清除旧校时提示")
                self.last_seq = seq
                self.latest = {
                    "seq": seq, "temp": temp, "hum": hum,
                    "result": "OK", "received_at": iso(when),
                }
                self.sensor_status = {
                    "state": "ok", "code": None, "message": "采集正常", "since": iso(when)
                }
                self.history.append({"t": iso(when), "temp": temp, "hum": hum})
                if len(self.history) > HISTORY_LIMIT:
                    del self.history[:-HISTORY_LIMIT]
                self.counts["env"] += 1

            elif parts[0] == "ERR" and len(parts) == 3 and parts[1] == "DHT11":
                # Keep the last valid reading; only the status changes.
                try:
                    code = int(parts[2])
                except ValueError:
                    code = None
                self.sensor_status = {
                    "state": "error", "code": code,
                    "message": {1: "传感器超时", 2: "脉宽越界", 3: "校验失败"}.get(code, "采集失败"),
                    "since": iso(when),
                }
                self.counts["err"] += 1

            elif parts[0] == "ACK" and len(parts) == 2:
                try:
                    n = int(parts[1])
                except ValueError:
                    n = None
                self.ack = {"count": n, "received_at": iso(when)}
                self.counts["ack"] += 1
                self.events.put(("ACK", n, when))

            elif parts[0] == "TIME" and len(parts) == 2:
                ok = parts[1] == "OK"
                if ok:
                    self.counts["time_ok"] += 1
                    if self.sync["status"] in ("running", "queued"):
                        self.sync["status"] = "success"
                        self.sync["message"] = "开发板已确认校时 (TIME,OK)"
                        self.sync["finished_at"] = iso(when)
                else:
                    self.counts["time_invalid"] += 1
                self.events.put(("TIME", parts[1], when))

            elif parts[0] == "BOOT":
                self.clear_sync_hint("设备重启，已清除旧校时提示")

    def snapshot(self):
        """JSON-safe view. Staleness is computed here, never faked by the page."""
        now = dt.datetime.now()
        with self.lock:
            latest = dict(self.latest) if self.latest else None
            age = None
            stale = True
            if latest and latest.get("received_at"):
                recv = dt.datetime.fromisoformat(latest["received_at"])
                age = round((now - recv).total_seconds(), 2)
                stale = age > STALE_SECONDS
            return {
                "server_time": iso(now),
                "port": self.port,
                "connected": self.connected,
                "latest": latest,
                "age_seconds": age,
                "stale": stale,
                "stale_after_seconds": int(STALE_SECONDS),
                "sensor_status": dict(self.sensor_status),
                "history": list(self.history),
                "ack": dict(self.ack),
                "sync": dict(self.sync),
                "counts": dict(self.counts),
            }


class SerialReader(threading.Thread):
    """Owns serial reads. Reconnects the SAME port automatically."""

    def __init__(self, state):
        super().__init__(daemon=True)
        self.state = state
        self.ser = None
        self.running = True
        self.buffer = ""

    def stop(self):
        self.running = False

    def run(self):
        while self.running:
            if self.ser is None or not self.ser.is_open:
                try:
                    self.ser = serial.Serial(
                        self.state.port, self.state.baud, timeout=0.2, write_timeout=0.5
                    )
                    self.buffer = ""
                    with self.state.lock:
                        self.state.connected = True
                    print(f"[serial] 已连接 {self.state.port} @ {self.state.baud}")
                except Exception as exc:
                    with self.state.lock:
                        self.state.connected = False
                    print(f"[serial] 连接失败 {self.state.port}: {exc}; 2秒后重试")
                    time.sleep(2.0)
                    continue

            try:
                chunk = self.ser.read(256)
                if chunk:
                    text = chunk.decode("utf-8", errors="replace")
                    self.buffer += text
                    while "\n" in self.buffer:
                        line, self.buffer = self.buffer.split("\n", 1)
                        self.state.handle_line(line.rstrip("\r"), dt.datetime.now())
                else:
                    with self.state.lock:
                        # No bytes does not mean disconnected; keep is_open as truth.
                        pass
            except (serial.SerialException, OSError) as exc:
                print(f"[serial] 读错误: {exc}; 准备重连")
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                with self.state.lock:
                    self.state.connected = False
                time.sleep(2.0)
            except Exception as exc:
                print(f"[serial] 未预期错误: {exc}", file=sys.stderr)
                time.sleep(0.5)

    def write(self, data):
        """Sync worker writes through this method; reader owns the instance."""
        with self.state.serial_lock:
            if self.ser is None or not self.ser.is_open:
                raise RuntimeError("串口未连接")
            self.ser.write(data)


class SyncWorker(threading.Thread):
    """0xFF probe -> align boundary -> send real 7-byte packet -> wait TIME."""

    def __init__(self, state, reader):
        super().__init__(daemon=True)
        self.state = state
        self.reader = reader
        self.running = True

    def stop(self):
        self.running = False
        self.state.sync_request.set()

    def drain_events(self):
        while True:
            try:
                self.state.events.get_nowait()
            except queue.Empty:
                return

    def wait_time(self, timeout):
        """Return TIME payload ('OK'/'INVALID') or None within timeout."""
        end = time.monotonic() + timeout
        while True:
            remaining = end - time.monotonic()
            if remaining <= 0:
                return None
            try:
                kind, value, _ = self.state.events.get(timeout=remaining)
            except queue.Empty:
                return None
            if kind == "TIME":
                return value
            # ACK events simply pass while we wait.

    def run(self):
        while self.running:
            self.state.sync_request.wait()
            self.state.sync_request.clear()
            if not self.running:
                return
            self.do_sync()

    def do_sync(self):
        with self.state.lock:
            if self.sync_busy():
                return
            self.state.sync["status"] = "running"
            self.state.sync["message"] = "正在探测并恢复7字节边界"
            self.state.sync["started_at"] = iso(dt.datetime.now())
            self.state.sync["finished_at"] = None

        try:
            aligned = False
            self.drain_events()

            # 0xFF cannot be a legal field value. Each 0xFF advances the board's
            # 7-byte grouping by one; when TIME,INVALID arrives the group has
            # just closed, so the next byte starts at position 0.
            for i in range(7):
                self.reader.write(bytes([PROBE_BYTE]))
                result = self.wait_time(0.6)
                if result in ("OK", "INVALID"):
                    aligned = True
                    break
            if not aligned:
                raise TimeoutError("0xFF探测未收到完整分组结果，无法确认边界")

            with self.state.lock:
                self.state.sync["message"] = "边界已恢复，发送电脑本地日期时间"

            now = dt.datetime.now()
            packet = bytes([
                now.year % 100, now.month, now.day, now.isoweekday(),
                now.hour, now.minute, now.second,
            ])
            with self.state.lock:
                self.state.sync["packet"] = (
                    f"{now.year:04d}-{now.month:02d}-{now.day:02d} "
                    f"W{now.isoweekday()} {now.hour:02d}:{now.minute:02d}:{now.second:02d}"
                )

            self.reader.write(packet)
            result = self.wait_time(SYNC_DEADLINE)
            if result == "OK":
                msg, status = "开发板已确认校时 (TIME,OK)", "success"
            elif result == "INVALID":
                msg, status = "开发板拒绝该日期时间 (TIME,INVALID)", "failed"
            else:
                msg, status = "3秒内未收到TIME确认", "timeout"
        except Exception as exc:
            msg, status = f"校时失败: {exc}", "failed"

        with self.state.lock:
            self.state.sync["status"] = status
            self.state.sync["message"] = msg
            self.state.sync["finished_at"] = iso(dt.datetime.now())

    def sync_busy(self):
        # Called with state.lock held. "queued" is set by POST and must proceed;
        # only an already-running transaction blocks a new one.
        return self.state.sync["status"] == "running"


class Handler(BaseHTTPRequestHandler):
    server_version = "EnvTelemetryGateway/1.0"

    def log_message(self, fmt, *args):
        sys.stderr.write("[http] " + (fmt % args) + "\n")

    def send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = url_path(self.path)
        if path in ("/", "/index.html"):
            self.send_file(os.path.join(WEB_DIR, "index.html"))
        elif path == "/api/data":
            self.send_json(self.server.state.snapshot())
        else:
            self.send_json({"error": "not found"}, 404)

    def do_POST(self):
        path = url_path(self.path)
        if path == "/api/sync":
            state = self.server.state
            with state.lock:
                if state.sync["status"] in ("running", "queued"):
                    self.send_json({"status": "queued", "message": "已有校时任务在执行"}, 202)
                    return
                state.sync["status"] = "queued"
                state.sync["message"] = "校时任务已排队，等待开发板TIME确认"
                state.sync["started_at"] = None
                state.sync["finished_at"] = None
            state.sync_request.set()
            # 202 ONLY means queued. Never report success here.
            self.send_json({
                "status": "queued",
                "message": "校时任务已排队，等待开发板TIME确认；请轮询 /api/data 查看结果",
            }, 202)
        else:
            self.send_json({"error": "not found"}, 404)

    def send_file(self, path):
        try:
            with open(path, "rb") as f:
                body = f.read()
        except OSError:
            self.send_json({"error": "index.html missing"}, 500)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def url_path(raw):
    return raw.split("?", 1)[0].rstrip("/") or "/"


def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("223.5.5.5", 80))       # does not send any data
        return s.getsockname()[0]
    except Exception:
        return "未检测到局域网IP"
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description="STM32 serial telemetry -> HTTP gateway")
    ap.add_argument("--list", action="store_true", help="列出可用串口后退出")
    ap.add_argument("--port", help="串口名，例如 COM3")
    ap.add_argument("--http", type=int, default=8765, help="HTTP端口，默认8765")
    ap.add_argument("--bind", default="0.0.0.0", help="监听地址，默认0.0.0.0")
    ap.add_argument("--baud", type=int, default=BAUDRATE, help="波特率，默认115200")
    args = ap.parse_args()

    if args.list:
        print("可用串口:")
        ports = list(list_ports.comports())
        if not ports:
            print("  (未发现串口；请检查USB线是否连接开发板)")
        for p in ports:
            print(f"  {p.device}  {p.description}")
        return

    if not args.port:
        ap.error("请指定 --port COMx（可先用 --list 查看）")

    state = TelemetryState(args.port, args.baud)
    reader = SerialReader(state)
    worker = SyncWorker(state, reader)
    reader.start()
    worker.start()

    httpd = ThreadingHTTPServer((args.bind, args.http), Handler)
    httpd.state = state
    print(f"[http] 本机访问: http://127.0.0.1:{args.http}/")
    print(f"[http] 手机访问: http://{lan_ip()}:{args.http}/  (需同一局域网/热点)")
    print("[http] GET /api/data 读取缓存; POST /api/sync 排队校时(202)")
    print("按 Ctrl+C 退出")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n正在退出...")
    finally:
        reader.stop()
        worker.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
