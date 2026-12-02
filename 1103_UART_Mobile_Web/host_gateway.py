"""STM32 DHT11 Web Gateway.

运行：python host_gateway.py COM3
网页： http://电脑IPv4:8765   （手机与电脑连接同一热点）
本程序只打开串口一次；HTTP请求只读取内存缓存，绝不触发重新采样。
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Deque, Optional

try:
    import serial
except ImportError as exc:
    raise SystemExit("缺少pyserial：python -m pip install pyserial") from exc


MAX_HISTORY = 180
STALE_AFTER_SECONDS = 7.0


def make_time_packet(now: dt.datetime) -> bytes:
    """生成下行帧。0xFF探测字节由调用方放在这7字节之前。"""
    if not 2000 <= now.year <= 2099:
        raise ValueError("设备只接受2000—2099年")
    return bytes((now.year - 2000, now.month, now.day, now.isoweekday(),
                  now.hour, now.minute, now.second))


class DownlinkFramer:
    """校时接收侧的等价组帧模型，用于可复现的1—6字节错位测试。"""
    def __init__(self) -> None:
        self.pending = bytearray()

    def feed(self, byte: int) -> Optional[bytes]:
        if byte == 0xFF:
            self.pending.clear()
            return None
        self.pending.append(byte)
        if len(self.pending) == 7:
            frame = bytes(self.pending)
            self.pending.clear()
            return frame
        return None


class Gateway:
    def __init__(self, port: str, baud: int) -> None:
        self.port, self.baud = port, baud
        self.lock = threading.RLock()
        self.serial_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.serial: Optional[serial.Serial] = None
        self.connected = False
        self.history: Deque[dict] = deque(maxlen=MAX_HISTORY)
        self.latest: Optional[dict] = None
        self.last_valid_monotonic: Optional[float] = None
        self.last_error: Optional[str] = None
        self.last_ack: Optional[str] = None
        self.time_sync = {"state": "idle", "message": "尚未请求校时", "requested_at": None}
        self.request_number = 0

    @staticmethod
    def now_text() -> str:
        return dt.datetime.now().astimezone().isoformat(timespec="seconds")

    def start(self) -> threading.Thread:
        worker = threading.Thread(target=self._serial_worker, name="serial-reader", daemon=True)
        worker.start()
        return worker

    def _set_connected(self, value: bool, detail: Optional[str] = None) -> None:
        with self.lock:
            self.connected = value
            if detail:
                self.last_error = detail

    def _serial_worker(self) -> None:
        buffer = bytearray()
        while not self.stop_event.is_set():
            try:
                with serial.Serial(self.port, self.baud, timeout=0.25, write_timeout=1) as link:
                    with self.serial_lock:
                        self.serial = link
                    self._set_connected(True)
                    buffer.clear()
                    while not self.stop_event.is_set():
                        data = link.read(128)
                        if not data:
                            continue
                        buffer.extend(data)
                        while b"\n" in buffer:
                            raw, _, buffer = buffer.partition(b"\n")
                            self.parse_line(raw.decode("ascii", errors="replace").strip())
                        if len(buffer) > 256:  # 非协议噪声不能无限占内存
                            buffer.clear()
            except (serial.SerialException, OSError) as exc:
                self._set_connected(False, f"串口断开：{exc}")
                with self.serial_lock:
                    self.serial = None
                self.stop_event.wait(1.0)  # 同名端口自动重连；端口改名后重启并指定新COM号
        self._set_connected(False)

    def parse_line(self, line: str) -> bool:
        """完整解析板端ENV、ERR、ACK、TIME四类文本消息。"""
        fields = line.split(",")
        when, mono = self.now_text(), time.monotonic()
        try:
            if len(fields) == 5 and fields[0] == "ENV" and fields[4] == "OK":
                sample = {"seq": int(fields[1]), "temperature": float(fields[2]),
                          "humidity": float(fields[3]), "received_at": when}
                with self.lock:
                    self.latest = sample
                    self.history.append(sample.copy())
                    self.last_valid_monotonic = mono
                    self.last_error = None
                return True
            if len(fields) >= 2 and fields[0] == "ERR":
                with self.lock:
                    self.last_error = fields[1]  # 不改last_valid，不把失败伪装成新样本
                return True
            if len(fields) >= 2 and fields[0] == "ACK":
                with self.lock:
                    self.last_ack = ",".join(fields[1:])
                return True
            if len(fields) >= 2 and fields[0] == "TIME":
                with self.lock:
                    if fields[1] == "OK":
                        self.time_sync = {"state": "success", "message": "已收到开发板 TIME,OK 确认",
                                          "requested_at": self.time_sync["requested_at"]}
                    else:
                        self.time_sync = {"state": "rejected", "message": "开发板拒绝日期时间",
                                          "requested_at": self.time_sync["requested_at"]}
                return True
        except (ValueError, IndexError):
            pass
        with self.lock:
            self.last_error = f"协议错误：{line[:80]}"
        return False

    def request_time(self) -> tuple[bool, dict]:
        frame = b"\xff" + make_time_packet(dt.datetime.now())
        # 必须先置为queued：若TIME,OK极快返回，读线程不会把已确认结果再覆盖掉。
        with self.lock:
            self.request_number += 1
            self.time_sync = {"state": "queued", "message": "已写入串口，等待开发板TIME确认",
                              "requested_at": self.now_text(), "id": self.request_number}
            queued = self.time_sync.copy()
        with self.serial_lock:
            link = self.serial
            if link is None or not link.is_open:
                with self.lock:
                    self.time_sync = {"state": "unavailable", "message": "串口未连接，未排队校时",
                                      "requested_at": queued["requested_at"]}
                return False, {"error": "串口未连接，未排队校时"}
            try:
                link.write(frame)
                link.flush()
            except (serial.SerialException, OSError) as exc:
                with self.lock:
                    self.time_sync = {"state": "failed", "message": f"写串口失败：{exc}",
                                      "requested_at": queued["requested_at"]}
                return False, {"error": f"写串口失败：{exc}"}
        return True, queued

    def snapshot(self) -> dict:
        with self.lock:
            sync = self.time_sync.copy()
            if sync["state"] == "queued" and sync.get("requested_at"):
                requested = dt.datetime.fromisoformat(sync["requested_at"])
                if (dt.datetime.now().astimezone() - requested).total_seconds() > 5:
                    sync["state"] = "timeout"
                    sync["message"] = "未收到TIME确认（HTTP 202不是成功）"
                    self.time_sync = sync
            age = None if self.last_valid_monotonic is None else round(time.monotonic() - self.last_valid_monotonic, 1)
            if not self.connected:
                state = "DISCONNECTED"
            elif self.last_valid_monotonic is None:
                state = "WAITING"
            elif age is not None and age > STALE_AFTER_SECONDS:
                state = "STALE"
            elif self.last_error:
                state = "SENSOR_ERROR"
            else:
                state = "NORMAL"
            return {"state": state, "connected": self.connected, "age_seconds": age,
                    "latest": None if self.latest is None else self.latest.copy(),
                    "history": list(self.history), "last_error": self.last_error,
                    "last_ack": self.last_ack, "time_sync": sync,
                    "limits": {"history": MAX_HISTORY, "stale_after_seconds": STALE_AFTER_SECONDS}}


PAGE = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>ENV / STATION</title><style>
:root{color-scheme:dark;--ink:#080d0b;--line:#1d2b26;--muted:#76877e;--mint:#8eb8a2;--sky:#7f9fb3}*{box-sizing:border-box}body{margin:0;background:radial-gradient(circle at 88% 4%,#29393d 0,#131e1c 34%,var(--ink) 68%);color:#d5ded6;font-family:ui-monospace,SFMono-Regular,Consolas,"Microsoft YaHei",sans-serif}main{max-width:620px;margin:auto;padding:30px 32px 26px}.top{display:flex;justify-content:space-between;letter-spacing:.22em;font-size:14px;font-weight:700}.top b{color:#cfd9d0}.top span{color:#788880;font-size:12px}.eyebrow{margin:62px 0 18px;color:var(--mint);letter-spacing:.2em;font-size:13px}.hero h1{font:700 35px system-ui,"Microsoft YaHei",sans-serif;margin:0 0 15px;color:#dce4dc}.hero p{color:#86968e;margin:0;font:16px system-ui,"Microsoft YaHei",sans-serif}.live{margin:42px 0 70px;color:#91a198;font-size:14px}.dot{display:inline-block;width:9px;height:9px;background:var(--mint);border-radius:50%;margin-right:10px;box-shadow:0 0 14px rgba(142,184,162,.7)}.metric{border-top:1px solid var(--line);padding:37px 0 34px}.metric-head,.trend-head{display:flex;justify-content:space-between;color:#9aa9a0;font:16px system-ui,"Microsoft YaHei",sans-serif}.code{color:#66786f;font-size:12px;letter-spacing:.2em}.metric-body{display:grid;grid-template-columns:1.2fr .8fr;align-items:end;margin-top:30px}.number{font-size:clamp(66px,19vw,108px);line-height:.82;letter-spacing:-.08em}.temp{color:var(--mint)}.humi{color:var(--sky)}.unit{font-size:28px;color:#8fa097;letter-spacing:0}.range{color:#6f8278;letter-spacing:.08em;font-size:13px;margin-top:20px}.spark{width:100%;height:82px}.trend-panel{border-top:1px solid var(--line);padding:37px 0 34px}.legend{display:flex;gap:22px;margin:28px 0 15px;color:#899990;font-size:13px}.legend i{display:inline-block;width:16px;border-top:2px solid;margin:0 7px 4px 0}.legend .a{border-color:var(--mint)}.legend .b{border-color:var(--sky)}#trendplot{width:100%;height:260px}.stats{border-top:1px solid var(--line);display:grid;grid-template-columns:1fr 1fr;gap:26px;padding:27px 0;color:#82938a;font-size:13px}.stats strong{display:block;color:#d2dcd3;font-size:15px;font-weight:500;margin-top:11px}.good{color:var(--mint)!important}.bad{color:#c97b6b!important}.cal{width:100%;padding:19px;background:#111c18;color:#bfd4c7;border:1px solid #445c51;border-radius:7px;font:17px system-ui,"Microsoft YaHei",sans-serif;cursor:pointer}.cal:hover{background:#16241f}.cal:disabled{opacity:.5;cursor:default}.sync{text-align:center;color:#788a81;font-size:13px;min-height:22px}.foot{text-align:center;color:#4a5b53;letter-spacing:.16em;font-size:11px;margin-top:30px}@media(max-width:420px){main{padding:26px 28px}.hero h1{font-size:30px}.metric-body{grid-template-columns:1.35fr .65fr}.number{font-size:74px}.unit{font-size:24px}}</style>
<main><header class="top"><b>ENV <span style="color:var(--mint)">/</span> STATION</b><span>STM32 · DHT11</span></header><section class="hero"><div class="eyebrow">LOCAL ENVIRONMENT TELEMETRY</div><h1>感知此刻的环境</h1><p>温度与湿度，来自开发板的实时测量。</p></section><div class="live"><i class="dot"></i>实时连接 · 每秒刷新</div>
<section class="metric"><div class="metric-head"><span>环境温度</span><span class="code">TEMPERATURE</span></div><div class="metric-body"><div><div class="number temp"><span id="t">--</span><span class="unit">°C</span></div><div class="range" id="trange">MIN -- / MAX --</div></div><canvas class="spark" id="tspark" width="180" height="82"></canvas></div></section>
<section class="metric"><div class="metric-head"><span>相对湿度</span><span class="code">HUMIDITY</span></div><div class="metric-body"><div><div class="number humi"><span id="h">--</span><span class="unit">%RH</span></div><div class="range" id="hrange">MIN -- / MAX --</div></div><canvas class="spark" id="hspark" width="180" height="82"></canvas></div></section>
<section class="trend-panel"><div class="trend-head"><b>环境趋势</b><span class="code">180 SAMPLES</span></div><div class="legend"><span><i class="a"></i>温度 °C</span><span><i class="b"></i>湿度 %RH</span></div><canvas id="trendplot" width="556" height="260"></canvas></section>
<section class="stats"><div>电脑收到数据的时间<strong id="when">--</strong></div><div>采集序号<strong id="seq">--</strong></div><div>传感器状态<strong id="state">WAITING</strong></div><div>数据时效<strong id="age">--</strong></div></section><button class="cal" id="sync" onclick="syncTime()">使用上位机时间校准开发板</button><p class="sync" id="syncmsg">点击后等待开发板 TIME,OK 确认</p><footer class="foot">SERIAL TO WEB · LOCAL NETWORK · 115200 BPS</footer></main>
<script>const $=id=>document.getElementById(id),C={t:"#8eb8a2",h:"#7f9fb3"};function vals(a,k){return a.map(x=>x[k])}function mm(v){return v.length?[Math.min(...v),Math.max(...v)]:[0,1]}function line(c,v,col,grid){let x=c.getContext("2d"),w=c.width,h=c.height;x.clearRect(0,0,w,h);if(grid){x.strokeStyle="#1a2824";x.setLineDash([3,5]);for(let y=h*.2;y<h;y+=h*.28){x.beginPath();x.moveTo(0,y);x.lineTo(w,y);x.stroke()}x.setLineDash([])}if(v.length<2)return;let q=mm(v),a=q[0],b=q[1],d=Math.max(b-a,.1);x.strokeStyle=col;x.lineWidth=2.2;x.beginPath();v.forEach((n,i)=>{let px=i*w/(v.length-1),py=h-12-(n-a)/d*(h-24);i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()}function label(id,v){let q=mm(v);$(id).textContent=v.length?"MIN "+q[0].toFixed(1)+" / MAX "+q[1].toFixed(1):"MIN -- / MAX --"}function render(d){let s=d.latest,a=d.history,t=vals(a,"temperature"),h=vals(a,"humidity"),ok=d.state==="NORMAL";$("t").textContent=s?s.temperature.toFixed(1):"--";$("h").textContent=s?s.humidity.toFixed(1):"--";label("trange",t);label("hrange",h);line($("tspark"),t,C.t);line($("hspark"),h,C.h);let tc=$("trendplot"),ctx=tc.getContext("2d");ctx.clearRect(0,0,tc.width,tc.height);line(tc,t,C.t,true);if(h.length>1){let q=mm(h),a=q[0],b=q[1],dlt=Math.max(b-a,.1),w=tc.width,hh=tc.height;ctx.strokeStyle=C.h;ctx.lineWidth=2.2;ctx.beginPath();h.forEach((n,i)=>{let px=i*w/(h.length-1),py=hh-12-(n-a)/dlt*(hh-24);i?ctx.lineTo(px,py):ctx.moveTo(px,py)});ctx.stroke()}$("when").textContent=s?s.received_at:"--";$("seq").textContent=s?s.seq:"--";$("age").textContent=d.age_seconds==null?"无有效样本":d.age_seconds+" 秒前";$("state").textContent=d.last_error?"异常："+d.last_error:(ok?"采集正常":d.state);$("state").className=ok?"good":"bad";$("syncmsg").textContent=d.time_sync.message;$("sync").disabled=d.time_sync.state==="queued"}async function poll(){try{render(await(await fetch("/api/state",{cache:"no-store"})).json())}catch(e){$("state").textContent="服务不可用";$("state").className="bad"}}async function syncTime(){let r=await fetch("/api/time",{method:"POST"}),d=await r.json();$("syncmsg").textContent=d.message||d.error||"请求失败";poll()}poll();setInterval(poll,1000);</script>'''


def make_handler(gateway: Gateway, data_only: bool = False):
    class Handler(BaseHTTPRequestHandler):
        def _json(self, code: int, data: dict) -> None:
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(code); self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store")
            self.end_headers(); self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path == "/api/state": self._json(200, gateway.snapshot()); return
            if self.path == "/api/health": self._json(200, {"ok": True}); return
            if not data_only and self.path in ("/", "/index.html"):
                body = PAGE.encode("utf-8"); self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body); return
            self._json(404, {"error": "not found"})

        def do_POST(self) -> None:
            if self.path != "/api/time": self._json(404, {"error": "not found"}); return
            ok, response = gateway.request_time()
            self._json(HTTPStatus.ACCEPTED if ok else HTTPStatus.SERVICE_UNAVAILABLE, response)

        def log_message(self, fmt: str, *args: object) -> None:
            print(f"HTTP {self.address_string()} - {fmt % args}")
    return Handler


def self_test() -> int:
    g = Gateway("TEST", 115200)
    assert g.parse_line("ENV,7,25.00,60.00,OK")
    assert g.parse_line("ERR,DHT_TIMEOUT,7") and g.last_error == "DHT_TIMEOUT"
    assert g.parse_line("ACK,SYNC") and g.last_ack == "SYNC"
    assert g.parse_line("TIME,OK") and g.time_sync["state"] == "success"
    packet = bytes((26, 12, 1, 2, 8, 30, 0))
    for offset in range(1, 7):
        f = DownlinkFramer()
        for _ in range(offset): f.feed(0)  # 0x00是合法年份2000，不能当同步标记
        result = None
        for b in b"\xff" + packet: result = f.feed(b) or result
        assert result == packet, f"错位{offset}字节后未恢复边界"
    print("SELF-TEST PASS: ENV/ERR/ACK/TIME解析和1—6字节错位+0xFF重同步均通过。")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32 DHT11 串口到网页网关")
    parser.add_argument("port", nargs="?", help="板载USB串口桥COM号，例如COM3")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--http-port", type=int, default=8765, help="手机网页与主API端口")
    parser.add_argument("--api-port", type=int, default=8766, help="可选只读JSON API端口；0为关闭")
    parser.add_argument("--self-test", action="store_true", help="不接硬件，运行确定性协议测试")
    args = parser.parse_args()
    if args.self_test: return self_test()
    if not args.port: parser.error("需要串口号，例如：python host_gateway.py COM3")
    gateway = Gateway(args.port, args.baud); gateway.start()
    servers = [ThreadingHTTPServer(("0.0.0.0", args.http_port), make_handler(gateway))]
    if args.api_port: servers.append(ThreadingHTTPServer(("0.0.0.0", args.api_port), make_handler(gateway, True)))
    workers = [threading.Thread(target=s.serve_forever, daemon=True) for s in servers]
    for worker in workers: worker.start()
    print(f"主网页/HTTP API: http://0.0.0.0:{args.http_port}  串口: {args.port}@{args.baud}")
    if args.api_port: print(f"可选JSON-only API: http://0.0.0.0:{args.api_port}/api/state")
    print("按 Ctrl+C 结束；请允许Windows防火墙中的专用网络访问。")
    try:
        while True: time.sleep(0.5)
    except KeyboardInterrupt:
        for server in servers: server.shutdown()
        gateway.stop_event.set()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
