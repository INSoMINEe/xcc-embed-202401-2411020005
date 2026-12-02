"""一次性串口校时工具：修订协议先发0xFF，再等TIME,OK文本确认。"""
import argparse
import datetime as dt
import sys
import time

try:
    import serial
except ImportError:
    print("缺少pyserial，请运行：python -m pip install pyserial", file=sys.stderr)
    raise SystemExit(2)


def make_packet(now: dt.datetime) -> bytes:
    """按 年偏移、月、日、星期、时、分、秒 顺序生成原始字节。"""
    if not 2000 <= now.year <= 2099:
        raise ValueError("协议只支持2000—2099年")
    return bytes((now.year - 2000, now.month, now.day, now.isoweekday(),
                  now.hour, now.minute, now.second))


def main() -> int:
    parser = argparse.ArgumentParser(description="通过USART1发送可重同步的校时包")
    parser.add_argument("port", help="串口号，例如 COM3")
    parser.add_argument("--baud", type=int, default=115200, help="默认115200")
    args = parser.parse_args()

    now = dt.datetime.now()
    packet = make_packet(now)
    with serial.Serial(args.port, args.baud, timeout=2, write_timeout=2) as port:
        port.reset_input_buffer()
        port.write(b"\xff" + packet)  # 0xFF重置板端七字节组包边界，不加CR/LF
        port.flush()
        deadline = time.monotonic() + 3
        reply = bytearray()
        while time.monotonic() < deadline:
            reply.extend(port.read(64))
            if b"TIME,OK\n" in reply:
                break

    print(f"本机时间：{now:%Y-%m-%d %H:%M:%S} (星期{now.isoweekday()})")
    print("发送HEX：" + " ".join(f"{byte:02X}" for byte in b"\xff" + packet))
    print("板端文本：" + reply.decode("ascii", errors="replace").strip())
    if b"TIME,OK\n" not in reply:
        print("未收到TIME,OK；请检查串口、板端程序和日期合法性。", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
