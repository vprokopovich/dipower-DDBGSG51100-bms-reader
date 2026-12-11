#!/usr/bin/env python3
"""Опрос PACE BMS через USB–RS485 адаптер с ПК (замена PbmsTools для диагностики).

  python3 bms_probe.py ports                         список последовательных портов
  python3 bms_probe.py scan  --port /dev/ttyUSB0     найти протокол, адрес и скорость
  python3 bms_probe.py watch --port /dev/ttyUSB0 [--proto modbus --addr 1 --baud 9600]
                                                     опрашивать по кругу, считать ошибки
  python3 bms_probe.py listen --port /dev/ttyUSB0 --baud 9600
                                                     только слушать линию (есть ли шум)

Протоколы те же, что в прошивке (lib/PaceBms): Modbus RTU (fn 0x03) и PACE ASCII v2.5.
Нужен pyserial (sudo apt install python3-serial).
"""
import argparse
import sys
import time

import serial
from serial.tools import list_ports

BAUDS = [9600, 19200, 115200]


# ------------------------------------------------------------------ Modbus RTU
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def modbus_request(addr: int, start: int, count: int) -> bytes:
    body = bytes([addr, 0x03, start >> 8, start & 0xFF, count >> 8, count & 0xFF])
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def modbus_find(buf: bytes, addr: int, count: int):
    n = count * 2
    for i in range(len(buf) - (n + 5) + 1):
        if buf[i] == addr and buf[i + 1] == 0x03 and buf[i + 2] == n:
            frame = buf[i:i + 3 + n]
            c = crc16(frame)
            if buf[i + 3 + n] == (c & 0xFF) and buf[i + 4 + n] == (c >> 8):
                return [int.from_bytes(frame[3 + 2 * k:5 + 2 * k], "big") for k in range(count)]
    return None


def modbus_summary(regs):
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    return "ток %.2f А, %.2f В, SOC %d%%, SOH %d%%, остаток %.2f А·ч, полная %.2f А·ч" % (
        s16(regs[0]) * 0.01, regs[1] * 0.01, regs[2], regs[3], regs[4] * 0.01, regs[5] * 0.01)


# ------------------------------------------------------------------ PACE ASCII
def ascii_request(addr: int, cid2: int, info: str) -> bytes:
    ln = len(info)
    lsum = ((ln >> 8) & 0xF) + ((ln >> 4) & 0xF) + (ln & 0xF)
    lenf = (((~lsum + 1) & 0xF) << 12) | (ln & 0xFFF)
    body = "%02X%02X46%02X%04X%s" % (0x25, addr, cid2, lenf, info)
    chk = (~sum(body.encode()) + 1) & 0xFFFF
    return ("~%s%04X\r" % (body, chk)).encode()


def ascii_find(buf: bytes):
    """-> (rtn, info) для корректного кадра, иначе None."""
    s = buf.find(b"~")
    if s < 0:
        return None
    e = buf.find(b"\r", s)
    if e < 0 or e - s + 1 < 18:
        return None
    frame = buf[s:e + 1].decode("ascii", "replace")
    try:
        if int(frame[-5:-1], 16) != (~sum(frame[1:-5].encode()) + 1) & 0xFFFF:
            return None
        return int(frame[7:9], 16), frame[13:-5]
    except ValueError:
        return None


# ------------------------------------------------------------------ шина
def xfer(ser: serial.Serial, req: bytes, first_s=0.6, gap_s=0.08) -> bytes:
    ser.reset_input_buffer()
    ser.write(req)
    ser.flush()
    buf = b""
    start = last = time.monotonic()
    while True:
        try:
            chunk = ser.read(ser.in_waiting or 1)
        except serial.SerialException:  # FTDI иногда даёт «готов, но пусто» — пропускаем
            chunk = b""
            time.sleep(0.01)
        now = time.monotonic()
        if chunk:
            buf += chunk
            last = now
        elif not buf and now - start > first_s:
            break
        elif buf and now - last > gap_s:
            break
        if now - start > 2.5:
            break
    if buf.startswith(req):  # эхо собственной передачи
        buf = buf[len(req):]
    return buf


def hexs(b: bytes, n=48) -> str:
    return " ".join("%02X" % x for x in b[:n]) + (" ..." if len(b) > n else "")


def probe(ser, proto, addr):
    """-> (ok, текст, сырые байты)"""
    if proto == "modbus":
        raw = xfer(ser, modbus_request(addr, 0, 8))
        regs = modbus_find(raw, addr, 8)
        return (regs is not None), (modbus_summary(regs) if regs else ""), raw
    raw = xfer(ser, ascii_request(addr, 0x42, "%02X" % addr))
    res = ascii_find(raw)
    if res is None:
        return False, "", raw
    rtn, info = res
    return rtn == 0, ("ответ ASCII, RTN=0x%02X, INFO %d симв." % (rtn, len(info))), raw


def open_port(port, baud):
    return serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.02)


# ------------------------------------------------------------------ команды
def cmd_ports(_):
    for p in list_ports.comports():
        print("%-16s %s" % (p.device, p.description))


def cmd_scan(a):
    addrs = [a.addr] + [x for x in range(16) if x != a.addr]
    for baud in BAUDS:
        with open_port(a.port, baud) as ser:
            for addr in addrs:
                for proto in ("modbus", "ascii"):
                    ok, text, raw = probe(ser, proto, addr)
                    if ok:
                        print("НАЙДЕНА: протокол %s, адрес %d, %d бод — %s" % (proto, addr, baud, text))
                        return 0
                    if raw:
                        print("  %s адрес %d %d бод: %d байт мусора: %s" % (proto, addr, baud, len(raw), hexs(raw)))
                    time.sleep(0.03)
        print("%d бод: ответа нет" % baud)
    print("BMS не найдена")
    return 1


def cmd_watch(a):
    ok_n = err_n = 0
    with open_port(a.port, a.baud) as ser:
        while True:
            ok, text, raw = probe(ser, a.proto, a.addr)
            ts = time.strftime("%H:%M:%S")
            if ok:
                ok_n += 1
                print("%s OK   %s   [ok %d / ошибок %d]" % (ts, text, ok_n, err_n))
            else:
                err_n += 1
                what = ("%d байт: %s" % (len(raw), hexs(raw))) if raw else "нет ответа"
                print("%s FAIL %s   [ok %d / ошибок %d]" % (ts, what, ok_n, err_n))
            sys.stdout.flush()
            time.sleep(a.interval)


def cmd_listen(a):
    with open_port(a.port, a.baud) as ser:
        t0 = time.monotonic()
        total = 0
        while True:
            chunk = ser.read(256)
            if chunk:
                total += len(chunk)
                print("%8.3f  %3d байт  %s" % (time.monotonic() - t0, len(chunk), hexs(chunk, 32)))
                sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["ports", "scan", "watch", "listen"])
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--addr", type=int, default=1)
    ap.add_argument("--proto", choices=["modbus", "ascii"], default="modbus")
    ap.add_argument("--interval", type=float, default=2.0)
    a = ap.parse_args()
    if a.cmd != "ports" and not a.port:
        ap.error("укажите --port (список: ports)")
    try:
        return {"ports": cmd_ports, "scan": cmd_scan, "watch": cmd_watch, "listen": cmd_listen}[a.cmd](a) or 0
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
