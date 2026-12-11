#!/usr/bin/env python3
"""Сниффер RS485 для исследования инвертора (или любого устройства) через USB–RS485 адаптер.

  python3 rs485_sniff.py ports
  python3 rs485_sniff.py scan   --port /dev/ttyUSB0 [--dwell 8]
        пассивно: послушать линию на каждой скорости, оценить, где «осмысленные» кадры
  python3 rs485_sniff.py listen --port /dev/ttyUSB0 --baud 9600 [--out cap.jsonl]
        пассивно: разбирать кадры на лету (Modbus RTU, Pylontech/PACE ASCII, Voltronic)
  python3 rs485_sniff.py probe  --port /dev/ttyUSB0
        АКТИВНО, только чтение: Modbus fn 03/04, Voltronic Q-запросы — на случай, если
        инвертор на этом порту ведомый и сам молчит. Команд записи скрипт не шлёт.
  python3 rs485_sniff.py analyze cap.jsonl
        разобрать сохранённую запись (её можно снять на одной машине, разбирать на другой)

Запись — JSON Lines: {"t": секунды, "baud": скорость, "hex": "…"} на каждую пачку байт,
отделённую паузой на линии. Нужен pyserial (pip3 install pyserial).
"""
import argparse
import json
import sys
import time
from collections import Counter

SCAN_BAUDS = [9600, 2400, 19200, 4800, 38400, 57600, 115200, 1200]


# ======================================================================= контрольные суммы
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def crc16_xmodem(data: bytes) -> int:
    """CRC Voltronic/Axpert: XMODEM (poly 0x1021, init 0)."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def voltronic_crc_bytes(data: bytes) -> bytes:
    c = crc16_xmodem(data)
    hi, lo = c >> 8, c & 0xFF
    # Voltronic обходит служебные символы ( \r \n, увеличивая байт на 1
    hi = hi + 1 if hi in (0x0A, 0x0D, 0x28) else hi
    lo = lo + 1 if lo in (0x0A, 0x0D, 0x28) else lo
    return bytes([hi, lo])


def hexs(b: bytes, n=64) -> str:
    return " ".join("%02X" % x for x in b[:n]) + (" …(+%d)" % (len(b) - n) if len(b) > n else "")


def printable(b: bytes) -> str:
    return "".join(chr(x) if 32 <= x < 127 else "." for x in b)


# ======================================================================= Modbus RTU
MB_FN = {1: "read coils", 2: "read discrete", 3: "read holding", 4: "read input",
         5: "write coil", 6: "write reg", 15: "write coils", 16: "write regs", 0x17: "r/w regs",
         0x2B: "device id"}


def modbus_frames(buf: bytes):
    """Найти в пачке все кадры Modbus с верной CRC. -> список (offset, bytes)."""
    out, i = [], 0
    while i <= len(buf) - 4:
        found = None
        if (buf[i + 1] & 0x7F) not in MB_FN or not 1 <= buf[i] <= 247:
            i += 1
            continue
        # кандидаты длины по виду кадра, затем перебор (для неизвестных функций)
        fn = buf[i + 1] & 0x7F if i + 1 < len(buf) else 0
        lens = [8]
        if i + 2 < len(buf):
            lens.append(5 + buf[i + 2])        # ответ на чтение
        if fn in (15, 16) and i + 6 < len(buf):
            lens.append(9 + buf[i + 6])        # запрос записи нескольких
        lens.append(5)                         # исключение
        if len(buf) <= 512:  # полный перебор только для коротких пачек (медленно и ложные CRC)
            lens += [n for n in range(4, min(len(buf) - i, 40) + 1) if n not in lens]
        for n in lens:
            if 4 <= n <= len(buf) - i:
                f = buf[i:i + n]
                if 1 <= f[0] <= 247 and crc16_modbus(f[:-2]) == f[-2] | (f[-1] << 8):
                    found = f
                    break
        if found:
            out.append((i, found))
            i += len(found)
        else:
            i += 1
    return out


class ModbusTracker:
    """Помнит последний запрос чтения, чтобы приписать регистрам номера в ответе."""

    def __init__(self):
        self.last_req = {}  # (addr, fn) -> (start, count)
        self.regmap = {}    # (addr, fn, reg) -> последнее значение

    def describe(self, f: bytes) -> str:
        addr, fn = f[0], f[1]
        if fn & 0x80:
            return "Modbus адр %d fn 0x%02X ИСКЛЮЧЕНИЕ код %d" % (addr, fn & 0x7F, f[2])
        name = MB_FN.get(fn, "fn 0x%02X" % fn)
        if fn in (3, 4) and len(f) == 8:
            start, cnt = int.from_bytes(f[2:4], "big"), int.from_bytes(f[4:6], "big")
            self.last_req[(addr, fn)] = (start, cnt)
            return "Modbus ЗАПРОС адр %d %s рег %d (0x%04X) ×%d" % (addr, name, start, start, cnt)
        if fn in (1, 2, 3, 4) and len(f) == 5 + f[2]:
            data = f[3:-2]
            if fn in (1, 2):
                return "Modbus ОТВЕТ адр %d %s: %s" % (addr, name, hexs(data))
            regs = [int.from_bytes(data[k:k + 2], "big") for k in range(0, len(data) - 1, 2)]
            start = None
            req = self.last_req.get((addr, fn))
            if req and req[1] == len(regs):
                start = req[0]
                for k, v in enumerate(regs):
                    self.regmap[(addr, fn, start + k)] = v
            head = "Modbus ОТВЕТ адр %d %s, %d рег" % (addr, name, len(regs))
            if start is not None:
                head += " с %d" % start
            txt = printable(data)
            body = " ".join(str(v) for v in regs[:40]) + (" …" if len(regs) > 40 else "")
            extra = ("\n            ascii: %s" % txt) if sum(c.isalnum() for c in txt) > len(txt) * 0.6 else ""
            return head + ": " + body + extra
        if fn in (5, 6) and len(f) == 8:
            return "Modbus ЗАПИСЬ адр %d %s рег %d = %d" % (
                addr, name, int.from_bytes(f[2:4], "big"), int.from_bytes(f[4:6], "big"))
        if fn in (15, 16):
            start, cnt = int.from_bytes(f[2:4], "big"), int.from_bytes(f[4:6], "big")
            return "Modbus ЗАПИСЬ адр %d %s рег %d ×%d%s" % (
                addr, name, start, cnt, (": " + hexs(f[7:-2])) if len(f) > 8 else " (подтверждение)")
        return "Modbus адр %d %s: %s" % (addr, name, hexs(f[2:-2]))


# ======================================================================= Pylontech / PACE ASCII
ASCII_CID2 = {0x42: "аналоговые", 0x44: "тревоги", 0x45: "управление", 0x47: "системные парам.",
              0x4F: "версия протокола", 0x50: "адрес", 0x51: "производитель", 0x60: "сист. инфо",
              0x61: "сист. аналог", 0x62: "сист. тревоги", 0x63: "заряд/разряд упр.",
              0x92: "заряд/разряд инфо", 0x93: "серийный №", 0x96: "версия ПО"}


def ascii_frames(buf: bytes):
    out, i = [], 0
    while True:
        s = buf.find(b"~", i)
        if s < 0:
            return out
        e = buf.find(b"\r", s)
        if e < 0:
            return out
        f = buf[s:e + 1]
        if len(f) >= 18 and all(c in b"0123456789ABCDEF" for c in f[1:-1]):
            out.append((s, f))
        i = s + 1 if len(f) < 18 or f.find(b"~", 1) > 0 else e + 1


def ascii_describe(f: bytes) -> str:
    s = f.decode("ascii", "replace")
    if len(s) < 18:
        return "ASCII ~…\\r коротко: %r" % s
    try:
        ok = int(s[-5:-1], 16) == (~sum(s[1:-5].encode()) + 1) & 0xFFFF
        ver, adr, cid1, cid2 = (int(s[k:k + 2], 16) for k in (1, 3, 5, 7))
        ln = int(s[9:13], 16) & 0xFFF
    except ValueError:
        return "ASCII ~…\\r не разбирается: %r" % s[:80]
    info = s[13:-5]
    kind = {0x20: "Pylontech", 0x25: "PACE"}.get(ver, "ver 0x%02X" % ver)
    if cid2 in ASCII_CID2 or cid2 >= 0x40:
        what = "ЗАПРОС %s" % ASCII_CID2.get(cid2, "CID2 0x%02X" % cid2)
    else:
        what = "ОТВЕТ RTN=0x%02X" % cid2
    return "%s ASCII %s адр %d CID1 0x%02X, INFO %d симв.%s%s" % (
        kind, what, adr, cid1, ln, "" if ok else " [ПЛОХАЯ сумма]",
        (": " + info[:120]) if info else "")


# ======================================================================= Voltronic / Axpert
def voltronic_frames(buf: bytes):
    """Q-запросы (QPIGS…) и ответы "(…" с CRC XMODEM перед \\r."""
    out = []
    for part in buf.split(b"\r")[:-1]:
        if len(part) < 3:
            continue
        body, crc = part[:-2], part[-2:]
        crc_ok = voltronic_crc_bytes(body) == crc
        if part.startswith(b"(") or (part[:1].isalpha() and part[:1].isupper()):
            # без CRC тоже бывает (некоторые клоны), поэтому берём и печатный вариант
            if crc_ok or all(32 <= c < 127 for c in part):
                out.append((buf.find(part), part, crc_ok))
    return out


def voltronic_describe(part: bytes, crc_ok: bool) -> str:
    body = part[:-2] if crc_ok else part
    kind = "ОТВЕТ" if body.startswith(b"(") else "ЗАПРОС"
    return "Voltronic %s %s%s" % (kind, body.decode("ascii", "replace"), "" if crc_ok else " [без CRC]")


# ======================================================================= разбор пачки
def decode_chunk(buf: bytes, mb: ModbusTracker):
    """-> (список строк описания, метка типа для статистики)"""
    lines, kinds = [], []
    for _, f in modbus_frames(buf):
        lines.append(mb.describe(f))
        kinds.append("modbus")
    if not lines:
        for _, f in ascii_frames(buf):
            lines.append(ascii_describe(f))
            kinds.append("ascii")
    if not lines:
        for _, p, ok in voltronic_frames(buf):
            lines.append(voltronic_describe(p, ok))
            kinds.append("voltronic" if ok else "text")
    if not lines:
        return ["? %d байт: %s  |%s|" % (len(buf), hexs(buf, 48), printable(buf[:48]))], "unknown"
    return lines, kinds[0]


def chunk_score(buf: bytes) -> int:
    """Сколько байт пачки укладываются в осмысленные кадры (для автоподбора скорости)."""
    n = sum(len(f) for _, f in modbus_frames(buf))
    n += sum(len(f) for _, f in ascii_frames(buf))
    n += sum(len(p) for _, p, ok in voltronic_frames(buf) if ok)
    return n


# ======================================================================= последовательный порт
def need_serial():
    try:
        import serial  # noqa: F401
        return serial
    except ImportError:
        sys.exit("нужен pyserial: pip3 install pyserial")


def open_port(port, baud, timeout):
    serial = need_serial()
    return serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=timeout)


def read_chunks(ser, until=None):
    """Генератор пачек байт, разделённых паузой на линии (паузу задаёт timeout порта)."""
    buf, t_first = b"", 0.0
    while until is None or time.monotonic() < until:
        try:
            data = ser.read(4096)
        except Exception:  # FTDI на Linux иногда «готов, но пусто»
            data = b""
            time.sleep(0.01)
        if data:
            if not buf:
                t_first = time.time()
            buf += data
            continue
        if buf:
            yield t_first, buf
            buf = b""
    if buf:
        yield t_first, buf


def gap_for(baud, gap_ms):
    if gap_ms:
        return gap_ms / 1000.0
    return max(0.015, 3.5 * 11 / baud * 2)  # с запасом на задержку USB-адаптера


# ======================================================================= команды
def cmd_ports(_):
    from serial.tools import list_ports
    need_serial()
    for p in list_ports.comports():
        print("%-24s %s" % (p.device, p.description))


def cmd_scan(a):
    print("Пассивно слушаю по %g с на каждой скорости (линию не трогаю)…" % a.dwell)
    results = []
    for baud in SCAN_BAUDS:
        with open_port(a.port, baud, gap_for(baud, a.gap)) as ser:
            ser.reset_input_buffer()
            total = good = chunks = 0
            sample = b""
            for _, buf in read_chunks(ser, time.monotonic() + a.dwell):
                total += len(buf)
                chunks += 1
                good += chunk_score(buf)
                if len(sample) < 48:
                    sample += buf
        pct = 100.0 * good / total if total else 0
        results.append((good, baud, total, chunks, pct))
        print("  %6d бод: %5d байт, %3d пачек, в кадрах %5.1f%%  %s" % (
            baud, total, chunks, pct, hexs(sample, 24) if total else "тишина"))
        sys.stdout.flush()
    best = max(results)
    if best[0] > 0:
        print("\nПохоже на %d бод — дальше: listen --baud %d" % (best[1], best[1]))
    elif any(r[2] for r in results):
        print("\nДанные есть, но ни одна скорость не дала верных кадров: протокол незнакомый "
              "или A/B перепутаны. Пишите listen --out и смотрите сырые байты.")
    else:
        print("\nНа линии тишина: вероятно, инвертор тут ведомый и ждёт запросов (попробуйте probe), "
              "либо A/B/контакты не те.")
    return 0


def cmd_listen(a):
    mb = ModbusTracker()
    stats = Counter()
    out = open(a.out, "a") if a.out else None
    t0 = time.time()
    print("Слушаю %s @ %d (пауза-разделитель %.0f мс). Ctrl+C — стоп." % (
        a.port, a.baud, gap_for(a.baud, a.gap) * 1000))
    try:
        with open_port(a.port, a.baud, gap_for(a.baud, a.gap)) as ser:
            ser.reset_input_buffer()
            for t, buf in read_chunks(ser):
                if out:
                    out.write(json.dumps({"t": round(t, 4), "baud": a.baud, "hex": buf.hex()}) + "\n")
                    out.flush()
                lines, kind = decode_chunk(buf, mb)
                stats[kind] += 1
                if a.raw:
                    print("%9.3f  raw %s" % (t - t0, hexs(buf, 96)))
                for ln in lines:
                    print("%9.3f  %s" % (t - t0, ln))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
        print("\nИтого пачек:", dict(stats))
        dump_regmap(mb)
    return 0


def cmd_analyze(a):
    mb = ModbusTracker()
    stats, sigs = Counter(), Counter()
    times = {}
    t0 = None
    with open(a.file) as fh:
        for line in fh:
            if not line.strip():
                continue
            rec = json.loads(line)
            buf = bytes.fromhex(rec["hex"])
            t0 = rec["t"] if t0 is None else t0
            lines, kind = decode_chunk(buf, mb)
            stats[kind] += 1
            sig = buf[:2].hex() if kind == "modbus" else (buf[:9].decode("latin1") if kind == "ascii" else kind)
            sigs[sig] += 1
            times.setdefault(sig, []).append(rec["t"])
            if not a.quiet:
                for ln in lines:
                    print("%9.3f  %s" % (rec["t"] - t0, ln))
    print("\nИтого пачек:", dict(stats))
    print("Частые начала кадров (сигнатура: штук, средний период):")
    for sig, n in sigs.most_common(15):
        ts = times[sig]
        per = (ts[-1] - ts[0]) / (len(ts) - 1) if len(ts) > 1 else 0
        print("  %-12r %5d  %.2f с" % (sig, n, per))
    dump_regmap(mb)
    return 0


def dump_regmap(mb):
    if not mb.regmap:
        return
    print("\nПоследние значения регистров (адрес fn рег: dec / hex / s16):")
    for (addr, fn, reg), v in sorted(mb.regmap.items()):
        s16 = v - 0x10000 if v & 0x8000 else v
        print("  %3d %d %5d: %6d  0x%04X  %6d" % (addr, fn, reg, v, v, s16))


# ---------- активное чтение
PROBE_MODBUS = [  # (fn, start, count) — блоки, типичные для гибридных инверторов
    (3, 0, 10), (4, 0, 10), (3, 0x100, 10), (3, 0x200, 10), (3, 0xE000, 10),  # SRNE и клоны
    (3, 1000, 10), (4, 1000, 10), (3, 4500, 10), (4, 25200, 10),               # прочие семейства
]
PROBE_VOLTRONIC = [b"QPI", b"QID", b"QMOD", b"QPIRI", b"QPIGS", b"QVFW", b"QGMN", b"QMN"]


def transact(ser, req, wait=0.8, gap=0.05):
    ser.reset_input_buffer()
    ser.write(req)
    ser.flush()
    buf, start, last = b"", time.monotonic(), None
    while time.monotonic() - start < wait + 1.5:
        d = ser.read(256)
        now = time.monotonic()
        if d:
            buf += d
            last = now
        elif last is None and now - start > wait:
            break
        elif last is not None and now - last > gap:
            break
    if buf.startswith(req):  # эхо, если адаптер его даёт
        buf = buf[len(req):]
    return buf


def cmd_probe(a):
    bauds = [a.baud] if a.baud else [9600, 2400, 19200]
    addrs = [a.addr] if a.addr is not None else [1, 0, 2, 4, 0x10]
    mb = ModbusTracker()
    hits = 0
    for baud in bauds:
        print("== %d бод" % baud)
        with open_port(a.port, baud, 0.02) as ser:
            for cmd in PROBE_VOLTRONIC:
                req = cmd + voltronic_crc_bytes(cmd) + b"\r"
                raw = transact(ser, req)
                if raw:
                    hits += 1
                    lines, _ = decode_chunk(raw, mb)
                    print("  %-6s -> %s" % (cmd.decode(), "; ".join(lines)))
            for addr in addrs:
                for fn, start, cnt in PROBE_MODBUS:
                    body = bytes([addr, fn, start >> 8, start & 0xFF, 0, cnt])
                    c = crc16_modbus(body)
                    req = body + bytes([c & 0xFF, c >> 8])
                    mb.describe(req)
                    raw = transact(ser, req, wait=0.4)
                    if raw:
                        hits += 1
                        lines, _ = decode_chunk(raw, mb)
                        print("  mb адр %d fn %d рег %d -> %s" % (addr, fn, start, "; ".join(lines)))
                    time.sleep(0.03)
        sys.stdout.flush()
    print("\nОтветов: %d" % hits)
    dump_regmap(mb)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["ports", "scan", "listen", "probe", "analyze"])
    ap.add_argument("file", nargs="?", help="для analyze: файл записи .jsonl")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int)
    ap.add_argument("--addr", type=int)
    ap.add_argument("--dwell", type=float, default=8.0, help="scan: секунд на скорость")
    ap.add_argument("--gap", type=float, default=0, help="пауза-разделитель кадров, мс (0 — авто)")
    ap.add_argument("--out", help="listen: дописывать сырые пачки в .jsonl")
    ap.add_argument("--raw", action="store_true", help="listen: печатать и сырой hex")
    ap.add_argument("--quiet", action="store_true", help="analyze: только сводка")
    a = ap.parse_args()
    if a.cmd == "analyze":
        if not a.file:
            ap.error("укажите файл записи")
    elif a.cmd != "ports" and not a.port:
        ap.error("укажите --port (список: ports)")
    if a.cmd == "listen" and not a.baud:
        a.baud = 9600
    try:
        return {"ports": cmd_ports, "scan": cmd_scan, "listen": cmd_listen,
                "probe": cmd_probe, "analyze": cmd_analyze}[a.cmd](a) or 0
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
