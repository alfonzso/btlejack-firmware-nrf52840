#!/usr/bin/env python3
"""Passive BLE 2M PHY + CSA #2 connection discovery and follower for the
btlejack-firmware-nrf52840-dongle USB CDC firmware.

No third-party Python packages required (uses stdlib termios/select/struct).

Examples:
  # Scan for live BLE 2M connections and recover their AA + CRCInit
  python3 tools/follow_2m.py --scan

  # Auto-discover and follow a live BLE 2M CSA #2 connection indefinitely
  python3 tools/follow_2m.py --aa-prefix 0x5065 --verbose

  # Follow a known AA + CRCInit directly and append decoded readings to JSONL
  python3 tools/follow_2m.py --aa 0x50654295 --crc 0x65da79 --jsonl readings.jsonl
"""
import argparse
import datetime
import json
import os
import select
import struct
import sys
import termios
import time

PREAMBLE = 0xBC
F_CMD = 0x01
F_RESP = 0x02
F_NOTIFICATION = 0x04

OP_VERSION = 0x01
OP_RESET = 0x02
OP_FOLLOW_2M = 0x09
OP_RX_2M = 0x0A
OP_DEBUG_2M = 0x0B
OP_STATS = 0x0F

N_BLE_PKT = 0x0A
N_RAW = 0x0D

ATT_NAMES = {
    0x01: "ERROR",
    0x02: "MTU_REQ",
    0x03: "MTU_RSP",
    0x04: "FIND_INFO_REQ",
    0x05: "FIND_INFO_RSP",
    0x08: "READ_TYPE_REQ",
    0x09: "READ_TYPE_RSP",
    0x0A: "READ_REQ",
    0x0B: "READ_RSP",
    0x10: "READ_GROUP_REQ",
    0x11: "READ_GROUP_RSP",
    0x12: "WRITE_REQ",
    0x13: "WRITE_RSP",
    0x1B: "NOTIFY",
    0x1D: "INDICATE",
    0x1E: "CONFIRM",
    0x52: "WRITE_CMD",
}


class DongleLink:
    def __init__(self, device: str):
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buf = bytearray()

    def close(self):
        try:
            self.reset()
        except OSError:
            pass
        os.close(self.fd)

    def send(self, op: int, payload: bytes = b""):
        hdr = (
            bytes([PREAMBLE, (op & 0x0F) | (F_CMD << 4), len(payload) & 0xFF, len(payload) >> 8])
            + payload
        )
        crc = 0xFF
        for b in hdr:
            crc ^= b
        os.write(self.fd, hdr + bytes([crc]))

    def read_frames(self, timeout_s: float, stop_on_n_ble: int | None = None):
        frames = []
        ble_n = 0
        deadline = time.monotonic() + timeout_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], min(rem, 0.04))
            if r:
                chunk = os.read(self.fd, 4096)
                if chunk:
                    self.buf.extend(chunk)
            while True:
                idx = self.buf.find(PREAMBLE)
                if idx < 0:
                    self.buf.clear()
                    break
                if idx > 0:
                    del self.buf[:idx]
                if len(self.buf) < 5:
                    break
                plen = self.buf[2] | (self.buf[3] << 8)
                if plen > 272:
                    del self.buf[0]
                    continue
                if len(self.buf) < plen + 5:
                    break
                crc = 0xFF
                for b in self.buf[: plen + 4]:
                    crc ^= b
                if crc != self.buf[plen + 4]:
                    del self.buf[0]
                    continue
                op = self.buf[1] & 0x0F
                fl = (self.buf[1] >> 4) & 0x0F
                payload = bytes(self.buf[4 : 4 + plen])
                del self.buf[: plen + 5]
                frames.append((op, fl, payload))
                if op == N_BLE_PKT and fl == F_NOTIFICATION:
                    ble_n += 1
            if stop_on_n_ble is not None and ble_n >= stop_on_n_ble:
                break
        return frames

    def reset(self):
        self.send(OP_RESET)
        self.read_frames(0.02)

    def version(self) -> tuple[int, int] | None:
        self.reset()
        self.send(OP_VERSION)
        for op, fl, pl in self.read_frames(0.2):
            if op == OP_VERSION and fl == F_RESP and len(pl) == 2:
                return pl[0], pl[1]
        return None

    def stats(self) -> tuple[int, int, int]:
        self.send(OP_STATS)
        for op, fl, pl in reversed(self.read_frames(0.1)):
            if op == OP_STATS and fl == F_RESP and len(pl) == 9:
                return struct.unpack("<IIB", pl)
        return 0, 0, 255

    def rx_2m_channel(
        self, ch: int, aa: int, crc_init: int, duration_s: float, stop_after: int | None = None
    ):
        self.reset()
        payload = struct.pack("<BI", ch, aa) + crc_init.to_bytes(3, "little") + bytes([1])
        self.send(OP_RX_2M, payload)
        frames = self.read_frames(duration_s, stop_on_n_ble=stop_after)
        self.reset()
        return [parse_ble_pkt(pl) for (op, fl, pl) in frames if op == N_BLE_PKT and fl == F_NOTIFICATION]

    def start_follow_2m(
        self, aa: int, crc_init: int, chm: int, int_us: int, counter: int, anchor_us: int, flags: int = 1
    ):
        self.reset()
        payload = (
            struct.pack("<I", aa)
            + crc_init.to_bytes(3, "little")
            + chm.to_bytes(5, "little")
            + struct.pack("<IHIB", int_us, counter & 0xFFFF, anchor_us & 0xFFFFFFFF, flags)
        )
        self.send(OP_FOLLOW_2M, payload)
        self.read_frames(0.05)


def parse_ble_pkt(payload: bytes):
    ts_us, counter, ch, rssi, hdr0, plen = struct.unpack("<IHBBBB", payload[:10])
    return ts_us, counter, ch, rssi, hdr0, plen, payload[10 : 10 + plen]


def swap_bits(b: int) -> int:
    o = 0
    for i in range(8):
        o = (o << 1) | ((b >> i) & 1)
    return o


def dewhiten(data: bytes, ch: int) -> bytes:
    lfsr = swap_bits(ch) | 2
    out = bytearray(data)
    for i in range(len(out)):
        c = swap_bits(out[i])
        for j in range(7, -1, -1):
            if lfsr & 0x80:
                lfsr ^= 0x11
                c ^= 1 << j
            lfsr = (lfsr << 1) & 0xFF
        out[i] = swap_bits(c)
    return bytes(out)


def reverse_crc24(pdu_bytes: bytes, crc_bytes: bytes) -> int:
    state = 0
    for idx in range(3):
        for bit_i in range(8):
            if (crc_bytes[idx] >> bit_i) & 1:
                state |= 1 << (23 - (idx * 8 + bit_i))
    for b in reversed(pdu_bytes):
        for i in range(7, -1, -1):
            bit = (b >> i) & 1
            xor_flag = state & 1
            if xor_flag:
                state ^= 0x00065B
            top = xor_flag ^ bit
            state = (state >> 1) | (top << 23)
    return state


def csa2_channel(counter: int, cid: int, used: list[int], chm: int) -> int:
    prn_e = counter ^ cid
    for _ in range(3):
        lo = swap_bits(prn_e & 0xFF)
        hi = swap_bits((prn_e >> 8) & 0xFF)
        prn_e = (hi << 8) | lo
        prn_e = (17 * prn_e + cid) & 0xFFFF
    prn_e ^= cid
    unmapped = prn_e % 37
    if (chm >> unmapped) & 1:
        return unmapped
    return used[(len(used) * prn_e) >> 16]


def scan_2m_connections(link: DongleLink, channels=None, dwell_s: float = 3.0, rssi_max: int = 80):
    """Passively discover live BLE 2M connections and recover verified (AA, CRCInit)."""
    if channels is None:
        channels = [35, 36, 12, 24, 30, 18]
    candidates: dict[int, int] = {}
    for ch in channels:
        link.reset()
        link.send(OP_DEBUG_2M, struct.pack("<BBBBI", ch, 1, rssi_max, 0, 0))
        frames = link.read_frames(dwell_s)
        link.reset()
        for op, fl, pl in frames:
            if op != N_RAW or fl != F_NOTIFICATION or len(pl) < 12:
                continue
            val = int.from_bytes(pl[2:12], "little")
            for sh in range(16):
                s = (val >> sh).to_bytes(10, "little")
                pdu = dewhiten(s[4:6], ch)
                if ((pdu[0] & 0xF3) == 1) and (pdu[1] == 0):
                    aa = int.from_bytes(s[0:4], "little")
                    if aa not in (0, 0xFFFFFFFF, 0x8E89BED6):
                        candidates[aa] = candidates.get(aa, 0) + 1

    verified = []
    for aa, _ in sorted(candidates.items(), key=lambda kv: -kv[1])[:12]:
        base0 = (aa & 0xFFFFFF) << 8
        pfx0 = (aa >> 24) & 0xFF
        crc_votes: dict[int, int] = {}
        min_rssi = 255
        hit_chs = []
        for vch in [36, 35, 24, 12]:
            link.reset()
            link.send(OP_DEBUG_2M, struct.pack("<BBBBI", vch, 3, 95, pfx0, base0))
            frames = link.read_frames(2.8)
            link.reset()
            got = 0
            for op, fl, pl in frames:
                if op != N_RAW or fl != F_NOTIFICATION or len(pl) < 12:
                    continue
                got += 1
                min_rssi = min(min_rssi, pl[1])
                dw = dewhiten(pl[2:7], vch)
                if ((dw[0] & 0xF3) == 1) and (dw[1] == 0):
                    ci = reverse_crc24(dw[:2], dw[2:5])
                    crc_votes[ci] = crc_votes.get(ci, 0) + 1
            if got:
                hit_chs.append(vch)
            if crc_votes and max(crc_votes.values()) >= 2:
                break
        if crc_votes:
            best_crc, votes = max(crc_votes.items(), key=lambda kv: kv[1])
            if votes >= 2:
                verified.append((aa, best_crc, votes, min_rssi, hit_chs))
    verified.sort(key=lambda x: (-x[2], x[3]))
    return verified


def recover_interval_us(link: DongleLink, aa: int, crc_init: int, hint_us: int | None = None):
    if hint_us is not None:
        return hint_us
    anchors = []
    for ch in [36, 35, 33, 24, 12]:
        pkts = link.rx_2m_channel(ch, aa, crc_init, 10.0)
        for ts, _, c, _, _, _, _ in pkts:
            if not anchors or ((ts - anchors[-1][0]) & 0xFFFFFFFF) > 5000:
                anchors.append((ts, c))
        if len(anchors) >= 4:
            break
    if len(anchors) < 3:
        return None
    dts = [((anchors[i][0] - anchors[0][0]) & 0xFFFFFFFF) for i in range(1, len(anchors))]
    for k in range(160, 5, -1):
        cand = k * 1250
        errs = [abs(dt - round(dt / cand) * cand) for dt in dts]
        if max(errs) <= 500:
            return cand
    return None


def solve_csa2_counter(obs: list[tuple[int, int]], cid: int, chm: int, int_us: int):
    used = [c for c in range(37) if (chm >> c) & 1]
    if len(used) < 2 or len(obs) < 4:
        return []
    ref_ts = obs[-1][0]
    rel = []
    for ts, ch in obs:
        diff = ts - ref_ts
        if diff > 0x7FFFFFFF:
            diff -= 0x100000000
        elif diff < -0x7FFFFFFF:
            diff += 0x100000000
        rel.append((round(diff / int_us), ch))
    return [
        c
        for c in range(65536)
        if all(csa2_channel((c + d) & 0xFFFF, cid, used, chm) == ch for d, ch in rel)
    ]


def recover_chm_and_counter(
    link: DongleLink, aa: int, crc_init: int, int_us: int, known_chm: int | None = None
):
    cid = ((aa >> 16) ^ aa) & 0xFFFF
    # Fast path if we already know the recent channel map
    if known_chm is not None:
        used = [c for c in range(37) if (known_chm >> c) & 1]
        fresh = []
        for ch in reversed(used[-12:]):
            pkts = link.rx_2m_channel(ch, aa, crc_init, 4.5, stop_after=1)
            if pkts:
                fresh.append((pkts[0][0], ch))
                if len(fresh) >= 7:
                    break
        m = solve_csa2_counter(fresh, cid, known_chm, int_us)
        if len(m) == 1:
            return known_chm, m[0], fresh[-1][0]

    # Full 37-channel scan (early exit on first hit per channel)
    chm = 0
    obs = []
    for ch in range(37):
        pkts = link.rx_2m_channel(ch, aa, crc_init, 3.8, stop_after=1)
        if pkts:
            chm |= 1 << ch
            obs.append((pkts[0][0], ch))
    if len(obs) < 4:
        return None, None, None

    # Collect 7 fresh hits right at the end in case chm changed during the scan
    used = [c for c in range(37) if (chm >> c) & 1]
    fresh = []
    for ch in used[:12]:
        pkts = link.rx_2m_channel(ch, aa, crc_init, 4.5, stop_after=1)
        if pkts:
            fresh.append((pkts[0][0], ch))
            if len(fresh) >= 7:
                break
    sample = fresh if len(fresh) >= 5 else obs[-8:]
    m = solve_csa2_counter(sample, cid, chm, int_us)
    if len(m) == 1:
        return chm, m[0], sample[-1][0]
    return chm, None, None


def decode_hippo_frame(val: bytes, scale: float):
    if len(val) == 13 and val[:4] == b"\x55\xaa\x8a\x08":
        if (sum(val[2:-1]) & 0xFF) == val[-1]:
            minutes, index, raw_a, raw_b = struct.unpack("<4H", val[4:12])
            electric = raw_b / 100.0
            raw_mmol = scale * electric
            return {
                "index": index,
                "minutes": minutes,
                "raw_a": raw_a,
                "raw_b": raw_b,
                "electric": round(electric, 2),
                "raw_mmol_l": round(raw_mmol, 2),
                "raw_mg_dl": round(raw_mmol * 18.0),
            }
    return None


def main():
    ap = argparse.ArgumentParser(description="Passive BLE 2M PHY + CSA #2 follower")
    ap.add_argument("--device", default="/dev/ttyACM0", help="Dongle CDC serial port")
    ap.add_argument("--scan", action="store_true", help="Scan live 2M connections and exit")
    ap.add_argument("--aa", type=lambda s: int(s, 0), help="Known 32-bit Access Address")
    ap.add_argument("--crc", type=lambda s: int(s, 0), help="Known 24-bit CRCInit")
    ap.add_argument(
        "--aa-prefix",
        type=lambda s: int(s, 0),
        help="Optional 16-bit upper AA prefix filter during auto-scan (e.g. 0x5065)",
    )
    ap.add_argument("--interval-ms", type=float, help="Known connection interval in ms (e.g. 67.5)")
    ap.add_argument(
        "--hippo-scale",
        type=float,
        default=0.72,
        help="Unfiltered linear scale for raw_mmol_l estimate (default: 0.72)",
    )
    ap.add_argument("--jsonl", help="Append decoded readings as JSONL to this file")
    ap.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (0 = forever)")
    ap.add_argument("--verbose", action="store_true", help="Print sync heartbeats and LL controls")
    args = ap.parse_args()

    link = DongleLink(args.device)
    try:
        ver = link.version()
        if ver is None:
            print("error: dongle did not respond to VERSION", file=sys.stderr)
            return 1
        print(f"[dongle] {args.device} firmware v{ver[0]}.{ver[1]}", flush=True)

        if args.scan:
            found = scan_2m_connections(link)
            if not found:
                print("No verified BLE 2M connections found.")
                return 0
            for aa, crc, votes, rssi, chs in found:
                print(
                    f"AA=0x{aa:08x} CRCInit=0x{crc:06x} votes={votes} "
                    f"min_rssi=-{rssi} dBm channels={chs}"
                )
            return 0

        aa = args.aa
        crc = args.crc
        int_us = round(args.interval_ms * 1000) if args.interval_ms else None
        known_chm = None
        t_global = time.monotonic()

        while True:
            if args.duration > 0 and (time.monotonic() - t_global) >= args.duration:
                break

            if aa is None or crc is None:
                print("[sync] scanning BLE 2M data channels for live connections...", flush=True)
                found = scan_2m_connections(link)
                if args.aa_prefix is not None:
                    found = [f for f in found if ((f[0] >> 16) & 0xFFFF) == (args.aa_prefix & 0xFFFF)]
                if not found:
                    print("[sync] none found yet, retrying...", flush=True)
                    continue
                aa, crc, votes, rssi, _ = found[0]
                print(
                    f"[sync] selected AA=0x{aa:08x} CRCInit=0x{crc:06x} "
                    f"(votes={votes}, min_rssi=-{rssi} dBm)",
                    flush=True,
                )

            if int_us is None:
                print(f"[sync] recovering connection interval for AA=0x{aa:08x}...", flush=True)
                int_us = recover_interval_us(link, aa, crc)
                if int_us is None:
                    print("[sync] no packets on this AA; re-scanning...", flush=True)
                    if args.aa is None:
                        aa = crc = None
                    continue
                print(f"[sync] interval = {int_us} us ({int_us/1000:.2f} ms)", flush=True)

            print(f"[sync] recovering channel map & CSA #2 counter...", flush=True)
            chm, c_ref, ref_ts = recover_chm_and_counter(link, aa, crc, int_us, known_chm=known_chm)
            if c_ref is None:
                print("[sync] counter lock failed, retrying...", flush=True)
                known_chm = None
                if chm is None and args.aa is None:
                    aa = crc = int_us = None
                continue
            known_chm = chm
            print(
                f"[follow] locked AA=0x{aa:08x} CRC=0x{crc:06x} chm=0x{chm:010x} "
                f"int={int_us/1000:.2f}ms counter={c_ref}",
                flush=True,
            )

            link.start_follow_2m(aa, crc, chm, int_us, c_ref, ref_ts, flags=1)
            last_pkt = time.monotonic()
            last_hb = last_pkt
            ev_seen = set()
            tot_pkts = 0
            l2cap_buf: dict[bool, bytearray] = {}
            last_sn: dict[bool, tuple[int, bytes]] = {}

            while True:
                if args.duration > 0 and (time.monotonic() - t_global) >= args.duration:
                    break
                frames = link.read_frames(0.5)
                now_m = time.monotonic()
                for op, fl, pl in frames:
                    if op != N_BLE_PKT or fl != F_NOTIFICATION:
                        continue
                    last_pkt = now_m
                    ts, cnt, ch, rssi, hdr0, plen, data = parse_ble_pkt(pl)
                    tot_pkts += 1
                    ev_seen.add(cnt)
                    if plen == 0:
                        continue
                    llid = hdr0 & 3
                    sn = (hdr0 >> 3) & 1
                    iso = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")
                    if llid == 3:
                        if plen >= 8 and data[0] == 0x01:
                            known_chm = int.from_bytes(data[1:6], "little")
                        elif plen >= 12 and data[0] == 0x00:
                            int_us = struct.unpack("<H", data[4:6])[0] * 1250
                        if args.verbose:
                            print(
                                f"[{iso}] LL_CTRL ev={cnt} ch={ch:2d} rssi=-{rssi:2d} "
                                f"hdr={hdr0:02x} pl={data.hex(' ')}",
                                flush=True,
                            )
                        continue
                    is_slave = rssi >= 55
                    if last_sn.get(is_slave) == (sn, data):
                        continue
                    last_sn[is_slave] = (sn, data)
                    if llid == 2:
                        l2cap_buf[is_slave] = bytearray(data)
                    elif is_slave in l2cap_buf:
                        l2cap_buf[is_slave].extend(data)
                    b = l2cap_buf.get(is_slave)
                    if b and len(b) >= 5:
                        l2len = int.from_bytes(b[:2], "little")
                        if len(b) - 4 >= l2len:
                            cid_l2 = int.from_bytes(b[2:4], "little")
                            att = bytes(b[4 : 4 + l2len])
                            del l2cap_buf[is_slave]
                            if cid_l2 == 4 and len(att) >= 3:
                                att_op = att[0]
                                handle = int.from_bytes(att[1:3], "little")
                                val = att[3:]
                                arrow = "S->M" if is_slave else "M->S"
                                op_name = ATT_NAMES.get(att_op, f"0x{att_op:02x}")
                                hippo = decode_hippo_frame(val, args.hippo_scale) if att_op == 0x1B else None
                                if hippo:
                                    print(
                                        f"[{iso}] HIPPO index={hippo['index']} min={hippo['minutes']} "
                                        f"A={hippo['raw_a']} B={hippo['raw_b']} electric={hippo['electric']:.2f} "
                                        f"(raw~{hippo['raw_mmol_l']:.1f} mmol/L, rssi=-{rssi} dBm)",
                                        flush=True,
                                    )
                                else:
                                    print(
                                        f"[{iso}] ATT {arrow} {op_name} handle=0x{handle:04x} "
                                        f"rssi=-{rssi} val={val.hex(' ')}",
                                        flush=True,
                                    )
                                if args.jsonl:
                                    rec = {
                                        "time": iso,
                                        "aa": f"0x{aa:08x}",
                                        "event": cnt,
                                        "ch": ch,
                                        "rssi": -rssi,
                                        "dir": arrow,
                                        "att_op": op_name,
                                        "handle": f"0x{handle:04x}",
                                        "hex": val.hex(),
                                    }
                                    if hippo:
                                        rec["hippo"] = hippo
                                    with open(args.jsonl, "a", encoding="utf-8") as jf:
                                        jf.write(json.dumps(rec) + "\n")

                if args.verbose and now_m - last_hb >= 15.0:
                    print(
                        f"[hb] events={len(ev_seen)} pkts={tot_pkts} chm=0x{known_chm:010x}",
                        flush=True,
                    )
                    last_hb = now_m
                if now_m - last_pkt > 8.0:
                    print("[follow] sync lost (>8s silence), re-syncing...", flush=True)
                    break
    except KeyboardInterrupt:
        print("\n[exit] stopped.", flush=True)
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
