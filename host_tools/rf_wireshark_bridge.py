#!/usr/bin/env python3
import argparse
import struct
import sys
import time
import serial

RF_MAGIC = 0x4652
HDR_FMT = "<HBBHHHHI"
HDR_SIZE = struct.calcsize(HDR_FMT)
REC_FMT = "<BBbBIHH"
REC_SIZE = struct.calcsize(REC_FMT)
ALERT_FMT = "<BBbBII"
ALERT_NAMES = {1: "DEAUTH_FLOOD", 2: "BEACON_SPAM", 3: "EVIL_TWIN_RSSI", 4: "RF_JAMMING"}

def build_crc32c_lut():
    lut = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c >> 1) ^ 0x82F63B78) if (c & 1) else (c >> 1)
        lut.append(c)
    return lut

CRC_LUT = build_crc32c_lut()

def crc32c(data: bytes) -> int:
    c = 0xFFFFFFFF
    for b in data:
        c = CRC_LUT[(c ^ b) & 0xFF] ^ (c >> 8)
    return c ^ 0xFFFFFFFF

def pcapng_block(block_type: int, body: bytes) -> bytes:
    pad = (-len(body)) & 3
    total_len = 12 + len(body) + pad
    return struct.pack("<II", block_type, total_len) + body + (b"\x00" * pad) + struct.pack("<I", total_len)

def pcapng_header() -> bytes:
    shb = pcapng_block(0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1))
    idb0 = pcapng_block(0x00000001, struct.pack("<HHI", 127, 0, 65535))
    idb1 = pcapng_block(0x00000001, struct.pack("<HHI", 256, 0, 65535))
    idb2 = pcapng_block(0x00000001, struct.pack("<HHI", 195, 0, 65535))
    return shb + idb0 + idb1 + idb2

def wrap_radiotap(ch: int, rssi: int, frame: bytes) -> bytes:
    freq = 2484 if ch == 14 else (2407 + ch * 5 if 1 <= ch <= 13 else 2412)
    present = (1 << 3) | (1 << 5)
    return struct.pack("<BBHIHHbB", 0, 0, 14, present, freq, 0x0080, rssi, 0) + frame

def wrap_ble_phdr(ch: int, rssi: int, ll_pdu: bytes) -> bytes:
    rf_ch = 0 if ch == 37 else (12 if ch == 38 else 39)
    aa = 0x8E89BED6
    flags = 0x0403
    return struct.pack("<BbbHIH", rf_ch, rssi, -95, 0, aa, flags) + struct.pack("<I", aa) + ll_pdu

def emit_epb(out, iface_id: int, ts_us: int, pkt_bytes: bytes):
    ts_hi = (ts_us >> 32) & 0xFFFFFFFF
    ts_lo = ts_us & 0xFFFFFFFF
    body = struct.pack("<IIIII", iface_id, ts_hi, ts_lo, len(pkt_bytes), len(pkt_bytes)) + pkt_bytes
    out.write(pcapng_block(0x00000006, body))

def main():
    ap = argparse.ArgumentParser(description="ESP32-P4 RF IDS -> Wireshark PCAPng Bridge")
    ap.add_argument("--port", required=True, help="P4 USB-HS CDC port")
    ap.add_argument("--cmd", default="", help="Optional startup command (e.g. C6 or B)")
    args = ap.parse_args()

    ser = serial.Serial(args.port, baudrate=115200, timeout=0.05)
    if args.cmd:
        ser.write(args.cmd.encode("ascii"))

    out = sys.stdout.buffer
    out.write(pcapng_header())
    out.flush()

    buf = bytearray()
    base_epoch_us = int(time.time() * 1_000_000)
    last_ts32 = None
    ts_wrap_hi = 0

    while True:
        chunk = ser.read(8192)
        if chunk:
            buf.extend(chunk)
        while len(buf) >= HDR_SIZE:
            idx = buf.find(b"\x52\x46")
            if idx < 0:
                buf.clear()
                break
            if idx > 0:
                del buf[:idx]
            if len(buf) < HDR_SIZE:
                break
            magic, ver_flags, msg_type, seq, plen, drops, ts_low, rx_crc = struct.unpack_from(HDR_FMT, buf, 0)
            if magic != RF_MAGIC or plen > 3568:
                del buf[:2]
                continue
            total = HDR_SIZE + plen
            if len(buf) < total:
                break
            calc = crc32c(bytes(buf[:12]) + bytes(buf[HDR_SIZE:total]))
            if calc != rx_crc:
                del buf[:2]
                continue

            payload = bytes(buf[HDR_SIZE:total])
            del buf[:total]

            if msg_type == 0x03 and len(payload) >= struct.calcsize(ALERT_FMT):
                atype, sev, ch, rssi, metric, aux = struct.unpack_from(ALERT_FMT, payload, 0)
                name = ALERT_NAMES.get(atype, f"UNKNOWN_{atype}")
                sys.stderr.write(f"\033[91m[IDS ALERT]\033[0m {name} sev={sev} ch={ch} rssi={rssi}dBm metric={metric} hash=0x{aux:08X}\n")
                sys.stderr.flush()
                continue
            if msg_type != 0x01:
                continue

            off = 0
            while off + REC_SIZE <= len(payload):
                rtype, ch, rssi, pflags, ts_us, raw_len, cap_len = struct.unpack_from(REC_FMT, payload, off)
                off += REC_SIZE
                aligned = (cap_len + 3) & ~3
                if off + aligned > len(payload):
                    break
                frame = payload[off:off + cap_len]
                off += aligned
                if last_ts32 is not None and ts_us < last_ts32 and (last_ts32 - ts_us) > 0x80000000:
                    ts_wrap_hi += (1 << 32)
                last_ts32 = ts_us
                abs_us = base_epoch_us + ts_wrap_hi + ts_us
                if rtype == 1:
                    emit_epb(out, 0, abs_us, wrap_radiotap(ch, rssi, frame))
                elif rtype == 2:
                    emit_epb(out, 1, abs_us, wrap_ble_phdr(ch, rssi, frame))
                elif rtype == 3:
                    emit_epb(out, 2, abs_us, frame)
            out.flush()

if __name__ == "__main__":
    main()
