"""Minimal u-blox UBX protocol helpers for the serial GNSS driver (no ROS imports, unit-testable).

Covers what the second receiver needs: frame building / checksum, a stream parser that skips NMEA / RTCM bytes,
CFG-VALSET encoding, ACK decoding and the payloads of UBX-NAV-PVT and UBX-NAV-HPPOSLLH. Field offsets follow
the u-blox interface description and match the parsers of the ublox_dgnss driver
(ublox_dgnss_node/include/ublox_dgnss_node/ubx/nav/ubx_nav_pvt.hpp, ubx_nav_hpposllh.hpp).
"""

import struct

SYNC = b"\xb5\x62"
MAX_PAYLOAD = 4096

CLS_NAV = 0x01
CLS_ACK = 0x05
CLS_CFG = 0x06
ID_NAV_PVT = 0x07
ID_NAV_HPPOSLLH = 0x14
ID_NAV_SAT = 0x35
ID_NAV_SIG = 0x43
ID_ACK_NAK = 0x00
ID_ACK_ACK = 0x01
ID_CFG_VALSET = 0x8A

LAYER_RAM = 0x01
LAYER_BBR = 0x02
LAYER_FLASH = 0x04

# Configuration keys (IDs as in ublox_dgnss_node/.../ubx_cfg_item_map.hpp; the two marked * are not in that map and
# follow the u-blox numbering: CFG-UART2-BAUDRATE is 0x40530001 -> UART1 0x40520001; CFG-MSGOUT-UBX_NAV_PVT is
# I2C 0x06 / UART1 0x07 / UART2 0x08 / USB 0x09, like HPPOSLLH 0x33 / 0x34 / 0x35 / 0x36).
CFG_UART1_BAUDRATE = 0x40520001  # *
CFG_UART1INPROT_UBX = 0x10730001
CFG_UART1INPROT_NMEA = 0x10730002
CFG_UART1INPROT_RTCM3X = 0x10730004
CFG_UART1OUTPROT_UBX = 0x10740001
CFG_UART1OUTPROT_NMEA = 0x10740002
CFG_UART1OUTPROT_RTCM3X = 0x10740004
CFG_RATE_MEAS = 0x30210001
CFG_RATE_NAV = 0x30210002
CFG_MSGOUT_UBX_NAV_PVT_UART1 = 0x20910007  # *
CFG_MSGOUT_UBX_NAV_HPPOSLLH_UART1 = 0x20910034
# NAV-SAT / NAV-SIG: USB keys 0x20910018 / 0x20910348 in ubx_cfg_item_map.hpp; UART1 = USB - 2 (I2C, UART1, UART2, USB).
CFG_MSGOUT_UBX_NAV_SAT_UART1 = 0x20910016  # *
CFG_MSGOUT_UBX_NAV_SIG_UART1 = 0x20910346  # *

# Value size from bits 28..30 of the key ID (u-blox "Configuration interface"): 1 = one bit stored in one byte,
# 2 = one byte, 3 = two bytes, 4 = four bytes, 5 = eight bytes.
_SIZE_BYTES = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}

CARR_NONE = 0
CARR_FLOAT = 1
CARR_FIXED = 2


def checksum(body: bytes) -> bytes:
    """8-bit Fletcher checksum over class, id, length and payload."""
    a = b = 0
    for byte in body:
        a = (a + byte) & 0xFF
        b = (b + a) & 0xFF
    return bytes((a, b))


def frame(cls: int, msg_id: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BBH", cls, msg_id, len(payload)) + payload
    return SYNC + body + checksum(body)


def key_size(key_id: int) -> int:
    size = _SIZE_BYTES.get((key_id >> 28) & 0x7)
    if size is None:
        raise ValueError(f"unknown size class in key 0x{key_id:08x}")
    return size


def valset(items, layers: int = LAYER_RAM) -> bytes:
    """CFG-VALSET (version 0) frame for [(key_id, value), ...] (at most 64 items)."""
    if not 0 < len(items) <= 64:
        raise ValueError("CFG-VALSET takes 1..64 items")
    payload = struct.pack("<BBH", 0, layers, 0)
    for key_id, value in items:
        size = key_size(key_id)
        payload += struct.pack("<I", key_id) + int(value).to_bytes(size, "little", signed=False)
    return frame(CLS_CFG, ID_CFG_VALSET, payload)


class UbxStreamParser:
    """Collects complete, checksum-valid UBX frames from a byte stream; everything else is skipped."""

    def __init__(self):
        self._buf = bytearray()
        self.bad_checksums = 0

    def feed(self, data: bytes):
        self._buf.extend(data)
        out = []
        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                # keep a trailing 0xB5 that may be the first sync byte of the next frame
                del self._buf[: max(0, len(self._buf) - 1)]
                return out
            if start:
                del self._buf[:start]
            if len(self._buf) < 6:
                return out
            cls, msg_id, length = struct.unpack_from("<BBH", self._buf, 2)
            if length > MAX_PAYLOAD:
                del self._buf[:2]
                continue
            total = 6 + length + 2
            if len(self._buf) < total:
                return out
            body = bytes(self._buf[2 : 6 + length])
            if checksum(body) == bytes(self._buf[6 + length : total]):
                out.append((cls, msg_id, body[4:]))
                del self._buf[:total]
            else:
                self.bad_checksums += 1
                del self._buf[:2]


def parse_ack(payload: bytes):
    """(class, id) acknowledged by an ACK-ACK / ACK-NAK payload."""
    if len(payload) < 2:
        return None
    return payload[0], payload[1]


def parse_nav_pvt(p: bytes) -> dict:
    if len(p) < 92:
        raise ValueError(f"NAV-PVT payload too short ({len(p)})")
    (itow, year, month, day, hour, minute, sec, valid, t_acc, nano, fix_type, flags, flags2, num_sv,
     lon, lat, height, hmsl, h_acc, v_acc, vel_n, vel_e, vel_d, g_speed, head_mot, s_acc, head_acc,
     p_dop, flags3) = struct.unpack_from("<IHBBBBBBIiBBBBiiiiIIiiiiiIIHH", p, 0)
    head_veh, mag_dec, mag_acc = struct.unpack_from("<ihH", p, 84)
    return {
        "itow": itow, "year": year, "month": month, "day": day, "hour": hour, "min": minute, "sec": sec,
        "valid_date": bool(valid & 0x01), "valid_time": bool(valid & 0x02),
        "fully_resolved": bool(valid & 0x04), "valid_mag": bool(valid & 0x08),
        "t_acc": t_acc, "nano": nano, "fix_type": fix_type,
        "gnss_fix_ok": bool(flags & 0x01), "diff_soln": bool(flags & 0x02), "psm": (flags >> 2) & 0x07,
        "head_veh_valid": bool(flags & 0x20), "carr_soln": (flags >> 6) & 0x03,
        "confirmed_avail": bool(flags2 & 0x20), "confirmed_date": bool(flags2 & 0x40),
        "confirmed_time": bool(flags2 & 0x80),
        "num_sv": num_sv, "lon": lon, "lat": lat, "height": height, "hmsl": hmsl,
        "h_acc": h_acc, "v_acc": v_acc, "vel_n": vel_n, "vel_e": vel_e, "vel_d": vel_d,
        "g_speed": g_speed, "head_mot": head_mot, "s_acc": s_acc, "head_acc": head_acc,
        "p_dop": p_dop, "invalid_llh": bool(flags3 & 0x01),
        "head_veh": head_veh, "mag_dec": mag_dec, "mag_acc": mag_acc,
    }


def parse_nav_hpposllh(p: bytes) -> dict:
    if len(p) < 36:
        raise ValueError(f"NAV-HPPOSLLH payload too short ({len(p)})")
    version, flags = p[0], p[3]
    itow, lon, lat, height, hmsl = struct.unpack_from("<Iiiii", p, 4)
    lon_hp, lat_hp, height_hp, hmsl_hp = struct.unpack_from("<bbbb", p, 24)
    h_acc, v_acc = struct.unpack_from("<II", p, 28)
    return {
        "version": version,
        "invalid_lon": bool(flags & 0x01), "invalid_lat": bool(flags & 0x02),
        "invalid_height": bool(flags & 0x04), "invalid_hmsl": bool(flags & 0x08),
        "invalid_lon_hp": bool(flags & 0x10), "invalid_lat_hp": bool(flags & 0x20),
        "invalid_height_hp": bool(flags & 0x40), "invalid_hmsl_hp": bool(flags & 0x80),
        "itow": itow, "lon": lon, "lat": lat, "height": height, "hmsl": hmsl,
        "lon_hp": lon_hp, "lat_hp": lat_hp, "height_hp": height_hp, "hmsl_hp": hmsl_hp,
        "h_acc": h_acc, "v_acc": v_acc,
    }


def parse_nav_sat(p: bytes) -> dict:
    """UBX-NAV-SAT: header 8 bytes + 12 bytes per satellite. Flag bits as in the u-blox interface description
    (bit 15 reserved, correction flags from bit 16)."""
    if len(p) < 8:
        raise ValueError(f"NAV-SAT payload too short ({len(p)})")
    itow, version, num_svs = struct.unpack_from("<IBB", p, 0)
    if len(p) < 8 + 12 * num_svs:
        raise ValueError(f"NAV-SAT payload {len(p)} < 8 + 12 x {num_svs}")
    svs = []
    for i in range(num_svs):
        gnss_id, sv_id, cno, elev, azim, pr_res, fl = struct.unpack_from("<BBBbhhI", p, 8 + 12 * i)
        svs.append({
            "gnss_id": gnss_id, "sv_id": sv_id, "cno": cno, "elev": elev, "azim": azim, "pr_res": pr_res,
            "flags": {
                "quality_ind": fl & 0x07, "sv_used": bool(fl & 0x08), "health": (fl >> 4) & 0x03,
                "diff_corr": bool(fl & 0x40), "smoothed": bool(fl & 0x80), "orbit_source": (fl >> 8) & 0x07,
                "eph_avail": bool(fl & (1 << 11)), "alm_avail": bool(fl & (1 << 12)),
                "ano_avail": bool(fl & (1 << 13)), "aop_avail": bool(fl & (1 << 14)),
                "sbas_corr_used": bool(fl & (1 << 16)), "rtcm_corr_used": bool(fl & (1 << 17)),
                "slas_corr_used": bool(fl & (1 << 18)), "spartn_corr_used": bool(fl & (1 << 19)),
                "pr_corr_used": bool(fl & (1 << 20)), "cr_corr_used": bool(fl & (1 << 21)),
                "do_corr_used": bool(fl & (1 << 22)), "clas_corr_used": bool(fl & (1 << 23)),
            },
        })
    return {"itow": itow, "version": version, "num_svs": num_svs, "sv_info": svs}


def parse_nav_sig(p: bytes) -> dict:
    """UBX-NAV-SIG: header 8 bytes + 16 bytes per signal (C/N0 per signal, e.g. L1 / L2 / L5 separately)."""
    if len(p) < 8:
        raise ValueError(f"NAV-SIG payload too short ({len(p)})")
    itow, version, num_sigs = struct.unpack_from("<IBB", p, 0)
    if len(p) < 8 + 16 * num_sigs:
        raise ValueError(f"NAV-SIG payload {len(p)} < 8 + 16 x {num_sigs}")
    sigs = []
    for i in range(num_sigs):
        (gnss_id, sv_id, sig_id, freq_id, pr_res, cno, quality_ind, corr_source, iono_model,
         fl) = struct.unpack_from("<BBBBhBBBBH", p, 8 + 16 * i)
        sigs.append({
            "gnss_id": gnss_id, "sv_id": sv_id, "sig_id": sig_id, "freq_id": freq_id, "pr_res": pr_res,
            "cno": cno, "quality_ind": quality_ind, "corr_source": corr_source, "iono_model": iono_model,
            "sig_flags": {
                "health": fl & 0x03, "pr_smoothed": bool(fl & 0x04), "pr_used": bool(fl & 0x08),
                "cr_used": bool(fl & 0x10), "do_used": bool(fl & 0x20), "pr_corr_used": bool(fl & 0x40),
                "cr_corr_used": bool(fl & 0x80), "do_corr_used": bool(fl & 0x100),
            },
        })
    return {"itow": itow, "version": version, "num_sigs": num_sigs, "sig_data": sigs}


def hp_lat_lon_alt(d: dict):
    """Degrees, degrees, metres (ellipsoid) from a parsed HPPOSLLH dict (same formula as ublox_nav_sat_fix_hp)."""
    return (d["lat"] * 1e-7 + d["lat_hp"] * 1e-9,
            d["lon"] * 1e-7 + d["lon_hp"] * 1e-9,
            d["height"] * 1e-3 + d["height_hp"] * 1e-4)


def receiver_config(meas_period_ms: int = 500):
    """VALSET items for the second receiver on UART1: UBX + RTCM3 in, UBX out only, PVT + HPPOSLLH + SAT + SIG every epoch."""
    return [
        (CFG_UART1INPROT_UBX, 1),
        (CFG_UART1INPROT_RTCM3X, 1),
        (CFG_UART1OUTPROT_UBX, 1),
        (CFG_UART1OUTPROT_NMEA, 0),
        (CFG_UART1OUTPROT_RTCM3X, 0),
        (CFG_MSGOUT_UBX_NAV_PVT_UART1, 1),
        (CFG_MSGOUT_UBX_NAV_HPPOSLLH_UART1, 1),
        (CFG_MSGOUT_UBX_NAV_SAT_UART1, 1),   # per satellite C/N0, elevation, azimuth (~0.9 kB/s at 2 Hz)
        (CFG_MSGOUT_UBX_NAV_SIG_UART1, 1),   # per signal C/N0 (~2 kB/s at 2 Hz); 115200 baud = 11.5 kB/s
        (CFG_RATE_MEAS, int(meas_period_ms)),
        (CFG_RATE_NAV, 1),
    ]
