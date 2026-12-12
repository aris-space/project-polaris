"""Unit tests of the UBX helpers of the second-receiver serial driver (no ROS needed)."""

import struct

import pytest

from gnss_bringup_pkg import ubx_protocol as ubx


def test_checksum_known_frame():
    # UBX-ACK-ACK for CFG-VALSET: B5 62 05 01 02 00 06 8A -> checksum 98 C1 (u-blox example)
    f = ubx.frame(ubx.CLS_ACK, ubx.ID_ACK_ACK, bytes((0x06, 0x8A)))
    assert f == bytes.fromhex("b562050102000" + "68a98c1")


def test_key_sizes():
    assert ubx.key_size(ubx.CFG_UART1INPROT_UBX) == 1        # L (bit)
    assert ubx.key_size(ubx.CFG_MSGOUT_UBX_NAV_PVT_UART1) == 1  # U1
    assert ubx.key_size(ubx.CFG_RATE_MEAS) == 2              # U2
    assert ubx.key_size(ubx.CFG_UART1_BAUDRATE) == 4         # U4


def test_valset_layout():
    f = ubx.valset([(ubx.CFG_UART1_BAUDRATE, 115200), (ubx.CFG_RATE_MEAS, 500), (ubx.CFG_UART1OUTPROT_NMEA, 0)])
    assert f[:4] == b"\xb5\x62\x06\x8a"
    length = struct.unpack_from("<H", f, 4)[0]
    payload = f[6 : 6 + length]
    assert payload[:4] == bytes((0, ubx.LAYER_RAM, 0, 0))
    assert payload[4:8] == struct.pack("<I", 0x40520001) and payload[8:12] == struct.pack("<I", 115200)
    assert payload[12:16] == struct.pack("<I", 0x30210001) and payload[16:18] == struct.pack("<H", 500)
    assert payload[18:22] == struct.pack("<I", 0x10740002) and payload[22:23] == b"\x00"
    assert length == 4 + 8 + 6 + 5
    assert ubx.checksum(f[2 : 6 + length]) == f[6 + length :]


def test_valset_limits():
    with pytest.raises(ValueError):
        ubx.valset([])
    with pytest.raises(ValueError):
        ubx.valset([(0x00000001, 1)])  # size class 0 is not defined


def make_pvt(**kw):
    d = dict(itow=345678000, year=2026, month=12, day=2, hour=14, min=30, sec=5, valid=0x07, t_acc=20,
             nano=-1234, fix_type=3, flags=0x01 | 0x02 | (2 << 6), flags2=0xE0, num_sv=28,
             lon=95234567, lat=474567891, height=520123, hmsl=470456, h_acc=14, v_acc=21, vel_n=-12,
             vel_e=34, vel_d=5, g_speed=36, head_mot=12345678, s_acc=40, head_acc=1500000, p_dop=95,
             flags3=0, head_veh=0, mag_dec=0, mag_acc=0)
    d.update(kw)
    p = struct.pack("<IHBBBBBBIiBBBBiiiiIIiiiiiIIHH", d["itow"], d["year"], d["month"], d["day"], d["hour"],
                    d["min"], d["sec"], d["valid"], d["t_acc"], d["nano"], d["fix_type"], d["flags"],
                    d["flags2"], d["num_sv"], d["lon"], d["lat"], d["height"], d["hmsl"], d["h_acc"],
                    d["v_acc"], d["vel_n"], d["vel_e"], d["vel_d"], d["g_speed"], d["head_mot"], d["s_acc"],
                    d["head_acc"], d["p_dop"], d["flags3"])
    p += b"\x00" * 4 + struct.pack("<ihH", d["head_veh"], d["mag_dec"], d["mag_acc"])
    assert len(p) == 92
    return p


def make_hp(itow=345678000, lat=474567891, lon=95234567, lat_hp=-37, lon_hp=12, height=520123, height_hp=4,
            h_acc=140, v_acc=210, flags=0):
    p = struct.pack("<BBBBIiiii", 0, 0, 0, flags, itow, lon, lat, height, 470456)
    p += struct.pack("<bbbbII", lon_hp, lat_hp, height_hp, 0, h_acc, v_acc)
    assert len(p) == 36
    return p


def test_parse_pvt_fields_and_flags():
    d = ubx.parse_nav_pvt(make_pvt())
    assert d["itow"] == 345678000 and d["fix_type"] == 3 and d["num_sv"] == 28
    assert d["gnss_fix_ok"] and d["diff_soln"] and d["carr_soln"] == ubx.CARR_FIXED
    assert d["valid_date"] and d["valid_time"] and d["fully_resolved"] and not d["valid_mag"]
    assert d["confirmed_avail"] and d["confirmed_date"] and d["confirmed_time"]
    assert d["lat"] == 474567891 and d["lon"] == 95234567 and d["nano"] == -1234 and d["vel_n"] == -12
    assert d["head_mot"] == 12345678 and d["head_acc"] == 1500000 and not d["invalid_llh"]
    assert ubx.parse_nav_pvt(make_pvt(flags=0x01 | (1 << 6)))["carr_soln"] == ubx.CARR_FLOAT
    with pytest.raises(ValueError):
        ubx.parse_nav_pvt(make_pvt()[:80])


def test_parse_hpposllh_and_position():
    d = ubx.parse_nav_hpposllh(make_hp())
    assert d["itow"] == 345678000 and d["lat_hp"] == -37 and d["lon_hp"] == 12 and d["h_acc"] == 140
    lat, lon, alt = ubx.hp_lat_lon_alt(d)
    assert lat == pytest.approx(47.4567891 - 37e-9, abs=1e-12)
    assert lon == pytest.approx(9.5234567 + 12e-9, abs=1e-12)
    assert alt == pytest.approx(520.123 + 0.0004, abs=1e-9)
    assert ubx.parse_nav_hpposllh(make_hp(flags=0x01))["invalid_lon"]


def test_stream_parser_skips_noise_and_split_frames():
    pvt = ubx.frame(ubx.CLS_NAV, ubx.ID_NAV_PVT, make_pvt())
    hp = ubx.frame(ubx.CLS_NAV, ubx.ID_NAV_HPPOSLLH, make_hp())
    rtcm_like = b"\xd3\x00\x13" + bytes(range(19)) + b"\x00\x00\x00"
    nmea = b"$GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n"
    stream = nmea + pvt + rtcm_like + hp + b"\xb5"  # trailing half sync byte
    parser = ubx.UbxStreamParser()
    out = []
    for i in range(0, len(stream), 7):  # feed in odd chunks
        out += parser.feed(stream[i : i + 7])
    assert [(c, i) for c, i, _ in out] == [(ubx.CLS_NAV, ubx.ID_NAV_PVT), (ubx.CLS_NAV, ubx.ID_NAV_HPPOSLLH)]
    assert out[0][2] == make_pvt()


def test_stream_parser_rejects_bad_checksum_and_recovers():
    good = ubx.frame(ubx.CLS_NAV, ubx.ID_NAV_HPPOSLLH, make_hp())
    bad = bytearray(good)
    bad[10] ^= 0xFF
    parser = ubx.UbxStreamParser()
    out = parser.feed(bytes(bad) + good)
    assert len(out) == 1 and parser.bad_checksums == 1


def test_ack_parse_and_receiver_config():
    assert ubx.parse_ack(bytes((0x06, 0x8A))) == (0x06, 0x8A)
    items = dict(ubx.receiver_config(500))
    assert items[ubx.CFG_UART1INPROT_RTCM3X] == 1 and items[ubx.CFG_UART1OUTPROT_NMEA] == 0
    assert items[ubx.CFG_MSGOUT_UBX_NAV_PVT_UART1] == 1 and items[ubx.CFG_MSGOUT_UBX_NAV_HPPOSLLH_UART1] == 1
    assert items[ubx.CFG_RATE_MEAS] == 500
    ubx.valset(ubx.receiver_config(500))  # encodes without error


def _sat_payload():
    head = struct.pack("<IBBH", 123000, 1, 2, 0)
    # SV 1: GPS 5, C/N0 42, elev 35, azim 270, pr_res -1.2 m, quality 7 (code+carrier), used, healthy (1),
    # orbit source 1, eph available, RTCM corrections used (bit 17) + carrier range corr used (bit 21)
    f1 = 7 | (1 << 3) | (1 << 4) | (1 << 8) | (1 << 11) | (1 << 17) | (1 << 21)
    sv1 = struct.pack("<BBBbhhI", 0, 5, 42, 35, 270, -12, f1)
    # SV 2: Galileo 11, low elevation, not used, only bit 15 (reserved) set -> no correction flag
    sv2 = struct.pack("<BBBbhhI", 2, 11, 20, -3, 15, 0, 1 << 15)
    return head + sv1 + sv2


def test_parse_nav_sat():
    d = ubx.parse_nav_sat(_sat_payload())
    assert (d["itow"], d["version"], d["num_svs"]) == (123000, 1, 2)
    s1, s2 = d["sv_info"]
    assert (s1["gnss_id"], s1["sv_id"], s1["cno"], s1["elev"], s1["azim"], s1["pr_res"]) == (0, 5, 42, 35, 270, -12)
    f = s1["flags"]
    assert f["quality_ind"] == 7 and f["sv_used"] and f["health"] == 1 and f["orbit_source"] == 1 and f["eph_avail"]
    assert f["rtcm_corr_used"] and f["cr_corr_used"] and not f["sbas_corr_used"] and not f["slas_corr_used"]
    assert not f["pr_corr_used"] and not f["do_corr_used"]
    assert s2["elev"] == -3 and not s2["flags"]["sv_used"]
    assert not any(v for k, v in s2["flags"].items() if k.endswith("_corr_used"))


def test_parse_nav_sig():
    head = struct.pack("<IBBH", 456000, 0, 2, 0)
    # L1 C/A of GPS 5 (sig 0) and L2 CL (sig 4); flags: healthy, pr used, cr used, cr corrections used
    fl = 1 | (1 << 3) | (1 << 4) | (1 << 7)
    s1 = struct.pack("<BBBBhBBBBH4x", 0, 5, 0, 0, -7, 44, 7, 4, 8, fl)
    s2 = struct.pack("<BBBBhBBBBH4x", 0, 5, 4, 0, 3, 31, 5, 4, 8, 1 << 8)
    d = ubx.parse_nav_sig(head + s1 + s2)
    assert (d["itow"], d["num_sigs"]) == (456000, 2)
    a, b = d["sig_data"]
    assert (a["sig_id"], a["cno"], a["pr_res"], a["quality_ind"], a["corr_source"], a["iono_model"]) == (0, 44, -7, 7, 4, 8)
    assert a["sig_flags"]["health"] == 1 and a["sig_flags"]["pr_used"] and a["sig_flags"]["cr_used"]
    assert a["sig_flags"]["cr_corr_used"] and not a["sig_flags"]["do_corr_used"]
    assert (b["sig_id"], b["cno"]) == (4, 31) and b["sig_flags"]["do_corr_used"] and not b["sig_flags"]["pr_used"]


def test_nav_sat_sig_truncated():
    with pytest.raises(ValueError):
        ubx.parse_nav_sat(_sat_payload()[:-1])
    with pytest.raises(ValueError):
        ubx.parse_nav_sig(struct.pack("<IBBH", 0, 0, 1, 0))


def test_receiver_config_has_sat_sig_and_fits_uart():
    keys = dict(ubx.receiver_config())
    assert keys[ubx.CFG_MSGOUT_UBX_NAV_SAT_UART1] == 1 and keys[ubx.CFG_MSGOUT_UBX_NAV_SIG_UART1] == 1
    assert ubx.key_size(ubx.CFG_MSGOUT_UBX_NAV_SAT_UART1) == 1 and ubx.key_size(ubx.CFG_MSGOUT_UBX_NAV_SIG_UART1) == 1
    # Worst case per 2 Hz epoch: 40 SVs, 120 signals, plus PVT + HPPOSLLH, 8 bytes framing each.
    epoch = (8 + 92) + (8 + 36) + (8 + 8 + 12 * 40) + (8 + 8 + 16 * 120)
    assert epoch * 2 < 0.5 * 115200 / 10  # < half of the UART (10 bits per byte)


def test_stream_parser_mixed_with_sat():
    pvt = ubx.frame(ubx.CLS_NAV, ubx.ID_NAV_PVT, bytes(92))
    sat = ubx.frame(ubx.CLS_NAV, ubx.ID_NAV_SAT, _sat_payload())
    p = ubx.UbxStreamParser()
    got = p.feed(b"$GPGGA,junk\r\n" + pvt + sat[:10]) + p.feed(sat[10:])
    assert [m for _, m, _ in got] == [ubx.ID_NAV_PVT, ubx.ID_NAV_SAT]
