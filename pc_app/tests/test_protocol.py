import struct

import pytest

from pc_app.protocol import (
    CMD_GET_STATUS,
    MAX_PAYLOAD,
    PAGE_BYTES,
    ST_NAME_EXISTS,
    ST_OK,
    FrameParser,
    StatusInfo,
    crc16_ccitt_false,
    pack_frame,
)


def test_crc16_known_vector():
    # CRC-16/CCITT-FALSE("123456789") = 0x29B1
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    assert crc16_ccitt_false(b"") == 0xFFFF


def test_pack_and_parse_roundtrip_fragmented():
    frame = pack_frame(0x31, b"\x00\x01\x02")
    assert frame[:2] == b"\xAA\x55"
    length = struct.unpack_from("<H", frame, 2)[0]
    assert length == 4

    p = FrameParser()
    out = []
    stream = b"\x99\xAA" + frame[:3] + frame[3:] + b"\xAA" + b"\x00" + pack_frame(0x02)
    for b in stream:
        out.extend(p.feed(bytes([b])))
    assert (0x31, b"\x00\x01\x02") in out
    assert any(cmd == 0x02 for cmd, _ in out)


def test_bad_crc_dropped_and_resync():
    good = pack_frame(0x01, b"hi")
    bad = bytearray(pack_frame(0x01, b"hi"))
    bad[-1] ^= 0xFF
    p = FrameParser()
    out = p.feed(bytes(bad) + b"\xAA\x55\xFF\xFF" + good)
    assert out == [(0x01, b"hi")]


def test_status_info_unpack():
    d = bytearray(52)
    struct.pack_into("<H", d, 0, 4050)
    struct.pack_into("<H", d, 2, 2950)
    d[4] = 1
    d[6] = 1
    d[7] = 1
    struct.pack_into("<I", d, 8, 12345)
    d[13] = 3
    d[14] = 2
    d[15] = 25
    struct.pack_into("<I", d, 16, 125)
    d[26:34] = b"REC_1.wa"
    s = StatusInfo.from_payload(bytes(d))
    assert s.battery_mv == 4050 and s.on_usb is True
    assert s.sd_free_mb == 12345 and s.page_count == 3 and s.pomo_rem_sec == 125
    assert "充电中" in s.summary_text()
