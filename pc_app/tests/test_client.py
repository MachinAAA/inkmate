import tempfile
from pathlib import Path

import pytest

from pc_app.mock_device import MockInkMateDevice, MockSerial
from pc_app.protocol import PAGE_BYTES
from pc_app.transport import DeviceError, InkMateClient


@pytest.fixture()
def client():
    dev = MockInkMateDevice()
    ser = MockSerial(dev, chunk_size=53)  # heavily fragmented replies
    c = InkMateClient(ser, is_mock=True, retries=3)
    yield c, dev
    c.close()


def test_ping_and_status(client):
    c, dev = client
    assert c.ping() == "InkMate-1.0"
    st = c.get_status()
    assert st.sd_ok == 1 and st.battery_mv == 3980


def test_push_pages_and_show_and_clear(client):
    c, dev = client
    pages = [bytes([i % 251]) * PAGE_BYTES for i in range(3)]
    n = c.push_pages(pages, show_slot=2)
    assert n == 3
    assert dev.page_count == 3 and dev.current_page == 2
    assert dev.pages[1] == pages[1]
    # Shrink to 1 page -> stale slots cleaned in mock just like firmware
    c.push_pages([pages[0]], show_slot=0)
    assert dev.page_count == 1 and 1 not in dev.pages
    c.clear_pages()
    assert dev.page_count == 0


def test_pomodoro_and_time(client):
    c, dev = client
    c.sync_time(1767200000)
    assert dev.synced_ts == 1767200000
    c.pomodoro(1, 45)
    assert dev.pomo_state == 1 and dev.pomo_min == 45
    with pytest.raises(DeviceError):
        c.pomodoro(3, 120)  # >99 rejected


def test_rec_list_download_rename_delete(client):
    c, dev = client
    files = c.rec_list()
    assert len(files) == 2
    assert files[0].duration_text == "00:02"
    assert files[1].size > 44

    # Test multi-page list pagination (>24 entries)
    for i in range(30):
        dev.files[f"REC_1{i:05d}.wav"] = b"x" * 100
    dev.names_order = sorted(dev.files.keys())
    all_files = c.rec_list()
    assert len(all_files) == len(dev.files)

    tmp = Path(tempfile.mkdtemp())
    out = tmp / "test.wav"
    written = c.rec_read("REC_000002.wav", str(out))
    assert written == dev.files["REC_000002.wav"].__len__()
    assert out.read_bytes() == dev.files["REC_000002.wav"]
    assert written % 1024 != 0 or written == 1024  # non-aligned size exercised chunk loop

    c.rec_rename("REC_000002.wav", "meeting_01.wav")
    assert "meeting_01.wav" in dev.files
    with pytest.raises(DeviceError):
        c.rec_rename("REC_000001.wav", "meeting_01.wav")  # exists
    with pytest.raises(DeviceError):
        c.rec_rename("REC_000001.wav", "bad name.wav")  # invalid char

    c.rec_delete("meeting_01.wav")
    assert "meeting_01.wav" not in dev.files
