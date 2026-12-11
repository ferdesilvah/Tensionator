"""Headless dashboard tests against the simulated rig (no hardware needed).

    python tests/test_dashboard.py      (or: pytest tests/)
"""
from __future__ import annotations

import csv
import queue
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "dashboard"))
from rig_dashboard import DRUM_RADIUS_MM, CsvLogger, Link, envelope, reff_for_rope  # noqa: E402
from rig_protocol import ParseError, command, frame, parse_sample, split_line  # noqa: E402


def test_protocol_roundtrip_and_rejects_bad_lines():
    line = frame("D,1000,5,123.45,246900,1.2345,0.0100,HOLD,500.0,NONE")
    s = parse_sample(split_line(line))
    assert s.force == 123.45 and s.mode == "HOLD" and s.seq == 5
    for bad in (line[:-4] + "\n", line.replace("123.45", "923.45"), "garbage"):
        try:
            split_line(bad)
        except ParseError:
            continue
        raise AssertionError(f"accepted bad line {bad!r}")
    assert command("HOLD 500 20").endswith(b"\n")


def test_heartbeat_line_parses_nan_force():
    s = parse_sample(split_line(frame("D,100,0,nan,0,1.2345,0.0000,BENCH,0.0,NONE")))
    assert np.isnan(s.force) and s.mode == "BENCH"


def test_envelope_keeps_spikes():
    x = np.arange(100_000.0)
    y = np.zeros_like(x)
    y[54_321] = 999
    _, (ye,) = envelope(x, [y])
    assert ye.max() == 999 and len(ye) <= 3000


def test_link_reconnects_and_keeps_logging():
    with tempfile.TemporaryDirectory() as tmp:
        q: queue.Queue = queue.Queue()
        lg = CsvLogger()
        link = Link(q, lg, sim_drop=3.0)
        link.start()
        link.connect("SIM")
        t0 = time.time()
        while not link.connected and time.time() - t0 < 5:
            time.sleep(0.05)
        path = lg.start(Path(tmp), "selftest", {"k": "v"})
        assert link.send("HOLD 300 100")
        statuses, acks = [], []
        end = time.time() + 8
        while time.time() < end:
            try:
                kind, _t, p = q.get(timeout=0.2)
            except queue.Empty:
                continue
            if kind == "status":
                statuses.append(p)
            elif kind == "ack":
                acks.append(p)
        lg.stop()
        link.shutdown()
        time.sleep(0.3)
        with open(path) as f:
            rows = list(csv.reader(f))
        assert ["HOLD"] in acks
        assert any("reconnecting" in s for s in statuses)
        assert sum(s == "connected SIM" for s in statuses) >= 2
        assert len(rows) - 1 >= 50
        assert link.bad_lines == 0


def test_run_event_reaches_a_recording_started_after_it():
    # Auto-record opens the files after the command is sent, so the device's RUN reply (the
    # OLED timer's zero, needed to line video up with samples) can arrive first.
    with tempfile.TemporaryDirectory() as tmp:
        q: queue.Queue = queue.Queue()
        lg = CsvLogger()
        link = Link(q, lg)
        link.start()
        link.connect("SIM")
        t0 = time.time()
        while not link.connected and time.time() - t0 < 5:
            time.sleep(0.05)
        assert link.send("RAMP 30")
        end = time.time() + 3
        while lg.last_run is None and time.time() < end:
            time.sleep(0.05)
        path = lg.start(Path(tmp), "runtest", {})
        lg.stop()
        link.send("STOP")
        link.shutdown()
        with open(path.with_name(path.stem + "_events.csv")) as f:
            events = list(csv.reader(f))
        run = [e for e in events if e[2] == "DEV" and e[3].startswith("RUN,")]
        assert len(run) == 1 and run[0][3].split(",")[1] == "RAMP"


def test_timer_reset_mid_test_moves_the_run_zero():
    # TRESET during a test restarts the OLED timer; the new RUN event's t0 must replace the
    # old one, or samples would no longer line up with the time on the screen.
    q: queue.Queue = queue.Queue()
    lg = CsvLogger()
    link = Link(q, lg)
    link.start()
    link.connect("SIM")
    t0 = time.time()
    while not link.connected and time.time() - t0 < 5:
        time.sleep(0.05)
    try:
        assert link.send("RAMP 30")
        end = time.time() + 3
        while lg.last_run is None and time.time() < end:
            time.sleep(0.05)
        assert lg.last_run is not None
        first = lg.last_run
        time.sleep(0.2)
        assert link.send("TRESET")
        end = time.time() + 3
        while lg.last_run == first and time.time() < end:
            time.sleep(0.05)
        old_t0 = int(first[1].split(",")[2])
        new_t0 = int(lg.last_run[1].split(",")[2])
        assert lg.last_run[1].split(",")[1] == "RAMP" and new_t0 > old_t0
    finally:
        link.send("STOP")
        link.shutdown()



def test_reff_for_rope():
    assert abs(DRUM_RADIUS_MM - 11.2395) < 1e-9
    assert abs(reff_for_rope(0.8) - 11.6395) < 1e-9
    for bad in (0.0, -1.0, 10.0):
        try:
            reff_for_rope(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted rope diameter {bad}")


def test_sim_accepts_and_reports_reff():
    q: queue.Queue = queue.Queue()
    link = Link(q, CsvLogger())
    link.start()
    link.connect("SIM")
    t0 = time.time()
    while not link.connected and time.time() - t0 < 5:
        time.sleep(0.05)
    try:
        assert link.send("SET reff 11.6395") and link.send("GET")
        end, got = time.time() + 3, None
        while got is None and time.time() < end:
            try:
                kind, _t, payload = q.get(timeout=0.1)
            except queue.Empty:
                continue
            if kind == "param" and payload[0] == "reff":
                got = float(payload[1])
        assert got == 11.6395
    finally:
        link.shutdown()



def test_sim_ramp_ends_only_after_rope_reads_zero_for_2s():
    from rig_sim import SimDevice
    dev = SimDevice(rate_hz=50)
    dev.slack, dev.break_at = 0.0, 30.0       # loads at once, snaps at 30 N
    dev.write(b"RAMP 120\n")
    buf, snapped, broke = b"", None, None
    end = time.time() + 8
    while broke is None and time.time() < end:
        buf += dev.read(dev.in_waiting or 1)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            f = split_line(line.decode() + "\n")
            if f[0] == "D" and snapped is None and dev.broken:
                snapped = time.time()
                assert f[7] == "RAMP"            # still running right after the snap
            if f[0] == "E" and f[2] == "BREAK":
                broke = time.time()
    assert snapped is not None and broke is not None
    assert 1.7 < broke - snapped < 3.0, broke - snapped


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok ", name)
    print("all tests passed")
