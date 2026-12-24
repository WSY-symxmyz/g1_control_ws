"""Link, clock, gating and frozen-frame tests. Loopback only."""
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from g1_xr_teleop import quest_link as link
from g1_xr_teleop.operator_frame import OperatorFrame
from g1_xr_teleop.world_input import IdentityClock, UdpInput, WorldStream

KEY = bytes(range(32))
ROOT = Path(__file__).resolve().parents[3] / "android/g1_quest_reader"
ALL = 255


def sample(seq=1, t=None, grips=(0., 0.), buttons=0, flags=ALL, gen=1, stops=0, head=None,
           left=(-.2, 1.1, -.35), right=(.2, 1.1, -.35), head_rot=None, rot=None):
    t = time.monotonic() if t is None else t
    ns = int(t * 1e9)
    q = (0., 0., 0., 1.) if rot is None else tuple(rot.as_quat())
    hq = (0., 0., 0., 1.) if head_rot is None else tuple(head_rot.as_quat())
    return link.Sample(seq, ns, ns, ns, (0,) * 4, gen, stops, flags, buttons,
                       (*(head or (0., 1.6, 0.)), *hq), (*left, *q), (*right, *q),
                       (0., 0., 0., grips[0]), (0., 0., 0., grips[1]))


class Feed:
    """Drive a WorldStream on a synthetic 72 Hz clock."""

    def __init__(self, absolute=True, **kw):
        self.log = []
        self.s = WorldStream(absolute, log=self.log.append, **kw)
        self.t = time.monotonic()
        self.n = 0

    def send(self, count=1, dt=1/72, clock=IdentityClock, new=False, **kw):
        for _ in range(count):
            self.t += dt
            self.n += 1
            self.s.accept(sample(self.n, self.t, **kw), int(self.t * 1e9), clock, new)
        return self.read()

    def read(self):
        return self.s.read(self.t)

    def calibrate(self, **kw):
        self.send(5, **kw)
        self.send(80, buttons=link.BUTTON_X, **kw)
        self.send(2, **kw)
        assert self.s.operator.calibrated, self.log


def test_layout_and_authentication():
    s = sample(7, grips=(.5, .25))
    body = link.pack_sample(s)
    assert len(body) == 188
    back = link.unpack_sample(body, 7)
    assert back.sample_ns == s.sample_ns and back.lhand[3] == .5
    head = link.HEADER.pack(b"G1QL", 1, link.POSE, 0, 9, 7)
    packet = link.seal(KEY, head, body)
    assert link.unseal(KEY, packet) == body
    for i in (5, 10, 20, 30, 60):
        bad = bytearray(packet)
        bad[i] ^= 1
        assert link.unseal(KEY, bytes(bad)) is None
    assert link.unseal(bytes(32), packet) is None


def test_clock_uses_lowest_rtt():
    c = link.Clock()
    rng = np.random.default_rng(1)
    true = 123_456_789_000
    t = 10**12
    for _ in range(300):
        up, down = rng.exponential(5e6, 2) + 1e6
        t += 14_000_000
        c.add(t + true, int(t + up), int(t + up) + 50_000, int(t + up + 50_000 + down) + true)
    assert c.synced and abs(c.offset - true) <= c.rtt / 2 < 3e6
    assert not link.Clock().synced


def test_delayed_burst_is_not_fresh():
    f = Feed(absolute=False)
    assert f.send(3).motion_ready
    # Captured earlier, delivered now.
    old = f.t
    f.t += .4
    f.n += 1
    f.s.accept(sample(f.n, old + .01), int(f.t * 1e9), IdentityClock)
    assert not f.read().motion_ready
    assert f.s.faults["input older than timeout"] == 1


@pytest.mark.parametrize("fault", [
    dict(flags=ALL & ~link.FOCUSED), dict(flags=ALL & ~link.LEFT_VALID), dict(gen=2),
    dict(buttons=link.BUTTON_A), dict(stops=1), dict(head=(0., 1.6, .5)),
    dict(left=(float("nan"), 1., 0.)), dict(left=(-.2, 1.6, -.35)), dict(new=True)])
def test_fault_latches_until_release(fault):
    f = Feed(absolute=False)
    f.send(3)
    assert f.send(3, grips=(1., 1.)).motion_ready
    assert not f.send(1, grips=(1., 1.), **fault).motion_ready
    keep = {k: v for k, v in fault.items() if k in ("gen", "stops")}
    assert not f.send(5, grips=(1., 1.), **keep).motion_ready
    assert f.send(2, **keep).motion_ready


def test_untracked_controller_is_tolerated_briefly():
    f = Feed(absolute=False)
    f.send(3)
    lost = ALL & ~link.LEFT_TRACKED
    assert f.send(10, flags=lost, grips=(1., 0.)).motion_ready
    assert not f.send(20, flags=lost, grips=(1., 0.)).motion_ready


def test_absolute_needs_calibration_and_reports_reason():
    f = Feed()
    frame = f.send(5)
    assert not frame.motion_ready and "Hold left X" in frame.note
    f.calibrate()
    frame = f.send(1)
    assert frame.motion_ready
    np.testing.assert_allclose(frame.left_wrist_pose[:3, 3], [.343, .2, .095], atol=1e-6)
    np.testing.assert_allclose(frame.right_wrist_pose[:3, 3], [.343, -.2, .095], atol=1e-6)
    np.testing.assert_allclose(frame.left_wrist_pose[:3, :3], np.eye(3), atol=1e-6)
    f.send(1, gen=2)
    assert not f.s.operator.calibrated


def test_operator_is_told_once_after_moving_away():
    f = Feed()
    f.calibrate()
    ref = f.send(1, grips=(1., 1.))
    at = [0., 0.]

    def walk(x, z, hold):                 # A jump would clear the calibration
        start = list(at)
        for i in range(20):
            at[:] = [a + (b - a) * (i + 1) / 20 for a, b in zip(start, (x, z))]
            f.send(1, grips=(1., 1.), head=(at[0], 1.6, at[1]))
        return f.send(hold, grips=(1., 1.), head=(at[0], 1.6, at[1]))

    def moved():
        return [x for x in f.log if x.startswith("Head moved")]
    walk(0., -.05, 200)
    walk(0., -.17, 30)                    # A short look is ignored
    walk(0., 0., 20)
    assert not moved()
    frame = walk(0., -.17, 300)
    assert len(moved()) == 1 and "17 cm forward" in moved()[0]
    np.testing.assert_allclose(frame.left_wrist_pose, ref.left_wrist_pose)
    walk(0., 0., 20)
    walk(.15, 0., 300)
    assert len(moved()) == 2 and "15 cm right" in moved()[1]


@pytest.mark.parametrize("absolute", [True, False])
def test_head_motion_does_not_move_targets(absolute):
    f = Feed(absolute)
    f.calibrate()
    f.send(3)
    ref = f.send(1, grips=(1., 1.))
    errors = []
    for i in range(200):
        a = np.sin(i / 20)
        head_rot = Rotation.from_euler("yxz", [40 * a, 30 * a, 15 * a], degrees=True)
        frame = f.send(1, grips=(1., 1.), head=(.1 * a, 1.6 + .05 * a, .12 * a), head_rot=head_rot)
        assert frame.motion_ready
        for x, y in ((frame.left_wrist_pose, ref.left_wrist_pose),
                     (frame.right_wrist_pose, ref.right_wrist_pose)):
            errors.append(np.abs(x - y).max())
    assert max(errors) < 1e-9


def test_original_head_relative_mapping_is_preserved():
    from g1_xr_teleop.native_input import parse_packet
    f = Feed(False, head_relative=True)
    frame = f.send(3, head=(0., 0., 0.), left=(-.2, -.1, -.45), right=(.2, -.1, -.45))
    line = ("l:1 0 0 -0.2 0 1 0 -0.1 0 0 1 -0.45 0 0 0 1 |r:1 0 0 0.2 0 1 0 -0.1 0 0 1 -0.45 0 0 0 1 &"
            "R,rightJS 0 0,rightTrig 0,rightGrip 0,L,leftJS 0 0,leftTrig 0,leftGrip 0")
    old = parse_packet(line)
    np.testing.assert_allclose(frame.left_wrist_pose, old.left_wrist_pose, atol=1e-6)
    np.testing.assert_allclose(frame.right_wrist_pose, old.right_wrist_pose, atol=1e-6)


@pytest.mark.parametrize("yaw", [0., 70., -160.])
def test_axes_signs_and_tool_tilt(yaw):
    """Forward, left and up stay correct for any room heading and handle tilt."""
    turn = Rotation.from_euler("y", yaw, degrees=True)
    tilt = turn * Rotation.from_euler("x", -50, degrees=True)
    origin = np.array([1., 1.6, 2.])

    def place(offset):
        return tuple(origin + turn.apply(offset))
    base = dict(head=tuple(origin), head_rot=turn, rot=tilt)
    f = Feed()
    l0, r0 = (-.2, -.5, -.35), (.2, -.5, -.35)
    f.calibrate(left=place(l0), right=place(r0), **base)
    ref = f.send(1, left=place(l0), right=place(r0), **base)
    np.testing.assert_allclose(ref.left_wrist_pose[:3, :3], np.eye(3), atol=1e-6)
    for move, expected in (((0, 0, -.05), (.05, 0, 0)), ((-.05, 0, 0), (0, .05, 0)),
                           ((0, .05, 0), (0, 0, .05))):
        now = f.send(1, left=place(np.add(l0, move)), right=place(r0), **base)
        np.testing.assert_allclose(now.left_wrist_pose[:3, 3] - ref.left_wrist_pose[:3, 3],
                                   expected, atol=1e-6)
        np.testing.assert_allclose(now.right_wrist_pose, ref.right_wrist_pose, atol=1e-6)
    # Pitch the handle nose up by 20 degrees: robot x axis must rise.
    up = dict(base, rot=turn * Rotation.from_euler("x", 20, degrees=True) * turn.inv() * tilt)
    now = f.send(1, left=place(l0), right=place(r0), **up)
    assert now.left_wrist_pose[2, 0] == pytest.approx(np.sin(np.radians(20)), abs=1e-6)


@pytest.mark.parametrize("bad", [
    dict(left=(.2, 1.1, -.35), right=(-.2, 1.1, -.35)), dict(left=(-.2, 1.4, -.35)),
    dict(left=(-.2, 1.1, .3), right=(.2, 1.1, .3)),
    dict(head_rot=Rotation.from_euler("x", -60, degrees=True))])
def test_calibration_rejects_wrong_posture(bad):
    f = Feed()
    f.send(3, **bad)
    f.send(80, buttons=link.BUTTON_X, **bad)
    assert not f.s.operator.calibrated and any("rejected" in x for x in f.log)


def test_calibration_rejects_motion_and_pressed_grip():
    o = OperatorFrame()
    eye = [np.eye(4)] * 20
    left = [np.eye(4) for _ in range(20)]
    for i, p in enumerate(left):
        p[0, 3] = i * .002
    with pytest.raises(ValueError, match="still"):
        o.calibrate(eye, left, eye)
    f = Feed()
    f.send(3)
    f.send(90, buttons=link.BUTTON_X, grips=(1., 0.))
    assert not f.s.operator.calibrated


# --- Real C++ sender against the Python receiver --------------------------------

@pytest.fixture(scope="module")
def sender(tmp_path_factory):
    if not shutil.which("g++") or not ROOT.is_dir():
        pytest.skip("host compiler or APK source unavailable")
    out = tmp_path_factory.mktemp("link")
    mono = ROOT / "third_party/monocypher"
    subprocess.run(["gcc", "-O2", "-c", str(mono / "monocypher.c"), "-o", str(out / "m.o")], check=True)
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{ROOT}/app/src",
                    f"-I{mono}", str(ROOT / "test_sender.cpp"), str(out / "m.o"), "-pthread",
                    "-o", str(out / "sender")], check=True)
    return out / "sender"


class Rig:
    def __init__(self, sender, absolute=False, key=KEY, port=0, sender_port=None, seconds=30, **kw):
        self.log = []
        self.source = UdpInput(WorldStream(absolute, log=self.log.append), port, KEY,
                               log=self.log.append, **kw)
        self.sender = sender
        self.key = key
        self.port = sender_port or self.source.receiver.port
        self.process = self.launch(seconds)

    def launch(self, seconds=30):
        return subprocess.Popen([str(self.sender), self.key.hex(), str(self.port), str(seconds),
                                 "127.0.0.1"], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def set(self, gl=0, gr=0, trig=0, buttons=0, dy=0, yaw=0, flags=-1, gen=1):
        self.process.stdin.write(f"{gl} {gr} {trig} {buttons} {dy} {yaw} {flags} {gen}\n")
        self.process.stdin.flush()

    def wait(self, ready, timeout=4):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            frame = self.source.get_frame()
            if frame.motion_ready == ready:
                return frame
            time.sleep(.005)
        raise AssertionError((ready, self.source.debug_snapshot(), self.log))

    def close(self):
        self.process.kill()
        self.process.wait()
        self.process.stdin.close()
        self.source.close()


@pytest.fixture
def rig(sender):
    made = []

    def make(**kw):
        made.append(Rig(sender, **kw))
        return made[-1]
    yield make
    for r in made:
        r.close()


def test_cpp_interop_control_stop_and_restart(rig, tmp_path):
    r = rig(trace=tmp_path / "packets.csv")
    r.wait(True)
    r.set(1, 0, .5)
    time.sleep(.1)
    frame = r.wait(True)
    assert frame.controller.left_squeeze == 1. and frame.controller.left_trigger == pytest.approx(5.)
    time.sleep(.5)
    data = r.source.debug_snapshot()
    assert data["lost"] == data["rejected"] == 0 and data["age_ms"] < 40 and data["rtt_ms"] < 20
    r.set(1, 0, 0, 1)
    r.wait(False)
    r.set(1, 0)
    time.sleep(.15)
    assert not r.source.get_frame().motion_ready
    r.set()
    r.wait(True)
    # Losing focus repeats a stopped state and never a usable pose.
    r.set(1, 0, flags=0)
    r.wait(False)
    r.set()
    r.wait(True)
    # The app restarts with the grip already pressed.
    r.process.kill()
    r.wait(False, 1)
    r.process.wait()
    r.process = r.launch()
    r.set(1, 1)
    time.sleep(1)
    assert r.source.receiver.stats["sessions"] == 2 and not r.source.get_frame().motion_ready
    r.set()
    r.wait(True)
    r.source.close()
    assert len((tmp_path / "packets.csv").read_text().splitlines()) > 50


def test_wrong_key_gets_no_session(rig):
    r = rig(key=bytes(32))
    time.sleep(.8)
    s = r.source.receiver.stats
    assert s["unpaired"] >= 1 and s["packets"] == s["sessions"] == 0


class Proxy:
    """Bidirectional UDP impairment between the C++ sender and the receiver."""

    def __init__(self, target, impair):
        import threading
        self.front = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.front.bind(("127.0.0.1", 0))
        self.back = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.back.bind(("127.0.0.1", 0))
        self.port = self.front.getsockname()[1]
        self.target, self.impair = target, impair
        self.client = None
        self.captured = []
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        import heapq
        import select
        queue, n = [], 0
        while self.running:
            for s in select.select([self.front, self.back], [], [], .002)[0]:
                data, address = s.recvfrom(512)
                up = s is self.front
                if up:
                    self.client = address
                    self.captured.append(data)
                for delay in self.impair(up, data):
                    n += 1
                    heapq.heappush(queue, (time.monotonic() + delay, n, up, data))
            while queue and queue[0][0] <= time.monotonic():
                _, _, up, data = heapq.heappop(queue)
                if up:
                    self.back.sendto(data, ("127.0.0.1", self.target))
                elif self.client:
                    self.front.sendto(data, self.client)

    def close(self):
        self.running = False
        self.thread.join()
        self.front.close()
        self.back.close()


def test_loss_reorder_duplicate_and_replay(sender):
    source = UdpInput(WorldStream(False), 0, KEY, log=lambda t: None)
    rng = np.random.default_rng(3)

    def impair(up, data):
        if up and data[5] == link.POSE:
            if rng.random() < .05:
                return []
            return [rng.uniform(0, .03)] * (2 if rng.random() < .05 else 1)
        return [.001]
    proxy = Proxy(source.receiver.port, impair)
    process = subprocess.Popen([str(sender), KEY.hex(), str(proxy.port), "20", "127.0.0.1"],
                               stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
    try:
        time.sleep(2.5)
        stats = source.receiver.stats
        assert stats["lost"] > 0 and stats["late"] > 0 and stats["rejected"] == 0
        assert source.get_frame().motion_ready and not source.stream.faults
        # Replay of everything seen, including hellos, must not gain or disturb a session.
        seen = source.receiver.session.seq
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as attacker:
            for data in list(proxy.captured):
                attacker.sendto(data, ("127.0.0.1", source.receiver.port))
        time.sleep(.3)
        assert stats["sessions"] == 1 and source.receiver.session.seq > seen
        assert source.get_frame().motion_ready and not source.stream.faults
    finally:
        process.kill()
        process.wait()
        process.stdin.close()
        proxy.close()
        source.close()


@pytest.mark.parametrize("stall,stops", [(.15, False), (.6, True)])
def test_radio_stall(sender, stall, stops):
    """Hold back both directions, then release the backlog as one burst."""
    source = UdpInput(WorldStream(False), 0, KEY, log=lambda t: None)
    window = [np.inf, np.inf]

    def impair(up, data):
        now = time.monotonic()
        return [window[1] - now if window[0] <= now < window[1] else .001]
    proxy = Proxy(source.receiver.port, impair)
    process = subprocess.Popen([str(sender), KEY.hex(), str(proxy.port), "20", "127.0.0.1"],
                               stdin=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        time.sleep(1.)
        assert source.get_frame().motion_ready
        process.stdin.write("1 0 0 0 0 0 -1 1\n")
        process.stdin.flush()
        time.sleep(.2)
        start = time.monotonic()
        window[:] = start, start + stall
        while time.monotonic() < start + stall + .3:
            source.get_frame()
            time.sleep(.01)
        assert source.get_frame().motion_ready != stops
        assert ("input older than timeout" in source.stream.faults) == stops
    finally:
        process.kill()
        process.wait()
        process.stdin.close()
        proxy.close()
        source.close()


def test_haptic_events_reach_the_headset(sender):
    source = UdpInput(WorldStream(False), 0, KEY, log=lambda t: None)
    process = subprocess.Popen([str(sender), KEY.hex(), str(source.receiver.port), "10", "127.0.0.1"],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        time.sleep(.8)
        source.notify("engaged", (True, False))
        assert process.stdout.readline().split() == ["haptic", "1", "1", "1"]
        source.notify("warning", (False, True))
        assert process.stdout.readline().split() == ["haptic", "2", "3", "2"]
        # Losing focus while gripping reports a stop on both hands.
        process.stdin.write("1 0 0 0 0 0 -1 1\n")
        process.stdin.flush()
        time.sleep(.2)
        process.stdin.write("1 0 0 0 0 0 0 1\n")
        process.stdin.flush()
        assert process.stdout.readline().split()[2:] == ["4", "3"]
    finally:
        process.kill()
        process.wait()
        process.stdin.close()
        process.stdout.close()
        source.close()
