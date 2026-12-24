"""Safety gating of tracking-space input, independent of its transport."""
import base64
from collections import deque
import subprocess
import threading
import time

import numpy as np

from . import quest_link as link
from .native_input import READERS, device
from .operator_frame import OperatorFrame
from .teleop_types import ControllerInput, XRFrame

FRAME_TAG = "G1QuestFrame"
VALID = link.HEAD_VALID | link.LEFT_VALID | link.RIGHT_VALID
TRACKED = link.HEAD_TRACKED | link.LEFT_TRACKED | link.RIGHT_TRACKED


class WorldStream:
    """Latest-sample filter. Any fault latches until both grips are released.

    Freshness uses headset capture time on the PC clock. A burst of delayed
    packets therefore cannot look fresh just because it arrived now.
    """
    CALIBRATION_HOLD = 1.0
    UNTRACKED_LIMIT = .3
    MOVED_LIMIT = .10       # m of head displacement that offsets the hands noticeably

    def __init__(self, absolute, timeout=.25, neutral=(.343, 0., .095), head_relative=False,
                 log=lambda text: None, notify=lambda kind, sides: None, wear=None):
        self.notify = notify
        self.absolute, self.timeout, self.log = absolute, timeout, log
        self.head_relative = head_relative
        self.operator = OperatorFrame(neutral, wear)
        self.lock = threading.Lock()
        self.frame = XRFrame()
        self.armed = self.gripped = False
        self.stamp = self.tracked_at = 0.
        self.sample = self.poses = None
        self.count = self.bad = 0
        self.faults = {}
        self.error = "waiting for Quest"
        self.window = deque()
        self.hold_since = None
        self.hold_done = False
        self.moved_since = None
        self.moved_told = False

    def disarm(self, reason):
        if self.armed:
            self.faults[reason] = self.faults.get(reason, 0) + 1
            self.log("Input stopped: " + reason)
            if self.gripped:
                self.notify("stop", (True, True))
        self.armed = False
        self.error = reason

    def accept(self, sample, rx_ns, clock, new_session=False):
        with self.lock:
            try:
                self._accept(sample, rx_ns, clock, new_session)
            except (ValueError, OverflowError) as exc:
                self.bad += 1
                self.disarm(str(exc))

    def _accept(self, s, rx_ns, clock, new_session):
        previous, self.sample = self.sample, s
        last_poses, self.poses = self.poses, None
        if new_session:
            self.disarm("new Quest session")
            self.window.clear()
            if previous is not None:
                self.operator.clear("Quest restarted. Calibrate again")
        elif previous is not None:
            if s.space_generation != previous.space_generation:
                self.operator.clear("Tracking space changed. Calibrate again")
                raise ValueError("tracking space changed")
            if s.stop_count != previous.stop_count:
                self.disarm("right A")
        if not s.flags & link.FOCUSED:
            self.window.clear()
            raise ValueError("Quest app not focused")
        if s.flags & VALID != VALID:
            self.window.clear()
            raise ValueError("controller or head pose invalid")
        if not clock.synced:
            raise ValueError("clock not synchronized")
        poses = [link.matrix(p) for p in (s.head, s.left, s.right)]
        if any(p is None for p in poses):
            raise ValueError("invalid pose")
        analog = (*s.lhand, *s.rhand)
        if not np.isfinite(analog).all() or not all(
                (-1.001 if i % 4 < 2 else -.001) <= v <= 1.001 for i, v in enumerate(analog)):
            raise ValueError("invalid analog input")
        captured = (s.sample_ns - clock.offset) * 1e-9
        gap = captured - self.stamp
        if last_poses is not None and 0 < gap < .5:
            moved = [np.linalg.norm(a[:3, 3] - b[:3, 3]) for a, b in zip(poses, last_poses)]
            if moved[0] > .08 + 3 * gap:
                self.operator.clear("Tracking jumped. Calibrate again")
                raise ValueError("head tracking jumped")
            if max(moved[1:]) > .12 + 6 * gap:
                self.poses = poses
                self.stamp = captured
                raise ValueError("controller tracking jumped")
        if s.flags & TRACKED == TRACKED:
            self.tracked_at = captured
        elif captured - self.tracked_at > self.UNTRACKED_LIMIT:
            self.poses, self.stamp = poses, captured
            raise ValueError("controller out of camera view")
        if self.count and gap > self.timeout:
            self.disarm("input gap")
        self.poses, self.stamp = poses, captured
        self.count += 1
        b = s.buttons
        c = ControllerInput(
            left_thumbstick=list(s.lhand[:2]), right_thumbstick=list(s.rhand[:2]),
            left_thumbstick_pressed=bool(b & link.BUTTON_LSTICK),
            right_thumbstick_pressed=bool(b & link.BUTTON_RSTICK),
            left_trigger=10 * (1 - s.lhand[2]), right_trigger=10 * (1 - s.rhand[2]),
            left_squeeze=s.lhand[3], right_squeeze=s.rhand[3],
            right_a_button=bool(b & link.BUTTON_A), right_b_button=bool(b & link.BUTTON_B),
            left_x_button=bool(b & link.BUTTON_X), left_y_button=bool(b & link.BUTTON_Y))
        neutral = max(s.lhand[3], s.rhand[3]) < .1
        self.gripped = not neutral
        self._calibration(s, captured, neutral)
        self._head_moved(captured)
        if c.right_a_button:
            self.disarm("right A")
        elif neutral and not self.armed and time.monotonic() - captured <= self.timeout:
            if not self.absolute and self.operator.yaw is None and not self.head_relative:
                self.operator.set_heading(poses[0])
                self.log("Relative mode heading captured from the head. Hold left X to redo it")
            self.armed = True
            self.error = ""
        self.frame = XRFrame(motion_ready=True, controller=c)

    def _head_moved(self, now):
        """Tell the operator once that the body left the calibrated place. Targets are unchanged."""
        shift = self.operator.head_shift(self.poses[0])
        distance = 0. if shift is None else float(np.hypot(*shift))
        if distance < .7 * self.MOVED_LIMIT:
            self.moved_since, self.moved_told = None, False
        elif distance > self.MOVED_LIMIT and not self.moved_told:
            self.moved_since = self.moved_since or now
            if now - self.moved_since > 1.:
                self.moved_told = True
                words = [f"{abs(v) * 100:.0f} cm {pair[int(v < 0)]}" for v, pair in
                         zip(shift, (("forward", "back"), ("left", "right"))) if abs(v) > .04]
                self.log(f"{'Head' if self.operator.wear is None else 'Headset'} moved {', '.join(words)} since calibration, so the arms are offset from your "
                         "body. Step back, or release and hold left X")

    def _calibration(self, s, now, neutral):
        """Hold left X for one second with both grips released."""
        if s.flags & TRACKED == TRACKED:
            self.window.append((now, *self.poses))
        while self.window and now - self.window[0][0] > .5:
            self.window.popleft()
        if not s.buttons & link.BUTTON_X or not neutral:
            self.hold_since, self.hold_done = None, False
            return
        self.hold_since = self.hold_since or now
        if self.hold_done or now - self.hold_since < self.CALIBRATION_HOLD:
            return
        self.hold_done = True
        if len(self.window) < 15:
            self.log("Calibration rejected: keep both controllers in view")
            self.notify("warning", (True, True))
            return
        try:
            self.operator.calibrate(*zip(*[row[1:] for row in self.window]))
        except ValueError as exc:
            self.log(f"Calibration rejected: {exc}")
            self.notify("warning", (True, True))
            return
        self.log(f"Calibrated {self.operator.snapshot()}")
        self.notify("calibrated", (True, True))

    def read(self, now):
        with self.lock:
            stop = self.frame.controller.right_a_button
            if self.armed and not 0 <= now - self.stamp + .05 <= self.timeout + .05:
                self.disarm("input older than timeout")
            blocked = ControllerInput(right_a_button=stop)
            if not self.armed or self.poses is None:
                return XRFrame(controller=blocked, note=self.error)
            if self.head_relative:
                from .native_input import head_relative
                left, right = [head_relative(self.poses[0], p) for p in self.poses[1:]]
            elif self.absolute and not self.operator.calibrated:
                return XRFrame(controller=blocked, note=self.operator.reason + ". Hold left X")
            else:
                left, right = self.operator.targets(*self.poses[1:])
            return XRFrame(motion_ready=True, left_wrist_pose=left, right_wrist_pose=right,
                           controller=self.frame.controller)


class WorldInput:
    """Common node interface for the UDP and ADB transports."""

    def __init__(self, stream):
        self.stream = stream

    def get_frame(self):
        return self.stream.read(time.monotonic())

    def gripper_sample(self):
        frame = self.get_frame()
        if not frame.motion_ready:
            return None
        c = frame.controller
        return (self.stream.stamp, 1-c.left_trigger/10, c.left_squeeze,
                1-c.right_trigger/10, c.right_squeeze, c.right_a_button)

    def debug_snapshot(self):
        s = self.stream
        with s.lock:
            clock = self.clock()
            sample = s.sample
            return dict(controller_events=s.count, camera_events=-1, hand_events=-1,
                        invalid_packets=s.bad, last_event_error=s.error, armed=s.armed,
                        seq=sample.seq if sample else None,
                        age_ms=round((time.monotonic()-s.stamp)*1000, 2) if s.count else None,
                        rtt_ms=round(clock.latest_rtt/1e6, 2) if clock and clock.latest_rtt else None,
                        calibrated=s.operator.calibrated, faults=dict(s.faults), **self.stats())


class UdpInput(WorldInput):
    def __init__(self, stream, port=link.PORT, key=None, trace=None, log=print):
        super().__init__(stream)
        self.trace = link.Trace(trace) if trace else None
        self.receiver = link.UdpReceiver(key or link.load_key(), stream.accept, port,
                                         trace=self.trace, log=log)
        stream.notify = self.notify = self.receiver.notify

    def clock(self):
        return self.receiver.session.clock if self.receiver.session else None

    def stats(self):
        return dict(self.receiver.stats)

    def close(self):
        self.receiver.close()
        if self.trace:
            self.trace.close()


def parse_frame_line(line):
    seq, data = line.split()
    return link.unpack_sample(base64.b64decode(data, validate=True), int(seq))


class AdbWorldInput(WorldInput):
    """The same samples through logcat. No round trip, so age is relative."""

    def __init__(self, stream, transport, serial, trace=None):
        super().__init__(stream)
        self.trace = link.Trace(trace) if trace else None
        self.arrival = link.ArrivalClock()
        self.last_seq = 0
        self.counts = dict(packets=0, lost=0, rejected=0)
        package = READERS["passthrough"][0]
        self.args = device(transport, serial)
        running = subprocess.run(self.args + ["shell", "pidof", package],
                                 capture_output=True, text=True, timeout=6)
        if not running.stdout.strip():
            subprocess.check_output(self.args + ["shell", "am", "start", "-W", "-n",
                                    package + "/.MainActivity"], text=True, timeout=15)
        self.process = subprocess.Popen(
            self.args + ["logcat", "-T", "1", "-v", "raw", FRAME_TAG + ":I", "*:S"],
            stdout=subprocess.PIPE, text=True, errors="replace")
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()

    def _receive(self):
        for line in self.process.stdout:
            if not line.startswith("---------"):
                self.feed(line, time.monotonic_ns())
        with self.stream.lock:
            self.stream.disarm("ADB disconnected")

    def feed(self, line, rx):
        try:
            sample = parse_frame_line(line)
        except (ValueError, link.struct.error):
            self.counts["rejected"] += 1
            return
        # The frame counter restarts with the app process.
        fresh = not self.last_seq or sample.seq <= self.last_seq
        if fresh:
            self.arrival = link.ArrivalClock()
        else:
            self.counts["lost"] += sample.seq - self.last_seq - 1
        self.last_seq = sample.seq
        self.arrival.add(sample.sample_ns, rx)
        self.counts["packets"] += 1
        self.stream.accept(sample, rx, self.arrival, fresh)
        if self.trace:
            self.trace(sample, rx, self.arrival)

    def clock(self):
        return self.arrival

    def stats(self):
        return dict(self.counts)

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.thread.join(timeout=2)
        self.process.stdout.close()
        if self.trace:
            self.trace.close()


class IdentityClock:
    offset, rtt, latest_rtt, synced = 0, None, None, True


class WebXRWorldInput(WorldInput):
    """Apply the same gating and frozen frame to TeleVuer world poses.

    Vuer events carry no usable capture time, so the PC poll time is used.
    """

    def __init__(self, stream, adapter):
        super().__init__(stream)
        self.adapter = adapter
        self.events = 0

    def poll(self):
        tv = self.adapter.wrapper.tvuer
        events = tv.controller_event_count
        if events == self.events:
            return
        self.events = events
        from scipy.spatial.transform import Rotation
        poses = []
        valid = bool(tv.motion_data_ready)
        for mat in (tv.head_pose, tv.left_arm_pose, tv.right_arm_pose):
            if np.isfinite(mat).all() and abs(np.linalg.det(mat[:3, :3]) - 1) < .01:
                poses.append((*mat[:3, 3], *Rotation.from_matrix(mat[:3, :3]).as_quat()))
            else:
                valid = False
                poses.append((0.,) * 7)
        now = time.monotonic_ns()
        buttons = (link.BUTTON_A * bool(tv.right_ctrl_aButton)
                   | link.BUTTON_X * bool(tv.left_ctrl_aButton))
        hands = [(*getattr(tv, side + "_ctrl_thumbstickValue"),
                  getattr(tv, side + "_ctrl_triggerValue"),
                  getattr(tv, side + "_ctrl_squeezeValue")) for side in ("left", "right")]
        flags = link.FOCUSED | (VALID | TRACKED if valid else 0)
        self.stream.accept(link.Sample(events, now, now, now, (0,) * 4, 1, 0, flags, buttons,
                                       *poses, *hands), now, IdentityClock)

    def get_frame(self):
        self.poll()
        return super().get_frame()

    def clock(self):
        return None

    def stats(self):
        return {}

    def close(self):
        self.adapter.close()
