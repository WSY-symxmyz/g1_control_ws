"""Oculus Reader (jborbik) logcat transport. No robot or WebXR dependencies."""
import argparse
import json
import os
import subprocess
import threading
import time

import numpy as np

from .teleop_types import ControllerInput, XRFrame

TAG = "wE9ryARX"
PACKAGE = "com.rail.oculus.teleop"
READERS = {"native": (PACKAGE, TAG),
           "passthrough": ("com.asanolab.g1.questreader", "G1QuestPose")}
BASIS = np.array([[0., 0., -1., 0.], [-1., 0., 0., 0.],
                  [0., 1., 0., 0.], [0., 0., 0., 1.]])


def pose(text):
    mat = np.array([float(x) for x in text.split()]).reshape(4, 4)
    rot = mat[:3, :3]
    if (not np.isfinite(mat).all() or not np.allclose(mat[3], (0, 0, 0, 1), atol=.001)
            or np.linalg.norm(rot.T @ rot - np.eye(3)) > .01 or np.linalg.det(rot) < .99
            or not .02 < np.linalg.norm(mat[:3, 3]) < 2.):
        raise ValueError("Invalid controller pose")
    return waist_pose(mat)


def waist_pose(mat):
    result = BASIS @ mat @ BASIS.T
    result[:3, 3] += [.15, 0., .45]
    return result


def head_relative(head, controller):
    """The original coupled mapping from independent tracking-space poses."""
    return waist_pose(np.linalg.inv(head) @ controller)


def parse_packet(payload):
    transforms, buttons = payload.strip().split("&")
    fields = {}
    for token in buttons.split(","):
        words = token.split()
        if not words:
            continue
        if words[0] in fields:
            raise ValueError("Duplicate input field")
        fields[words[0]] = words[1:]
    # Upstream Remotes.h crosses the tracking flags on single-controller packets.
    if not {"L", "R"} <= fields.keys():
        raise ValueError("Both controllers must be tracked")
    matrices = dict(pair.split(":", 1) for pair in transforms.split("|"))
    if set(matrices) != {"l", "r"} or transforms.count("|") != 1:
        raise ValueError("Missing controller matrix")

    def analog(name, size=1):
        data = [float(v) for v in fields.get(name, ())]
        if len(data) != size or not all((-1 if size == 2 else 0) <= v <= 1 for v in data):
            raise ValueError("Invalid " + name)
        return data[0] if size == 1 else data

    c = ControllerInput(left_thumbstick=analog("leftJS", 2), right_thumbstick=analog("rightJS", 2),
                        left_squeeze=analog("leftGrip"), right_squeeze=analog("rightGrip"),
                        left_trigger=10*(1-analog("leftTrig")), right_trigger=10*(1-analog("rightTrig")),
                        right_a_button="A" in fields, right_b_button="B" in fields,
                        left_x_button="X" in fields, left_y_button="Y" in fields)
    return XRFrame(motion_ready=True, left_wrist_pose=pose(matrices["l"]),
                   right_wrist_pose=pose(matrices["r"]), controller=c)


class Stream:
    """Latch invalid data or gaps until a fresh neutral sample is observed."""
    def __init__(self, timeout=.25):
        self.timeout = timeout
        self.frame = XRFrame()
        self.armed = False
        self.stamp = self.count = self.bad = 0
        self.error = ""

    def accept(self, line, now):
        try:
            frame = parse_packet(line)
        except (ValueError, OverflowError) as exc:
            self.bad += 1
            self.error = str(exc)
            self.armed = False
            return
        if now-self.stamp > self.timeout:
            self.armed = False
        c = frame.controller
        if c.right_a_button:
            self.armed = False
        elif max(c.left_squeeze, c.right_squeeze) < .1:
            self.armed = True
        self.frame, self.stamp = frame, now
        self.count += 1
        self.error = ""

    def read(self, now):
        if not self.armed or not 0 <= now-self.stamp <= self.timeout:
            return XRFrame(controller=ControllerInput(right_a_button=self.frame.controller.right_a_button))
        return self.frame


def device(transport, serial):
    adb = os.environ.get("G1_ADB", "adb")
    if transport not in ("usb", "wifi"):
        raise ValueError("Choose usb or wifi")
    if transport == "wifi" and (not serial or ":" not in serial):
        raise ValueError("Use a connected Quest IP:port for Wi-Fi")
    if transport == "usb" and ":" in serial:
        raise ValueError("USB requires a USB serial or automatic selection")
    args = [adb] + (["-s", serial] if serial else ["-d"])
    model = subprocess.check_output(args + ["shell", "getprop", "ro.product.model"],
                                    text=True, timeout=6).strip()
    if "quest" not in model.lower():
        raise ValueError("Expected an authorized Quest device")
    return args


class NativeInput:
    def __init__(self, transport, serial, timeout=.25, reader="native"):
        package, tag = READERS[reader]
        self.stream = Stream(timeout)
        self.lock = threading.Lock()
        self.args = device(transport, serial)
        # Re-sending MAIN to the running Quest 3 beta can abort its native activity.
        running = subprocess.run(self.args + ["shell", "pidof", package],
                                 capture_output=True, text=True, timeout=6)
        if not running.stdout.strip():
            result = subprocess.check_output(self.args + ["shell", "am", "start", "-W", "-n",
                                             package + "/.MainActivity"], text=True, timeout=15,
                                             stderr=subprocess.STDOUT)
            if "Error" in result:
                raise RuntimeError(result)
        self.process = subprocess.Popen(self.args + ["logcat", "-T", "1", "-v", "raw",
                                        tag + ":I", "*:S"], stdout=subprocess.PIPE, text=True,
                                        errors="replace")
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()

    def _receive(self):
        for line in self.process.stdout:
            if line.startswith("---------"):
                continue
            with self.lock:
                self.stream.accept(line, time.monotonic())
        with self.lock:
            self.stream.armed = False
            self.stream.error = "ADB disconnected"

    def get_frame(self):
        with self.lock:
            return self.stream.read(time.monotonic())

    def gripper_sample(self):
        with self.lock:
            frame = self.stream.read(time.monotonic())
            if not frame.motion_ready:
                return None
            c = frame.controller
            return (self.stream.stamp, 1-c.left_trigger/10, c.left_squeeze,
                    1-c.right_trigger/10, c.right_squeeze, c.right_a_button)

    def debug_snapshot(self):
        with self.lock:
            return dict(controller_events=self.stream.count, camera_events=-1, hand_events=-1,
                        invalid_packets=self.stream.bad, last_event_error=self.stream.error,
                        armed=self.stream.armed)

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.thread.join(timeout=2)
        self.process.stdout.close()


def main():
    parser = argparse.ArgumentParser(description="Quest-only input probe. No ROS or robot control.")
    parser.add_argument("--reader", choices=list(READERS), default="native")
    parser.add_argument("--transport", choices=["usb", "wifi"], default="usb")
    parser.add_argument("--serial", default="")
    parser.add_argument("--seconds", type=int, default=30)
    args = parser.parse_args()
    source = NativeInput(args.transport, args.serial, reader=args.reader)
    try:
        start = time.monotonic()
        previous = previous_bad = 0
        for _ in range(args.seconds):
            time.sleep(1)
            data = source.debug_snapshot()
            frame = source.get_frame()
            now = time.monotonic()
            data["hz"] = round((data["controller_events"]-previous)/(now-start), 1)
            invalid = data["invalid_packets"] - previous_bad
            data["packet_hz"] = round((data["controller_events"]-previous+invalid)/(now-start), 1)
            previous_bad = data["invalid_packets"]
            start, previous = now, data["controller_events"]
            if frame.motion_ready:
                data["xyz"] = [m[:3,3].round(3).tolist() for m in
                               (frame.left_wrist_pose, frame.right_wrist_pose)]
                data["controls"] = vars(frame.controller)
            print(json.dumps(data), flush=True)
    finally:
        source.close()


if __name__ == "__main__":
    main()
