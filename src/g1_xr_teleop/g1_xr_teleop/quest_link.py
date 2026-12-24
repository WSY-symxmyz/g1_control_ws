"""G1 Quest link v1. Authenticated UDP receiver. No ROS or robot dependencies.

The wire layout mirrors android/g1_quest_reader/app/src/g1_link.hpp.
Discovery never grants control. Only a peer holding the pairing key can open a
session, and input gating is applied separately in world_input.py.
"""
from collections import deque
from dataclasses import dataclass
import hashlib
import hmac
import os
from pathlib import Path
import secrets
import select
import socket
import struct
import threading
import time

import numpy as np

PORT = 47110
HELLO, WELCOME, POSE, ECHO = 1, 2, 3, 4
FOCUSED, STAGE, HEAD_VALID, HEAD_TRACKED = 1, 2, 4, 8
LEFT_VALID, LEFT_TRACKED, RIGHT_VALID, RIGHT_TRACKED = 16, 32, 64, 128
BUTTON_A, BUTTON_B, BUTTON_X, BUTTON_Y = 1, 2, 4, 8
BUTTON_LSTICK, BUTTON_RSTICK = 32, 64
HEADER = struct.Struct("<4sBBHQQ")
SAMPLE = struct.Struct("<7q4I29f")
ECHO_BODY = struct.Struct("<Q3qI")
KEY_FILE = Path.home() / ".config/g1_quest/pair.key"
SO_TIMESTAMPNS = 35
# Echo status: event count << 16 | kind << 8 | hands (1 left, 2 right).
HAPTICS = dict(engaged=1, calibrated=2, warning=3, stop=4)


@dataclass
class Sample:
    seq: int
    sample_ns: int
    predicted_ns: int
    send_ns: int
    echo: tuple
    space_generation: int
    stop_count: int
    flags: int
    buttons: int
    head: tuple      # x y z qx qy qz qw
    left: tuple
    right: tuple
    lhand: tuple     # stick x, stick y, trigger, grip
    rhand: tuple


def unpack_sample(data, seq):
    v = SAMPLE.unpack(data)
    f = v[11:]
    return Sample(seq, v[0], v[1], v[2], v[3:7], *v[7:11],
                  f[0:7], f[7:14], f[14:21], f[21:25], f[25:29])


def pack_sample(s):
    return SAMPLE.pack(s.sample_ns, s.predicted_ns, s.send_ns, *s.echo, s.space_generation,
                       s.stop_count, s.flags, s.buttons, *s.head, *s.left, *s.right,
                       *s.lhand, *s.rhand)


def mac(key, data):
    return hashlib.blake2b(data, key=key, digest_size=16).digest()


def derive(key, cn, sn, session):
    data = b"g1-quest-v1" + cn + sn + struct.pack("<Q", session)
    keys = hashlib.blake2b(data, key=key, digest_size=64).digest()
    return keys[:32], keys[32:]


def seal(key, header, body):
    from nacl.bindings import crypto_aead_xchacha20poly1305_ietf_encrypt as encrypt
    out = encrypt(body, header, header, key)
    return header + out[-16:] + out[:-16]


def unseal(key, packet):
    """Return the plaintext or None if authentication fails."""
    from nacl.bindings import crypto_aead_xchacha20poly1305_ietf_decrypt as decrypt
    from nacl.exceptions import CryptoError
    head, tag, body = packet[:24], packet[24:40], packet[40:]
    try:
        return decrypt(body + tag, head, head, key)
    except CryptoError:
        return None


def load_key(path=KEY_FILE):
    path = Path(path)
    if not path.is_file():
        raise RuntimeError("Quest is not paired. Connect USB and run scripts/quest_pair.sh")
    if path.stat().st_mode & 0o077:
        raise RuntimeError(f"Restrict the pairing key first: chmod 600 {path}")
    key = bytes.fromhex(path.read_text().strip())
    if len(key) != 32:
        raise RuntimeError("Invalid pairing key")
    return key


class Clock:
    """Headset minus PC monotonic offset from round trips. Units are ns.

    The offset from the lowest-RTT exchange in a sliding window is used. Its
    error is bounded by half of that RTT when paths are asymmetric.
    """
    WINDOW = 10_000_000_000

    def __init__(self):
        self.items = deque()
        self.last = None
        self.offset = None
        self.rtt = None
        self.latest_rtt = None

    def add(self, t1, t2, t3, t4):
        if not t1 or (t1, t4) == self.last:
            return False
        self.last = t1, t4
        rtt = (t4 - t1) - (t3 - t2)
        if not 0 <= rtt < 2_000_000_000 or t3 < t2:
            return False
        offset = ((t1 - t2) + (t4 - t3)) // 2
        self.latest_rtt = rtt
        while self.items and self.items[-1][1] >= rtt:
            self.items.pop()
        self.items.append((t3, rtt, offset))
        while t3 - self.items[0][0] > self.WINDOW:
            self.items.popleft()
        _, self.rtt, self.offset = self.items[0]
        return True

    @property
    def synced(self):
        return self.offset is not None and self.rtt < 50_000_000


class ArrivalClock:
    """One-way fallback for ADB. The fastest recent arrival defines zero delay."""
    WINDOW = 10_000_000_000

    def __init__(self):
        self.items = deque()
        self.offset = self.rtt = self.latest_rtt = None

    def add(self, sample_ns, rx_ns):
        delay = rx_ns - sample_ns
        while self.items and self.items[-1][1] >= delay:
            self.items.pop()
        self.items.append((rx_ns, delay))
        while rx_ns - self.items[0][0] > self.WINDOW:
            self.items.popleft()
        self.offset = -self.items[0][1]

    @property
    def synced(self):
        return self.offset is not None


class Session:
    def __init__(self, sid, keys, address):
        self.sid = sid
        self.rx_key, self.tx_key = keys
        self.address = address
        self.seq = self.echo_seq = 0
        self.clock = Clock()


class UdpReceiver:
    """Dedicated thread. Calls sink(sample, rx_ns, clock, new_session) per packet."""

    def __init__(self, key, sink, port=PORT, bind="0.0.0.0", trace=None, echo=True, log=print):
        self.key, self.sink, self.trace, self.echo, self.log = key, sink, trace, echo, log
        self.stats = dict(packets=0, lost=0, late=0, rejected=0, unpaired=0, sessions=0)
        self.status = 0
        self.session = None
        self.pending = {}  # client nonce -> (session, welcome)
        self.warned = -1e9
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xB8)
        self.sock.setblocking(False)
        try:
            self.sock.bind((bind, port))
        except OSError as exc:
            self.sock.close()
            raise RuntimeError(f"UDP port {port} is in use. Close the other receiver") from exc
        self.port = self.sock.getsockname()[1]
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True, name="quest-udp")
        self.thread.start()

    def _run(self):
        while self.running:
            if not select.select([self.sock], [], [], .1)[0]:
                continue
            while self.running:
                try:
                    data, ancillary, _, address = self.sock.recvmsg(512, 64)
                except BlockingIOError:
                    break
                except OSError:
                    return
                # Kernel time excludes the wait for this Python thread.
                rx = time.monotonic_ns()
                for level, kind, value in ancillary:
                    if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS:
                        sec, nsec = struct.unpack("qq", value[:16])
                        delay = time.time_ns() - (sec * 1_000_000_000 + nsec)
                        if 0 <= delay < 1_000_000_000:
                            rx -= delay
                try:
                    self._packet(data, address, rx)
                except (struct.error, ValueError, OSError):
                    self.stats["rejected"] += 1

    def _packet(self, data, address, rx):
        magic, version, kind, _, sid, seq = HEADER.unpack_from(data)
        if magic != b"G1QL" or version != 1:
            self.stats["rejected"] += 1
        elif kind == HELLO and len(data) == 56:
            self._hello(data, address, sid)
        elif kind == POSE and len(data) == 40 + SAMPLE.size:
            self._pose(data, address, sid, seq, rx)
        else:
            self.stats["rejected"] += 1

    def _hello(self, data, address, hello_id):
        if not hmac.compare_digest(mac(self.key, data[:40]), data[40:]):
            self.stats["unpaired"] += 1
            if time.monotonic() - self.warned > 5:
                self.warned = time.monotonic()
                self.log(f"Ignored an unpaired Quest at {address[0]}. Run scripts/quest_pair.sh")
            return
        cn = data[24:40]
        if cn not in self.pending:
            # A replayed hello only fills a slot. The active session is unaffected
            # until the peer proves it holds the derived key.
            sid, sn = secrets.randbits(63) | 1, os.urandom(16)
            reply = HEADER.pack(b"G1QL", 1, WELCOME, 0, sid, hello_id) + cn + sn
            self.pending[cn] = (Session(sid, derive(self.key, cn, sn, sid), address),
                                reply + mac(self.key, reply))
            while len(self.pending) > 8:
                self.pending.pop(next(iter(self.pending)))
        # One hello arrives through several broadcast routes. All get one session.
        self.sock.sendto(self.pending[cn][1], address)

    def _pose(self, data, address, sid, seq, rx):
        candidates = [self.session] + [entry[0] for entry in self.pending.values()]
        session = next((s for s in candidates if s and s.sid == sid), None)
        if session is None:
            self.stats["rejected"] += 1
            return
        if seq <= session.seq:
            self.stats["late"] += 1
            return
        body = unseal(session.rx_key, data)
        if body is None:
            self.stats["rejected"] += 1
            return
        fresh = session is not self.session
        if fresh:
            self.session = session
            self.pending.clear()
            self.stats["sessions"] += 1
            self.log(f"Quest connected from {address[0]}")
        elif seq > session.seq + 1:
            self.stats["lost"] += seq - session.seq - 1
        session.seq = seq
        session.address = address
        sample = unpack_sample(body, seq)
        session.clock.add(*sample.echo)
        self.stats["packets"] += 1
        self.sink(sample, rx, session.clock, fresh)
        if self.echo:
            session.echo_seq += 1
            head = HEADER.pack(b"G1QL", 1, ECHO, 0, sid, session.echo_seq)
            out = ECHO_BODY.pack(seq, sample.send_ns, rx, time.monotonic_ns(), self.status)
            try:
                self.sock.sendto(seal(session.tx_key, head, out), address)
            except OSError:
                pass
        if self.trace:
            c = session.clock
            self.trace(sample, rx, c)

    def notify(self, kind, sides):
        """Repeated in every echo until the next event, so packet loss is harmless."""
        count = (self.status >> 16) + 1 & 0xffff
        self.status = count << 16 | HAPTICS[kind] << 8 | (1 if sides[0] else 0) | (2 if sides[1] else 0)

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.sock.close()


class Trace:
    """Opt-in per-packet CSV for timing analysis. Contains no keys or addresses."""
    FIELDS = ("seq", "sample_ns", "predicted_ns", "send_ns", "rx_ns", "offset_ns", "rtt_ns",
              "flags", "space", "stops", "grip_l", "grip_r",
              "hx", "hy", "hz", "hqx", "hqy", "hqz", "hqw", "lx", "ly", "lz", "rx", "ry", "rz")

    def __init__(self, path):
        self.file = open(path, "x", encoding="utf-8", buffering=1 << 16)
        self.file.write(",".join(self.FIELDS) + "\n")
        self.lock = threading.Lock()

    def __call__(self, s, rx, clock):
        row = (s.seq, s.sample_ns, s.predicted_ns, s.send_ns, rx,
               "" if clock.offset is None else clock.offset,
               "" if clock.latest_rtt is None else clock.latest_rtt,
               s.flags, s.space_generation, s.stop_count, *(f"{x:.6g}" for x in (
                   s.lhand[3], s.rhand[3], *s.head, *s.left[:3], *s.right[:3])))
        with self.lock:
            if not self.file.closed:
                self.file.write(",".join(map(str, row)) + "\n")

    def close(self):
        with self.lock:
            self.file.close()


def matrix(pose):
    """4x4 matrix from x y z qx qy qz qw, or None when it is not a rigid pose."""
    v = np.asarray(pose, dtype=float)
    norm = np.linalg.norm(v[3:])
    if v.shape != (7,) or not np.isfinite(v).all() or abs(norm - 1) > .01 or np.max(np.abs(v[:3])) > 20:
        return None
    x, y, z, w = v[3:] / norm
    out = np.eye(4)
    out[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                   [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                   [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    out[:3, 3] = v[:3]
    return out
