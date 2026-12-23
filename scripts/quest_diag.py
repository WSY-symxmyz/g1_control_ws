"""Input-only link diagnosis. No ROS, simulation or robot commands.

Records UDP, optional ADB logcat, and ping at the same time, so every transport
sees the same frames. Run it inside the g1_xr_teleop venv after sourcing.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time

from g1_xr_teleop import quest_link as link
from g1_xr_teleop.world_input import FRAME_TAG, parse_frame_line
from quest_timing import bursts, coupling, load, spread, timing

ROOT = Path(__file__).resolve().parents[1]


def adb_reader(args, path, stop):
    trace, clock = link.Trace(path), link.ArrivalClock()
    process = subprocess.Popen(args + ["logcat", "-T", "1", "-v", "raw", FRAME_TAG + ":I", "*:S"],
                               stdout=subprocess.PIPE, text=True, errors="replace")

    def run():
        for line in process.stdout:
            if stop.is_set():
                break
            rx = time.monotonic_ns()
            try:
                s = parse_frame_line(line)
            except (ValueError, link.struct.error):
                continue
            clock.add(s.sample_ns, rx)
            trace(s, rx, clock)
        trace.close()
    threading.Thread(target=run, daemon=True).start()
    return process


def ping_report(path):
    rows = [(float(a), float(b)) for a, b in re.findall(
        r"\[([\d.]+)\].*time=([\d.]+)", path.read_text())]
    if len(rows) < 2:
        return "no replies"
    slow = [a - rows[0][0] for a, b in rows if b > 60]
    return dict(replies=len(rows), rtt_ms=spread([b for _, b in rows]),
                over_60ms=len(slow), groups=bursts(slow))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--adb", default="", help="usb or a connected IP:port. Empty for UDP only")
    parser.add_argument("--no-udp", action="store_true")
    parser.add_argument("--no-ping", action="store_true")
    parser.add_argument("--fixed", action="store_true", help="controllers rest on a table, only the head moves")
    parser.add_argument("--label", default="run")
    parser.add_argument("--port", type=int, default=link.PORT)
    args = parser.parse_args()
    out = ROOT / "log/quest" / (time.strftime("%Y%m%d-%H%M%S-diag-") + re.sub(r"\W+", "_", args.label))
    out.mkdir(parents=True, mode=0o700)
    adb = os.environ.get("G1_ADB", str(ROOT / "log/phase9/platform-tools/adb"))
    base = [adb] + (["-d"] if args.adb == "usb" else ["-s", args.adb])
    stop = threading.Event()
    processes, receiver, trace, address = [], None, None, None
    try:
        if not args.no_udp:
            trace = link.Trace(out / "udp.csv")
            receiver = link.UdpReceiver(link.load_key(), lambda *a: None, args.port, trace=trace)
            print("Waiting for G1 Quest Reader ...", flush=True)
            end = time.monotonic() + 60
            while not (receiver.session and receiver.session.clock.synced):
                if time.monotonic() > end:
                    raise SystemExit(f"No paired Quest in 60 s. {receiver.stats}")
                time.sleep(.1)
            address = receiver.session.address[0]
        if args.adb:
            processes.append(adb_reader(base, out / "adb.csv", stop))
        if args.adb and ":" in args.adb:
            address = address or args.adb.split(":")[0]
        if address and not args.no_ping:
            gateway = subprocess.check_output(["ip", "route", "show", "default"], text=True).split()[2]
            for name, target in (("quest", address), ("router", gateway)):
                f = open(out / f"ping_{name}.txt", "w")
                processes.append(subprocess.Popen(["ping", "-n", "-D", "-i", "0.05", target],
                                                  stdout=f, stderr=subprocess.DEVNULL))
        print(f"Recording {args.seconds:.0f} s ...", flush=True)
        start = time.monotonic()
        while time.monotonic() - start < args.seconds:
            time.sleep(min(10, max(.1, args.seconds - (time.monotonic() - start))))
            print(f"  {time.monotonic() - start:.0f} s", dict(receiver.stats) if receiver else "", flush=True)
    finally:
        stop.set()
        for p in processes:
            p.terminate()
            p.wait()
        if receiver:
            receiver.close()
        if trace:
            trace.close()
    time.sleep(.3)
    result = dict(label=args.label)
    for name in ("udp", "adb"):
        path = out / f"{name}.csv"
        if path.is_file():
            data = load(path)
            if len(data.get("seq", ())) > 10:
                result[name] = timing(data)
                if args.fixed:
                    result[name]["coupling"] = coupling(data)
    for name in ("quest", "router"):
        path = out / f"ping_{name}.txt"
        if path.is_file():
            result["ping_" + name] = ping_report(path)
    (out / "report.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    print("Saved", out)


if __name__ == "__main__":
    main()
