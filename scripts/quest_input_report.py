"""Report PC control-tick observations. ADB batches can hide sample timing."""
import json
import sys
from pathlib import Path


def report(path):
    with path.open() as f:
        ticks = [json.loads(line) for line in f if line.startswith('{"tick"') and line.endswith("\n")]
    if not ticks:
        raise ValueError("No controller ticks")
    groups = []
    previous = None
    for tick in ticks:
        if tick["command"] is None:
            if previous is not None:
                groups[-1]["exit"] = tick["reasons"]
            previous = None
            continue
        if previous is None:
            groups.append(dict(start_s=round(tick["tick"]-ticks[0]["tick"], 3),
                               n=0, repeated=0, max_gap_ms=0., max_batch=0))
            last = tick["tick"]
        row = groups[-1]
        row["n"] += 1
        if previous is not None:
            change = tick["events"] - previous["events"]
            row["max_batch"] = max(row["max_batch"], change)
            if change == 0:
                row["repeated"] += 1
            else:
                row["max_gap_ms"] = max(row["max_gap_ms"], round((tick["tick"]-last)*1000, 2))
                last = tick["tick"]
        previous = tick
    return groups


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        path = Path(filename)
        result = report(path)
        path.with_name("input_timing.json").write_text(json.dumps(result, indent=2)+"\n")
        print(path, result)
