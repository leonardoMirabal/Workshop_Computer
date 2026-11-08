#!/usr/bin/env python3
"""Run the Mono card monkey (monkey.cpp: the real main.cpp on the host card) over
many seeds, replay and shrink failures.

Usage:
  monkey.py --seeds 20 --minutes 5              # seeds 1..20, 5 simulated minutes each
  monkey.py --seeds 50 --start 100 --fast       # the -O2 build (default: ASan + UBSan)
  monkey.py --time 40 --minutes 5 --keep-going  # as many seeds as fit in 40 min of wall time
  monkey.py --replay runs/seed-17.ops           # replay an ops file
  monkey.py --replay runs/seed-17.ops --shrink  # drop gestures, then ops, while it still fails the same way
  monkey.py --regress                           # replay every regress/*.ops (each must pass)

Every failing seed leaves its ops in tools/sim/card/runs/seed-<n>.ops (the
shrunk ones in seed-<n>.min.ops); the FAIL line names the failure kind (see
monkey.cpp's header). Exit status: 0 all passed, 1 a failure.
"""
import argparse, glob, os, re, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")


def build(fast):
    target = "monkey" if fast else "monkey_asan"
    r = subprocess.run(["make", "-s", "-C", HERE, target], capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout + r.stderr)
        sys.exit(2)
    return os.path.join(HERE, target)


def parse(r):
    """(kind, line) of a run: kind None = passed."""
    out = r.stdout.strip().splitlines()
    last = out[-1] if out else ""
    if r.returncode == 0 and last.startswith("ok"):
        return None, last
    m = re.match(r"FAIL kind=(\S+)", last)
    if r.returncode == 3 and m:
        return m.group(1), last
    err = r.stderr
    m = re.search(r"runtime error: ([^\n]*)", err) or re.search(r"ERROR: AddressSanitizer: (\S+)", err) \
        or re.search(r"SUMMARY: ([^\n]*)", err)
    what = m.group(1) if m else f"exit status {r.returncode}"
    return "crash", f"CRASH {what}"


def run_seed(binp, seed, a):
    os.makedirs(RUNS, exist_ok=True)
    ops = os.path.join(RUNS, f"seed-{seed}.ops")
    t0 = time.time()
    r = subprocess.run([binp, "-s", str(seed), "-t", str(a.minutes), "-o", ops, "-q"], capture_output=True, text=True)
    kind, line = parse(r)
    if kind is None:
        os.remove(ops)
    return seed, kind, line, r, time.time() - t0


def replay(binp, ops, quiet=False):
    return subprocess.run([binp, "-r", ops] + (["-q"] if quiet else []), capture_output=True, text=True)


def shrink(binp, ops_path, kind, budget_s):
    """Delta debugging, first over whole gestures (a 'g' line and the ops
    after it), then over single ops; the header lines (# and S) stay."""
    lines = open(ops_path).read().splitlines()
    head = [l for l in lines if l.startswith("#") or l.startswith("S ")]
    body = [l for l in lines if not (l.startswith("#") or l.startswith("S "))]
    tmp = ops_path + ".try"
    t_end = time.time() + budget_s
    tries = 0

    def fails(units):
        nonlocal tries
        tries += 1
        with open(tmp, "w") as f:
            f.write("\n".join(head + [l for u in units for l in u]) + "\n")
        k, _ = parse(replay(binp, tmp, quiet=True))
        return k == kind

    def ddmin(units):
        n = 2
        while len(units) >= 2 and time.time() < t_end:
            chunk = max(1, len(units) // n)
            reduced = False
            for i in range(0, len(units), chunk):
                if time.time() >= t_end:
                    break
                cand = units[:i] + units[i + chunk:]
                if cand and fails(cand):
                    units, n, reduced = cand, max(n - 1, 2), True
                    break
            if not reduced:
                if chunk == 1:
                    break
                n = min(len(units), n * 2)
        return units

    gestures = []
    for l in body:
        if l.startswith("g ") or not gestures:
            gestures.append([])
        gestures[-1].append(l)
    gestures = ddmin(gestures)
    ops = ddmin([[l] for g in gestures for l in g])
    out = ops_path.replace(".ops", ".min.ops")
    with open(out, "w") as f:
        f.write("\n".join(head + [l for u in ops for l in u]) + "\n")
    if os.path.exists(tmp):
        os.remove(tmp)
    return out, len(ops), tries


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20, help="number of seeds (default 20)")
    ap.add_argument("--start", type=int, default=1, help="first seed (default 1)")
    ap.add_argument("--minutes", type=float, default=5, help="simulated minutes per seed (default 5)")
    ap.add_argument("--time", type=float, help="wall-time budget in minutes: seeds from --start until it is spent")
    ap.add_argument("--fast", action="store_true", help="the -O2 build (default: ASan + UBSan)")
    ap.add_argument("--jobs", type=int, default=2, help="parallel seeds (default 2)")
    ap.add_argument("--keep-going", action="store_true", help="run every seed, list all failures")
    ap.add_argument("--replay", help="replay an ops file instead of generating")
    ap.add_argument("--regress", action="store_true", help="replay regress/*.ops, each must pass")
    ap.add_argument("--shrink", action="store_true", help="shrink the failing ops")
    ap.add_argument("--shrink-time", type=float, default=300, help="shrink budget, seconds (default 300)")
    a = ap.parse_args()
    binp = build(a.fast)

    if a.regress:
        bad = 0
        for ops in sorted(glob.glob(os.path.join(HERE, "regress", "*.ops"))):
            kind, line = parse(replay(binp, ops, quiet=True))
            print(f"{'FAIL' if kind else 'ok  '} {os.path.basename(ops)}: {line}")
            bad += kind is not None
        return 1 if bad else 0

    if a.replay:
        r = replay(binp, a.replay)
        kind, line = parse(r)
        print(line)
        if kind:
            print("\n".join("  " + l for l in r.stderr.splitlines()[-70:]))
            if a.shrink:
                out, n, tries = shrink(binp, a.replay, kind, a.shrink_time)
                print(f"shrunk to {n} ops ({tries} replays): {out}")
        return 1 if kind else 0

    t0 = time.time()
    deadline = t0 + a.time * 60 if a.time else None
    failures, done, sim_s = [], 0, 0.0
    totals = {}
    nxt = a.start
    last = a.start + a.seeds if not deadline else 1 << 62

    def more():
        return nxt < last and (deadline is None or time.time() < deadline)

    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        pending = []
        while (more() or pending) and not (failures and not a.keep_going):
            while more() and len(pending) < a.jobs:
                pending.append(ex.submit(run_seed, binp, nxt, a))
                nxt += 1
            f = pending.pop(0)
            seed, kind, line, r, dt = f.result()
            done += 1
            for k, v in re.findall(r"(\w+)=([\d.]+)", line):
                if k not in ("seed", "t", "op", "boot"):
                    totals[k] = totals.get(k, 0) + float(v)
            if kind is None:
                continue
            failures.append((seed, kind, line))
            print(f"seed {seed}: {line}")
            if not a.keep_going:
                for g in pending:
                    g.result()
                ops = os.path.join(RUNS, f"seed-{seed}.ops")
                print("\n".join("  " + l for l in r.stderr.splitlines()[-40:]))
                print(f"\nreplay:  {os.path.relpath(binp)} -r {os.path.relpath(ops)}")
                if a.shrink:
                    out, n, tries = shrink(binp, ops, kind, a.shrink_time)
                    print(f"shrunk to {n} ops ({tries} replays): {os.path.relpath(out)}")
    el = time.time() - t0
    keys = ["sim", "gestures", "boots", "cuts", "torn", "cleans", "scene_checks", "power_checks", "takes", "stereo", "od",
            "copies", "rig_starts", "rec_state_checks", "full_checks", "led_checks"]
    summary = ", ".join(f"{k} {totals[k]:.0f}" for k in keys if k in totals)
    print(f"\n{done} seeds x {a.minutes:g} min ({os.path.basename(binp)}), {el / 60:.1f} min wall"
          + (f"; {len(failures)} failed" if failures else "; all passed") + (f"\n  passed seeds: {summary}" if summary else ""))
    if failures:
        kinds = {}
        for s, k, _ in failures:
            kinds.setdefault(k, []).append(s)
        for k, ss in sorted(kinds.items()):
            print(f"  {k}: seeds {', '.join(map(str, ss[:12]))}{' ...' if len(ss) > 12 else ''}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
