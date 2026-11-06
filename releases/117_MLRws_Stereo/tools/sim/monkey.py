#!/usr/bin/env python3
"""Run the engine monkey (monkey.c) over many seeds, replay and shrink failures.

Usage:
  monkey.py --seeds 200 --steps 1500            # seeds 1..200, stop at the first failure
  monkey.py --seeds 50 --start 1000 --asan      # sanitizer build (slower)
  monkey.py --replay runs/seed-17.ops [--asan]  # replay an ops file
  monkey.py --replay runs/seed-17.ops --shrink  # drop ops while it still fails the same way

Every failing seed leaves its ops in tools/sim/runs/seed-<n>.ops (and the
shrunk ones in seed-<n>.min.ops); the FAIL line names the failure kind, and
the replay command is printed. See docs/monkey-testing.md for what each
kind means. Exit status: 0 all seeds passed, 1 a failure.
"""
import argparse, os, re, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")


def build(asan, flash_mb=2, sus=1):
    target = ("monkey_asan" if asan else "monkey") + ("" if flash_mb == 2 else str(flash_mb)) \
        + ("" if sus else "_plain")
    r = subprocess.run(["make", "-s", "-C", HERE, "-f", "monkey.mk", f"FLASH_MB={flash_mb}", f"SUS={sus}", target],
                       capture_output=True, text=True)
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
    # sanitizer or signal: name it by the report's first runtime error
    err = r.stderr
    m = re.search(r"runtime error: ([^\n]*)", err) or re.search(r"ERROR: AddressSanitizer: (\S+)", err) \
        or re.search(r"SUMMARY: ([^\n]*)", err)
    what = m.group(1) if m else f"exit status {r.returncode}"
    return "crash", f"CRASH {what}"


def common_args(a):
    args = []
    if a.ignore:
        args += ["-i", a.ignore]
    if a.lat is not None:
        args += ["-l", str(a.lat)]
    return args


def run_seed(binp, seed, a):
    os.makedirs(RUNS, exist_ok=True)
    ops = os.path.join(RUNS, f"seed-{seed}.ops")
    cmd = [binp, "-s", str(seed), "-n", str(a.steps), "-o", ops, "-q"] + common_args(a)
    t0 = time.time()
    r = subprocess.run(cmd, capture_output=True, text=True)
    kind, line = parse(r)
    if kind is None:
        os.remove(ops)
    return seed, kind, line, r, time.time() - t0


def replay(binp, ops, a):
    return subprocess.run([binp, "-r", ops] + common_args(a), capture_output=True, text=True)


def shrink(binp, ops_path, a, kind, budget_s):
    """Delta debugging over the op lines (the first, 'lat', stays): drop
    chunks while the replay still fails with the same kind."""
    lines = open(ops_path).read().splitlines()
    head, body = lines[:1], lines[1:]
    tmp = ops_path + ".try"
    t_end = time.time() + budget_s
    tries = 0

    def fails(cand):
        nonlocal tries
        tries += 1
        with open(tmp, "w") as f:
            f.write("\n".join(head + cand) + "\n")
        k, _ = parse(replay(binp, tmp, a))
        return k == kind

    n = 2
    while len(body) >= 2 and time.time() < t_end:
        chunk = max(1, len(body) // n)
        reduced = False
        for i in range(0, len(body), chunk):
            if time.time() >= t_end:
                break
            cand = body[:i] + body[i + chunk:]
            if cand and fails(cand):
                body, n, reduced = cand, max(n - 1, 2), True
                break
        if not reduced:
            if chunk == 1:
                break
            n = min(len(body), n * 2)
    out = ops_path.replace(".ops", ".min.ops")
    with open(out, "w") as f:
        f.write("\n".join(head + body) + "\n")
    if os.path.exists(tmp):
        os.remove(tmp)
    return out, len(body) + 1, tries


def report_failure(binp, seed, kind, line, r, a, ops):
    print(f"\nseed {seed} FAILED: {line}")
    tail = [l for l in r.stderr.splitlines() if l.strip()][:70]
    print("\n".join("  " + l for l in tail))
    flags = " ".join(common_args(a))
    tool = "--asan " if a.asan else ""
    print(f"\nreplay:  python3 tools/sim/monkey.py {tool}--replay {os.path.relpath(ops)}"
          + (f" --ignore {a.ignore}" if a.ignore else ""))
    print(f"   or:  tools/sim/{os.path.basename(binp)} -r {os.path.relpath(ops)} {flags}".rstrip())
    if a.shrink:
        out, n, tries = shrink(binp, ops, a, kind, a.shrink_time)
        print(f"shrunk to {n} ops ({tries} replays): {os.path.relpath(out)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=50, help="number of seeds (default 50)")
    ap.add_argument("--start", type=int, default=1, help="first seed (default 1)")
    ap.add_argument("--steps", type=int, default=1500, help="ops per seed (default 1500)")
    ap.add_argument("--asan", action="store_true", help="AddressSanitizer + UBSan build")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel seeds")
    ap.add_argument("--ignore", help="failure kinds to count instead of stopping on (a,b)")
    ap.add_argument("--lat", type=int, choices=[0, 1], help="force the flash latency model off/on")
    ap.add_argument("--keep-going", action="store_true", help="run every seed, list all failures")
    ap.add_argument("--replay", help="replay an ops file instead of generating")
    ap.add_argument("--shrink", action="store_true", help="shrink the failing ops")
    ap.add_argument("--shrink-time", type=float, default=120, help="shrink budget, seconds (default 120)")
    ap.add_argument("--flash-mb", type=int, choices=[2, 16], default=2,
                    help="card flash layout: 2 (default) or 16 MB (ops files go to runs16/)")
    ap.add_argument("--sus", type=int, choices=[0, 1], default=1,
                    help="1 (default): background erase with erase suspend; 0: plain 4 KB erases "
                         "(MLR_ERASE_SUSPEND 0; ops files go to runs_plain/)")
    a = ap.parse_args()
    global RUNS
    if a.flash_mb != 2 or not a.sus:
        RUNS = os.path.join(HERE, "runs" + ("" if a.flash_mb == 2 else str(a.flash_mb)) + ("" if a.sus else "_plain"))
    binp = build(a.asan, a.flash_mb, a.sus)

    if a.replay:
        r = replay(binp, a.replay, a)
        kind, line = parse(r)
        print(line)
        if kind:
            print("\n".join("  " + l for l in r.stderr.splitlines()[:70]))
            if a.shrink:
                out, n, tries = shrink(binp, a.replay, a, kind, a.shrink_time)
                print(f"shrunk to {n} ops ({tries} replays): {out}")
        return 1 if kind else 0

    t0 = time.time()
    seeds = list(range(a.start, a.start + a.seeds))
    failures, done, steps = [], 0, 0
    sim_s = 0.0
    power = torn = 0
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        futs = [ex.submit(run_seed, binp, s, a) for s in seeds]
        for f in futs:  # in seed order, so "first failure" is deterministic
            seed, kind, line, r, dt = f.result()
            done += 1
            m = re.search(r"steps=(\d+) sim=([\d.]+)s", line)
            if m:
                steps += int(m.group(1)); sim_s += float(m.group(2))
            m = re.search(r"power=(\d+) torn=(\d+)", line)
            if m:
                power += int(m.group(1)); torn += int(m.group(2))
            if kind is None:
                continue
            failures.append((seed, kind, line))
            if not a.keep_going:
                for g in futs:
                    g.cancel()
                report_failure(binp, seed, kind, line, r, a, os.path.join(RUNS, f"seed-{seed}.ops"))
                break
            print(f"seed {seed}: {line}")
    el = time.time() - t0
    print(f"\n{done} seeds ({a.flash_mb} MB, {'background' if a.sus else 'plain'} erase), {steps} ops passed, {sim_s:.0f} s of audio simulated, "
          f"{power} power losses ({torn} mid-write), {el:.1f} s wall"
          + (f"; {len(failures)} failed" if failures else "; all passed"))
    if a.keep_going and failures:
        kinds = {}
        for s, k, _ in failures:
            kinds.setdefault(k, []).append(s)
        for k, ss in sorted(kinds.items()):
            print(f"  {k}: seeds {', '.join(map(str, ss[:12]))}{' ...' if len(ss) > 12 else ''}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
