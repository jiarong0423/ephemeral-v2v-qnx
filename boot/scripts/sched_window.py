#!/usr/bin/env python3
# List the fixed-time jobs of this Mac (user crontab and ~/Library/LaunchAgents StartCalendarInterval) that fire
# between now and now + <seconds>, so a timed QEMU boot can disclose (and avoid) host load from scheduled work.
# Added 2026-12-15 after the overnight J24A batch overlapped the nightly finance jobs (23:10-23:59 cron, 00:10 launchd).
# Usage: sched_window.py <seconds>
# Prints one "SCHED-OVERLAP <YYYY-mm-dd HH:MM> <source> <job>" line per firing, then "SCHED-WINDOW <n> jobs";
# periodic launchd jobs (StartInterval) are listed once as "SCHED-PERIODIC <every s> <job>".
# Exit 0 always for a successful listing (the caller decides); exit 2 on a usage error.
import datetime
import pathlib
import plistlib
import subprocess
import sys


NAMES = {"sun": 0, "mon": 1, "tue": 2, "wed": 3, "thu": 4, "fri": 5, "sat": 6,
         "jan": 1, "feb": 2, "mar": 3, "apr": 4, "may": 5, "jun": 6, "jul": 7, "aug": 8, "sep": 9, "oct": 10, "nov": 11, "dec": 12}


def field_values(spec: str, lo: int, hi: int) -> set:
    # English day and month names (MON-FRI, JAN) are mapped to numbers (Gemini review)
    for k, v in NAMES.items():
        spec = spec.lower().replace(k, str(v))
    out = set()
    for part in spec.split(","):
        step = 1
        if "/" in part:
            part, st = part.split("/", 1)
            step = int(st)
        if part == "*":
            a, b = lo, hi
        elif "-" in part:
            a, b = (int(x) for x in part.split("-", 1))
        else:
            a = b = int(part)
        out.update(range(a, b + 1, step))
    return out


def cron_jobs():
    try:
        txt = subprocess.run(["/usr/bin/crontab", "-l"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    jobs = []
    for line in txt.splitlines():
        s = line.strip()
        if not s or s.startswith("#") or s.split()[0].startswith("@") or "=" in s.split()[0]:
            continue
        f = s.split(None, 5)
        if len(f) < 6:
            continue
        try:
            mins, hours = field_values(f[0], 0, 59), field_values(f[1], 0, 23)
            doms, mons = field_values(f[2], 1, 31), field_values(f[3], 1, 12)
            dows = {d % 7 for d in field_values(f[4], 0, 7)}
        except ValueError:
            continue
        name = next((w.rsplit("/", 1)[-1] for w in f[5].split() if w.endswith((".py", ".sh"))), f[5].split()[0].rsplit("/", 1)[-1])
        jobs.append(("cron", name, mins, hours, doms if f[2] != "*" else None, mons, dows if f[4] != "*" else None))
    return jobs


def launchd_jobs():
    jobs, periodic = [], []
    for p in sorted((pathlib.Path.home() / "Library/LaunchAgents").glob("*.plist")):
        try:
            d = plistlib.loads(p.read_bytes())
        except Exception:
            continue
        if d.get("Disabled"):
            continue
        if "StartInterval" in d:
            periodic.append((int(d["StartInterval"]), p.stem))
        sci = d.get("StartCalendarInterval")
        if not sci:
            continue
        for e in (sci if isinstance(sci, list) else [sci]):
            mins = {e["Minute"]} if "Minute" in e else set(range(60))
            hours = {e["Hour"]} if "Hour" in e else set(range(24))
            dows = {e["Weekday"] % 7} if "Weekday" in e else None
            doms = {e["Day"]} if "Day" in e else None
            mons = {e["Month"]} if "Month" in e else set(range(1, 13))
            jobs.append(("launchd", p.stem, mins, hours, doms, mons, dows))
    return jobs, periodic


def main() -> int:
    if len(sys.argv) != 2 or not sys.argv[1].isdigit():
        print("usage: sched_window.py <seconds>", file=sys.stderr)
        return 2
    now = datetime.datetime.now().replace(second=0, microsecond=0)
    end = now + datetime.timedelta(seconds=int(sys.argv[1]))
    ld, periodic = launchd_jobs()
    hits = []
    t = now
    while t <= end:
        dow = (t.weekday() + 1) % 7
        for src, name, mins, hours, doms, mons, dows in cron_jobs_cache + ld:
            # cron and launchd: when both day of month and weekday are restricted, either one matching fires the job
            if doms is not None and dows is not None:
                day_ok = t.day in doms or dow in dows
            else:
                day_ok = (doms is None or t.day in doms) and (dows is None or dow in dows)
            if t.minute in mins and t.hour in hours and t.month in mons and day_ok:
                hits.append(f"SCHED-OVERLAP {t:%Y-%m-%d %H:%M} {src} {name}")
        t += datetime.timedelta(minutes=1)
    for h in hits:
        print(h)
    for s, name in periodic:
        print(f"SCHED-PERIODIC every {s} s {name}")
    print(f"SCHED-WINDOW {len(hits)} jobs between {now:%H:%M} and {end:%H:%M}")
    return 0


cron_jobs_cache = cron_jobs()

if __name__ == "__main__":
    sys.exit(main())
