#!/usr/bin/env python3
"""Print a ``benchmarks.md`` entry skeleton for one capture folder.

Why this exists: after a run, the numbers a thesis row needs are already on
disk in ``report.json`` / ``eval.json`` -- copying them by hand is how a
transcription error gets into the record. This script reads them and prints a
markdown skeleton: every number is filled in, the prose is not. The takeaway
still has to be written by someone who read the run.

It is read-only. It never edits ``benchmarks.md`` and never touches the capture.

Usage:
    scripts/benchmarks_row.py <label|path>    # a folder under analytics_runs/
    scripts/benchmarks_row.py last            # the newest capture folder
"""

import argparse
import hashlib
import json
import os
import sys

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(
    WS, 'src', 'f1tenth_intelligence', 'llm', 'analytics_runs')
BENCH = os.path.join(WS, 'llm_analytics', 'benchmarks.md')


def newest_run():
    best, best_mtime = None, -1
    for name in os.listdir(RUNS):
        if name in ('_server', 'answer_key', 'sequential'):
            continue
        path = os.path.join(RUNS, name)
        if not os.path.isfile(os.path.join(path, 'report.json')):
            continue
        mtime = os.path.getmtime(os.path.join(path, 'report.json'))
        if mtime > best_mtime:
            best, best_mtime = path, mtime
    return best


def resolve(arg):
    if arg == 'last':
        path = newest_run()
        if path is None:
            sys.exit('no capture folder with a report.json')
        return path
    if os.path.isdir(arg):
        return os.path.abspath(arg)
    path = os.path.join(RUNS, arg)
    if os.path.isdir(path):
        return path
    sys.exit(f'no such run: {arg!r} (looked under {RUNS})')


def fmt(value, digits=1):
    if value is None:
        return 'n/a'
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('run', nargs='?', default='last',
                        help='label, path, or "last" (default)')
    args = parser.parse_args()

    path = resolve(args.run)
    label = os.path.basename(path.rstrip('/'))
    report = json.load(open(os.path.join(path, 'report.json')))
    summary = report.get('summary', {})
    session = report.get('session', {})
    server = report.get('server', {})
    props = server.get('props') or {}
    exchanges = report.get('exchanges') or []

    prompt_sha = None
    if exchanges:
        prompt_sha = exchanges[0].get('input', {}).get('system_prompt_sha256')

    commands_sha = None
    commands_path = os.path.join(path, 'commands.txt')
    if os.path.isfile(commands_path):
        commands_sha = hashlib.sha256(open(commands_path, 'rb').read()).hexdigest()

    model_path = props.get('model_path') or ''
    model = os.path.basename(model_path) if model_path else 'n/a'
    n_ctx = props.get('n_ctx', 'n/a')
    build = props.get('build_info')

    wall = summary.get('wall_ms') or {}
    airlock = summary.get('airlock') or {}
    by_error = airlock.get('by_error') or {}
    errors = ', '.join(f'{k} {v}' for k, v in by_error.items()) or '—'

    eval_path = os.path.join(path, 'eval.json')
    graded = None
    if os.path.isfile(eval_path):
        graded = json.load(open(eval_path)).get('totals') or {}

    started = (session.get('started_at') or '')[:10] or 'YYYY-MM-DD'
    n_cmd = summary.get('exchanges', 'n/a')
    speeds = summary.get('predicted_per_second') or {}
    decode = speeds.get('mean') if isinstance(speeds, dict) else speeds
    lines = [
        f'### {started} · `{label}` — {n_cmd} '
        f'{"command" if n_cmd == 1 else "commands"}, {model}',
        '',
        '| Field | Value |',
        '|---|---|',
        f'| capture | `analytics_runs/{label}/` (`report.json`'
        + (', `eval.json`' if graded is not None else '') + ') |',
        f'| model | `{model}` @ {n_ctx}'
        + (f' (build `{build}`)' if build else '') + ' |',
        f'| prompt sha256 | `{(prompt_sha or "n/a")[:12]}` |',
        f'| commands sha256 | `{(commands_sha or "n/a")[:12]}` |',
        f'| exchanges / failures / retries | {fmt(summary.get("exchanges"))} / '
        f'{fmt(summary.get("failures"))} / {fmt(summary.get("retries"))} |',
        f'| JSON valid | {fmt(summary.get("json_valid"))}/'
        f'{fmt(summary.get("exchanges"))} |',
        f'| airlock | {fmt(airlock.get("accepted"))} accepted / '
        f'{fmt(airlock.get("rejected"))} rejected ({errors}) |',
        f'| wall ms median / p95 / mean | {fmt(wall.get("median"))} / '
        f'{fmt(wall.get("p95"))} / {fmt(wall.get("mean"))} |',
        f'| wall duration | {fmt(session.get("duration_s"))} s |',
        f'| decode (mean) | {fmt(decode)} t/s |',
    ]
    if graded is not None:
        lines.append(
            f'| graded (manoeuvre / exact) | {fmt(graded.get("correct_manoeuvre"))}/'
            f'{fmt(graded.get("judged"))} / {fmt(graded.get("correct_exact"))}/'
            f'{fmt(graded.get("judged"))} |')
        blame = graded.get('by_blame') or {}
        fails = graded.get('by_failure') or {}
        if blame or fails:
            lines.append(
                f'| failures / blame | '
                + ', '.join(f'{k} {v}' for k, v in fails.items())
                + ' / ' + ', '.join(f'{k} {v}' for k, v in blame.items()) + ' |')
    else:
        lines.append('| graded | no `eval.json` (no key for this corpus, or not graded) |')

    lines += [
        '',
        '**Takeaway.** <one or two sentences: what this run shows, and what it '
        'changes next. Write it from the numbers above, not from memory.>',
        '',
        f'_Skeleton generated by `scripts/benchmarks_row.py`; replace the '
        f'takeaway, keep the numbers. Mention `{label}` so `check.sh runs-logged` '
        f'finds it._',
    ]
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
