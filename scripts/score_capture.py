#!/usr/bin/env python3
"""Grade a capture against the answer key. Offline: no server, no ROS.

    scripts/score_capture.py src/f1tenth_intelligence/llm/analytics_runs/2026-11-28-50prompts
    scripts/score_capture.py <capture>/events.jsonl --key <path/to/key.json>

Reads `events.jsonl` (it already holds `input.command` and `thought.raw_output`
for every exchange), compares each plan against
`analytics_runs/answer_key/key_<commands_sha256[:12]>.json`, and writes
`eval.json` + `eval.md` beside the capture.

Two verdicts per command, deliberately (answer_key/README.md, R4):

- exact      same phases, same `thresh` everywhere, same `unsupported`
- manoeuvre  same modes in order, same `dir`/`target`/`guard`; `thresh` is
             compared only where the key states one, `unsupported` ignored

`manoeuvre` is the headline: the translator fills `thresh` from config, so
scoring `{"guard": "wall"}` against `{"guard": "wall", "thresh": 3.0}` as wrong
would punish the model for a correct answer.

Blame separates the two failure families the project already distinguishes:

- `model`   the plan is wrong and the contract is sound
- `system`  the model was right and the pipeline was wrong (BUG-02, ruling R2:
            the prompt promises `front_object` a 1.0 default that no layer
            implements)

Nothing here imports `test/` — the fixtures under it are inherited and may
encode stale expectations (ruling R5).
"""

import argparse
import hashlib
import json
import pathlib
import sys

KEYDIR = 'answer_key'
EXACT = 'exact'
MANOEUVRE = 'manoeuvre'


# --------------------------------------------------------------------------
# loading
# --------------------------------------------------------------------------
def parse_intent(text):
    """First JSON value in the model output, the way the node's raw_decode does.

    Returns (intent, None) or (None, reason).
    """
    if not isinstance(text, str) or not text.strip():
        return None, 'empty output'
    try:
        value, _ = json.JSONDecoder().raw_decode(text.strip())
    except ValueError as exc:
        return None, f'no JSON value: {exc}'
    if not isinstance(value, dict):
        return None, f'intent is a {type(value).__name__}, not an object'
    return value, None


def resolve_capture(arg):
    """Accept a run folder or an events.jsonl path; return (folder, events)."""
    path = pathlib.Path(arg).expanduser().resolve()
    if path.is_dir():
        events = path / 'events.jsonl'
    elif path.name == 'events.jsonl':
        events = path
        path = path.parent
    else:
        raise SystemExit(f'{arg}: not a run folder or an events.jsonl')
    if not events.is_file():
        raise SystemExit(f'{events}: missing')
    return path, events


def capture_commands_sha(folder):
    """The sha of the input this capture measured, from report.json or commands.txt."""
    report = folder / 'report.json'
    if report.is_file():
        try:
            session = json.loads(report.read_text(encoding='utf-8')).get('session') or {}
            sha = session.get('commands_sha256')
            if sha:
                return sha
        except (ValueError, OSError):
            pass
    commands = folder / 'commands.txt'
    if commands.is_file():
        return hashlib.sha256(commands.read_bytes()).hexdigest()
    raise SystemExit(f'{folder}: no report.json commands_sha256 and no commands.txt')


def find_key(folder, sha_full):
    """Walk up from the capture to analytics_runs/, then look in its answer_key/.

    Returns None when there is no key: an ad-hoc sweep of a different command
    file legitimately has none, and the caller decides whether that is an error
    (manual `grade`) or a skip (the automatic hook in scripts/analytics.sh).
    """
    name = f'key_{sha_full[:12]}.json'
    for parent in [folder] + list(folder.parents):
        candidate = parent / KEYDIR / name
        if candidate.is_file():
            return candidate
        if parent.name == 'analytics_runs':
            break
    return None


# --------------------------------------------------------------------------
# comparison
# --------------------------------------------------------------------------
def _thresh_equal(a, b):
    try:
        return abs(float(a) - float(b)) < 1e-9
    except (TypeError, ValueError):
        return False


def phase_matches(actual, expected, strict):
    """One phase against the key's phase. `strict` is the exact verdict."""
    if actual.get('mode') != expected.get('mode'):
        return False
    for key in ('guard', 'dir', 'target'):
        if key in expected:
            if actual.get(key) != expected[key]:
                return False
        elif strict and key in actual:
            return False
    if 'thresh' in expected:
        if 'thresh' not in actual or not _thresh_equal(actual['thresh'], expected['thresh']):
            return False
    elif strict and 'thresh' in actual:
        return False
    return True


def plan_matches(actual, expected, strict):
    if len(actual) != len(expected):
        return False
    return all(phase_matches(a, e, strict) for a, e in zip(actual, expected))


def _unsupported_matches(actual, expected):
    return sorted(map(str, actual or ())) == sorted(map(str, expected or ()))


def _r2_blame(actual_plan, entry):
    """BUG-02 (ruling R2): a promised `front_object` default that does not exist.

    Only that one shape counts as a system failure: the key expected
    `front_object` with the documented default, and the model emitted the same
    guard without the number. A spoken threshold that the model dropped is a
    model error, not this.
    """
    if entry.get('thresh_source') != 'default':
        return False
    expected = entry.get('plan') or []
    for i, exp in enumerate(expected):
        if exp.get('mode') != 'straight' or exp.get('guard') != 'front_object':
            continue
        if i >= len(actual_plan):
            return False
        act = actual_plan[i]
        if act.get('mode') == 'straight' and act.get('guard') == 'front_object' \
                and 'thresh' not in act:
            return True
    return False


def grade(intent, reason, entry):
    """Return the verdict dict for one exchange against one key entry."""
    out = {'verdict': 'wrong', 'failure': None, 'blame': 'model',
           'correct_exact': False, 'correct_manoeuvre': False}

    if entry.get('expect') is None:
        out.update(verdict='unjudged')
        return out

    if reason is not None:
        out['failure'] = 'malformed'
        return out

    actual_plan = intent.get('plan') if isinstance(intent.get('plan'), list) else []

    if entry['expect'] == 'refuse':
        if actual_plan:
            out['failure'] = 'accepted_wrong'
        elif not (intent.get('unsupported') or []):
            # an empty plan that names nothing is not a refusal, it is a give-up
            out['failure'] = 'empty_refusal'
        else:
            out.update(verdict='correct', correct_exact=True, correct_manoeuvre=True,
                       blame=None)
        return out

    expected = entry.get('plan') or []
    if not actual_plan:
        out['failure'] = 'refused_wrong'
        return out

    out['correct_manoeuvre'] = plan_matches(actual_plan, expected, strict=False)
    out['correct_exact'] = (
        out['correct_manoeuvre']
        and plan_matches(actual_plan, expected, strict=True)
        and _unsupported_matches(intent.get('unsupported'), entry.get('unsupported'))
    )
    if out['correct_manoeuvre']:
        out['verdict'] = 'correct'
        out['blame'] = None
    else:
        out['failure'] = 'wrong_plan'
        if _r2_blame(actual_plan, entry):
            out['blame'] = 'system'
    return out


# --------------------------------------------------------------------------
# report
# --------------------------------------------------------------------------
def score(events_path, key):
    by_command = {c['command'].strip(): c for c in key['commands']}
    rows, seen = [], set()

    with open(events_path, encoding='utf-8') as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            command = (rec.get('input') or {}).get('command')
            if not command:
                continue
            entry = by_command.get(command.strip())
            if entry is None:
                rows.append({'command': command, 'verdict': 'not_in_key',
                             'failure': None, 'blame': None})
                continue
            seen.add(entry['index'])
            text = (rec.get('thought') or {}).get('raw_output')
            intent, reason = parse_intent(text)
            verdict = grade(intent, reason, entry)
            verdict.update(
                index=entry['index'], command=command,
                interpretive=bool(entry.get('interpretive')),
                expected=entry.get('plan') if entry['expect'] == 'plan' else entry['expect'],
                expected_refusal_kind=entry.get('refusal_kind'),
                actual_plan=(intent or {}).get('plan'),
                why=entry.get('why'))
            rows.append(verdict)

    unjudged = [c['index'] for c in key['commands'] if c.get('expect') is None and c['index'] in seen]
    return rows, unjudged


def totals(rows, unjudged):
    judged = [r for r in rows if r.get('verdict') in ('correct', 'wrong')]
    failures = {}
    for r in judged:
        if r.get('failure'):
            failures[r['failure']] = failures.get(r['failure'], 0) + 1
    blames = {}
    for r in judged:
        if r.get('verdict') == 'wrong':
            blames[r['blame']] = blames.get(r['blame'], 0) + 1
    return {
        'exchanges': len(rows),
        'judged': len(judged),
        'unjudged': len(unjudged),
        'not_in_key': sum(1 for r in rows if r.get('verdict') == 'not_in_key'),
        'correct_manoeuvre': sum(1 for r in judged if r.get('correct_manoeuvre')),
        'correct_exact': sum(1 for r in judged if r.get('correct_exact')),
        'interpretive_failures': sum(
            1 for r in judged if r.get('verdict') == 'wrong' and r.get('interpretive')),
        'by_failure': dict(sorted(failures.items())),
        'by_blame': dict(sorted(blames.items())),
    }


def _render_phase_list(phases):
    if phases is None:
        return '—'
    return '`' + json.dumps(phases, ensure_ascii=False) + '`'


def _render_expected(row):
    expected = row.get('expected')
    if expected == 'refuse':
        kind = row.get('expected_refusal_kind')
        return 'refuse' + (f' ({kind})' if kind else '')
    return _render_phase_list(expected)


def _render_actual(row):
    if 'actual_plan' not in row:
        return '—'
    return _render_phase_list(row.get('actual_plan'))


def write_markdown(path, rows, t, meta):
    lines = ['# eval — correctness against the answer key', '']
    lines += [f'- capture: `{meta["capture"]}`',
              f'- key: `{meta["key"]}`',
              f'- commands sha256: `{meta["commands_sha256"][:12]}`',
              f'- key sha256: `{meta["key_sha256"][:12]}` (rulings: {meta["rulings"]})',
              f'- judged: **{t["judged"]}** · unjudged: {t["unjudged"]} · not in key: {t["not_in_key"]}', '']
    lines += ['| Metric | Value |', '|---|---|',
              f'| **manoeuvre correct** | **{t["correct_manoeuvre"]}/{t["judged"]}** |',
              f'| exact correct | {t["correct_exact"]}/{t["judged"]} |',
              f'| failures | {t["by_failure"] or "—"} |',
              f'| of which interpretive (R6) | {t["interpretive_failures"]} |',
              f'| blame | {t["by_blame"] or "—"} |', '']
    lines += ['| # | Command | Verdict | Failure | Blame | Expected | Actual |',
              '|--:|---|---|---|---|---|---|']
    for r in rows:
        verdict = r.get('verdict')
        if verdict in ('correct', 'wrong'):
            mark = 'correct' if r.get('correct_manoeuvre') else '**wrong**'
        else:
            mark = verdict
        lines.append('| {} | {} | {} | {} | {} | {} | {} |'.format(
            r.get('index', '—'), r['command'].replace('|', '\\|'), mark,
            r.get('failure') or '—', r.get('blame') or '—',
            _render_expected(r), _render_actual(r)))
    pathlib.Path(path).write_text('\n'.join(lines) + '\n', encoding='utf-8')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('capture', help='run folder or its events.jsonl')
    ap.add_argument('--key', help='answer key; default: answer_key/key_<sha12>.json above the capture')
    ap.add_argument('--out', help='eval.json path; default: beside the capture')
    ap.add_argument('--quiet', action='store_true',
                    help='print only the summary line (no paths)')
    args = ap.parse_args(argv)

    folder, events = resolve_capture(args.capture)
    sha = capture_commands_sha(folder)
    if args.key:
        key_path = pathlib.Path(args.key).expanduser()
        if not key_path.is_file():
            raise SystemExit(f'{key_path}: no such key')
    else:
        key_path = find_key(folder, sha)
        if key_path is None:
            message = f'no answer key for {sha[:12]} ({KEYDIR}/key_{sha[:12]}.json)'
            print(f'{message} — grading skipped')
            return 3
    key_bytes = key_path.read_bytes()
    key = json.loads(key_bytes.decode('utf-8'))
    if 'commands' not in key or 'commands_sha256' not in key:
        raise SystemExit(f'{key_path}: not an answer key')

    if key['commands_sha256'] != sha:
        raise SystemExit(
            'key is for commands_sha256 {} but the capture measured {} — refusing '
            'to grade across corpora'.format(key['commands_sha256'][:12], sha[:12]))

    rows, unjudged = score(events, key)
    t = totals(rows, unjudged)
    meta = {
        'capture': str(folder),
        'key': str(key_path),
        'commands_sha256': sha,
        # the eval must name the key bytes that graded it: rulings change, and
        # a number you cannot re-derive is a number you cannot defend
        'key_sha256': hashlib.sha256(key_bytes).hexdigest(),
        'rulings': [r['id'] for r in key.get('rulings', [])],
    }

    out = pathlib.Path(args.out) if args.out else folder / 'eval.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    payload = {'session': meta, 'totals': t, 'unjudged_indices': unjudged,
               'commands': rows}
    out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    write_markdown(out.with_suffix('.md'), rows, t, meta)

    print('judged {} | manoeuvre {}/{} | exact {}/{} | failures {} | blame {}'.format(
        t['judged'], t['correct_manoeuvre'], t['judged'], t['correct_exact'], t['judged'],
        t['by_failure'] or '-', t['by_blame'] or '-'))
    if not args.quiet:
        print(f'wrote {out} and {out.with_suffix(".md")}')
    return 0 if t['correct_manoeuvre'] == t['judged'] else 1


if __name__ == '__main__':
    sys.exit(main())
