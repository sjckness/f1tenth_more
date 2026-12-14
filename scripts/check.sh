#!/usr/bin/env bash
# scripts/check.sh -- the pre-flight gate for the LLM work.
#
# One command, no arguments, ~1 minute, no GPU and no llama-server. It answers
# one question: did this change break anything? Every check is independent and
# all of them run before the exit code is decided, because a half-full report
# is worse than a slow one.
#
# Why these checks and not others:
#   * build/tests: the package must import and its suite must pass. The suite
#     is what caught the json_schema regression that had made the legacy
#     planner impossible to run (NEXT-05).
#   * scorer: scripts/score_capture.py decides whether a plan is correct; a
#     bug there silently rewrites thesis conclusions, so its own tests run.
#   * replay: an old capture must read back the same. This is the check that
#     protects the benchmarks: it is the only one that compares *evidence*
#     against itself.
#   * cli-doc: the 19 flags are the tool's contract; a flag that exists and is
#     undocumented is a trap for the next session.
#   * prompt-sha: the v2 prompt is the identity of every benchmark arm. It is
#     pinned here on purpose: changing it must be a deliberate act that also
#     updates this file and writes a benchmarks.md row.
#   * pointers: every file path a doc names must exist. `CLAUDE.md` was renamed
#     to `AGENTS.md` and 18 files kept pointing at the old name.
#   * budgets/runs: the memory-bank caps and the run-folder contract, made
#     countable.
#   * runs-logged: every capture folder is named in benchmarks.md, so a run
#     cannot sit unlogged -- the gate fails until its row exists.
#
# What it deliberately does not do: start the server, launch the stack, run a
# sweep, touch analytics_runs/, or write git state. Everything it writes goes
# to a mktemp directory that is removed on exit.
#
# Exit codes: 0 all checks passed (warnings allowed), 1 something failed,
# 2 usage.

set -uo pipefail

ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
pkg="$ws/src/f1tenth_intelligence/llm"
runs="$pkg/analytics_runs"
tmp="$(mktemp -d "${TMPDIR:-/tmp}/f1tenth-check.XXXXXX")"
trap 'rm -rf "$tmp"' EXIT

# The v2 prompt is the identity of every benchmark arm: every capture records
# its sha256, and a changed prompt makes the numbers incomparable. Bump this
# only together with a new analytics_runs/ capture and a benchmarks.md row.
PROMPT_SHA_PIN="84ab53aa1ea8024c18d7422ba030da4b427ec4d570b0dbe277f3045188c05039"
PROMPT_FILE="$pkg/prompts/planner_system_prompt.v2.it.txt"
CLI_FLAG_PIN=19

# A cold shell must work: source ROS, then this workspace if it is built.
unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH 2>/dev/null || true
export PYTHONNOUSERSITE=1
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "$ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$ws/install/setup.bash"
fi
set -u

pass=0
fail=0
warn=0
failed=()

# The python checks use the same pinned venv as the build. On a fresh clone it
# does not exist yet; any colcon_build.sh call creates it.
if [ ! -x "$ws/.venv-build/bin/python3" ]; then
  "$ws/scripts/colcon_build.sh" list >/dev/null 2>&1 || true
fi

ok()   { printf 'PASS  %-10s %s\n' "$1" "$2"; pass=$((pass + 1)); }
bad()  { printf 'FAIL  %-10s %s\n' "$1" "$2"; fail=$((fail + 1)); failed+=("$1"); }
warn() { printf 'WARN  %-10s %s\n' "$1" "$2"; warn=$((warn + 1)); }
detail() { sed 's/^/      /' | tail -n "${1:-15}"; }

# ---------------------------------------------------------------- checks ----

check_build() {
  if "$ws/scripts/colcon_build.sh" build --packages-select llm \
      >"$tmp/build.log" 2>&1; then
    ok build "llm"
  else
    bad build "build failed"
    detail 20 <"$tmp/build.log"
  fi
}

check_tests() {
  local log="$tmp/tests.log" n
  if ! "$ws/scripts/colcon_build.sh" test --packages-select llm \
      --event-handlers console_direct+ >"$log" 2>&1; then
    bad tests "colcon test failed"
    grep -E '^(FAILED|[0-9]+ failed)' "$log" | head -10 | detail 10
    return
  fi
  n="$(grep -oE '[0-9]+ passed' "$log" | tail -1 | grep -oE '[0-9]+')"
  if [ -z "${n:-}" ] || [ "$n" -eq 0 ]; then
    # The trap AGENTS.md names: a suite that runs nothing still prints OK.
    bad tests "0 tests ran -- 'green' with nothing executed"
    return
  fi
  ok tests "$n passed"
}

check_scorer() {
  local log="$tmp/scorer.log"
  if "$ws/.venv-build/bin/python3" -m pytest "$ws/scripts/test_score_capture.py" \
      -q >"$log" 2>&1; then
    ok scorer "$(grep -oE '[0-9]+ passed' "$log" | tail -1)"
  else
    bad scorer "score_capture tests failed"
    detail 15 <"$log"
  fi
}

# The stable projection of a capture: counts, request identity and the input's
# own hashes. Timings and wall_ms are excluded on purpose -- they differ per
# replay and are not what "reads back the same" means.
project_replay() {
  "$ws/.venv-build/bin/python3" - "$@" <<'PY'
import json
import sys


def projection(doc):
    return {
        'summary': doc.get('summary'),
        'exchanges': [
            {
                'index': e.get('index'),
                'kind': e.get('kind'),
                'path': e.get('request', {}).get('path'),
                'body_sha256': e.get('request', {}).get('body_sha256'),
                'params': e.get('request', {}).get('params'),
                'prompt_sha256': e.get('input', {}).get('system_prompt_sha256'),
                'command': e.get('input', {}).get('command'),
                'well_formed': e.get('input', {}).get('well_formed'),
            }
            for e in doc.get('exchanges', [])
        ],
    }


mode, a, b = sys.argv[1], sys.argv[2], sys.argv[3]
if mode == 'dump':
    print(json.dumps(projection(json.load(open(a))), sort_keys=True, indent=1))
    sys.exit(0)

left = projection(json.load(open(a)))
right = projection(json.load(open(b)))
if left == right:
    sys.exit(0)
if left['summary'] != right['summary']:
    print('summary differs:')
    print(json.dumps({'committed': left['summary'], 'replayed': right['summary']}, indent=1))
lx, rx = left['exchanges'], right['exchanges']
if len(lx) != len(rx):
    print(f'exchange count differs: committed {len(lx)}, replayed {len(rx)}')
for i, (one, two) in enumerate(zip(lx, rx)):
    if one != two:
        print(f'first exchange that differs: {i}')
        for key in one:
            if one[key] != two[key]:
                print(f'  {key}: committed={one[key]!r} replayed={two[key]!r}')
        break
sys.exit(1)
PY
}

check_replay() {
  local newest events committed log rc
  newest="$(for d in "$runs"/*/; do
              [ -f "$d/events.jsonl" ] || continue
              printf '%s %s\n' "$(stat -c %Y "$d/events.jsonl")" "$d"
            done | sort -rn | head -1 | cut -d' ' -f2-)"
  if [ -z "${newest:-}" ]; then
    warn replay "no capture with events.jsonl"
    return
  fi
  events="$newest/events.jsonl"
  committed="$newest/replayed.json"
  log="$tmp/replay.log"

  if ! ros2 run llm llm_analytics --replay "$events" \
      --out "$tmp/replayed.json" >"$log" 2>&1; then
    bad replay "replay of $(basename "$newest") failed"
    detail 15 <"$log"
    return
  fi
  if [ ! -f "$committed" ]; then
    local n
    n="$("$ws/.venv-build/bin/python3" -c 'import json,sys; print(len(json.load(open(sys.argv[1])).get("exchanges", [])))' "$tmp/replayed.json")"
    ok replay "$n exchanges read back (no committed replayed.json to compare)"
    return
  fi
  if project_replay compare "$committed" "$tmp/replayed.json" >"$tmp/replay.diff" 2>&1; then
    ok replay "$(basename "$newest") identical"
  else
    bad replay "$(basename "$newest") does not read back the same"
    detail 12 <"$tmp/replay.diff"
  fi
}

check_cli_doc() {
  local log="$tmp/help.log" n missing=""
  if ! ros2 run llm llm_analytics --help >"$log" 2>&1; then
    bad cli-doc "could not run 'llm_analytics --help' (is llm built?)"
    detail 8 <"$log"
    return
  fi
  n="$(grep -oE '^[[:space:]]+--[a-z0-9-]+' "$log" | tr -d ' ' | sort -u | wc -l)"
  if [ "$n" -ne "$CLI_FLAG_PIN" ]; then
    bad cli-doc "CLI has $n flags, pinned $CLI_FLAG_PIN -- update instrument.md and this pin"
    return
  fi
  while read -r flag; do
    grep -qF -- "$flag" "$ws/llm_analytics/instrument.md" || missing="$missing $flag"
  done < <(grep -oE '^[[:space:]]+--[a-z0-9-]+' "$log" | tr -d ' ' | sort -u)
  if [ -n "$missing" ]; then
    bad cli-doc "flags missing from instrument.md:$missing"
    return
  fi
  ok cli-doc "$n flags, all documented"
}

check_prompt_sha() {
  local got
  got="$(sha256sum "$PROMPT_FILE" | cut -d' ' -f1)"
  if [ "$got" = "$PROMPT_SHA_PIN" ]; then
    ok prompt-sha "v2 prompt unchanged (${got:0:12})"
  else
    bad prompt-sha "v2 prompt changed (${got:0:12} != ${PROMPT_SHA_PIN:0:12}) -- every past benchmark arm becomes incomparable; write a benchmarks.md row and update PROMPT_SHA_PIN in this file"
  fi
}

# Dead pointers: a doc that names a path is a promise that the path exists.
# Scanned: the living docs an agent reads to decide what to do. Deliberately
# not scanned: progress.md (historical bullets), planner_log.md and
# benchmarks.md (append-only evidence, whose entries say "paths are as of
# their date" -- correcting history is worse than a stale pointer in it).
check_pointers() {
  local log="$tmp/pointers.log"
  local files=(
    "$ws/AGENTS.md" "$ws/structure.md"
    "$ws/memory-bank/01-index.md" "$ws/memory-bank/02-architecture.md"
    "$ws/memory-bank/03-decision-log.md" "$ws/memory-bank/active-task.md"
    "$ws/llm_analytics/README.md" "$ws/llm_analytics/instrument.md"
    "$ws/llm_analytics/pipeline.md" "$ws/llm_analytics/planner.md"
    "$pkg/README.md" "$pkg/memory.md"
  )
  # The one rename that bit: CLAUDE.md became AGENTS.md, and comments kept
  # pointing at the old name for three days. Cheap to check, expensive to miss.
  if grep -q 'CLAUDE\.md' "${files[@]}" 2>/dev/null; then
    bad pointers "docs still name CLAUDE.md (renamed to AGENTS.md)"
    grep -n 'CLAUDE\.md' "${files[@]}" | detail 10
    return
  fi
  if "$ws/.venv-build/bin/python3" - "$ws" "${files[@]}" >"$log" 2>&1 <<'PY'
import os
import re
import sys

root = sys.argv[1]
# Only tokens that unambiguously start at the repo root: a bare name could be
# package-relative, and a generated artefact (X.md) is not a path at all.
roots = ('src/', 'scripts/', 'docs/', 'memory-bank/', 'llm_analytics/',
         'output/', 'docker/', 'tools/', 'test_campaign/', 'first_test_campaing/',
         '.opencode/', '.github/', '.devcontainer/')
token = re.compile(r'`([^`\n]+)`')
suffix = re.compile(r':[0-9]+(-[0-9]+)?$')
skipchars = set('*<>{}[]$| \t')

dead = []
for path in sys.argv[2:]:
    if not os.path.exists(path):
        continue
    for line_no, line in enumerate(open(path, encoding='utf-8'), 1):
        for raw in token.findall(line):
            candidate = suffix.sub('', raw.strip())
            if not candidate or any(c in skipchars for c in candidate):
                continue
            if candidate.startswith(roots) and not os.path.exists(
                    os.path.join(root, candidate)):
                dead.append(f'{os.path.relpath(path)}:{line_no}: {candidate}')

if dead:
    print('\n'.join(dead))
    sys.exit(1)
PY
  then
    ok pointers "all doc paths exist"
  else
    bad pointers "$(wc -l <"$log") path(s) named in docs do not exist"
    detail 20 <"$log"
  fi
}

check_budgets() {
  local f words n
  for f in "$ws/memory-bank/02-architecture.md" "$ws/memory-bank/03-decision-log.md"; do
    words="$(wc -w <"$f")"
    if [ "$words" -gt 800 ]; then
      bad budgets "$(basename "$f") is $words words (cap 800)"
      return
    fi
  done
  n="$(grep -c '^- ' "$ws/memory-bank/progress.md")"
  if [ "$n" -gt 10 ]; then
    # A warning, not a failure: pruning history is a human decision.
    warn budgets "progress.md has $n bullets (rule: last 10)"
  else
    ok budgets "word caps and progress.md ($n bullets)"
  fi
}

check_runs() {
  local d base missing need bad_count=0 warn_count=0 example=""
  for d in "$runs"/*/; do
    base="$(basename "$d")"
    case "$base" in
      _server|answer_key|sequential) continue ;;
    esac
    # The input copy landed 2026-11-18 (D-F) and the prompt snapshot
    # 2026-11-28; both were backfilled only where the recorded sha256 proved
    # the copy. A dated capture after those dates must therefore carry them.
    # Earlier and undated folders are reported once, not failed: they are
    # evidence, not work in progress, and a file missing from one cannot be
    # regenerated -- fabricating it would be worse than the gap.
    need="report.json"
    if [[ "$base" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2} ]]; then
      [[ "$base" > "2026-11-17" ]] && need="commands.txt $need"
      [[ "$base" > "2026-11-27" ]] && need="system_prompt.txt $need"
    fi
    missing=""
    for f in $need; do
      [ -f "$d$f" ] || missing="$missing $f"
    done
    if [ -n "$missing" ]; then
      bad runs "$base missing:$missing"
      bad_count=$((bad_count + 1))
      continue
    fi
    if [ ! -f "$d/commands.txt" ] || [ ! -f "$d/system_prompt.txt" ]; then
      warn_count=$((warn_count + 1))
      example="$base"
    fi
  done
  if [ "$bad_count" -eq 0 ]; then
    ok runs "every capture folder complete"
    [ "$warn_count" -gt 0 ] && \
      warn runs "$warn_count capture(s) predate the input snapshot ($example)"
  fi
}

# Every finished capture must be named in benchmarks.md. The tool writes the
# capture and the grader writes eval.*; nobody writes the thesis row except a
# person or an agent, so this is the check that makes forgetting visible.
check_runs_logged() {
  local d base log="$tmp/runs-logged.log" bench="$ws/llm_analytics/benchmarks.md"
  : >"$log"
  for d in "$runs"/*/; do
    base="$(basename "$d")"
    case "$base" in
      _server|answer_key|sequential) continue ;;
    esac
    grep -qF -- "$base" "$bench" || echo "$base" >>"$log"
  done
  for d in "$runs"/sequential/*/; do
    [ -d "$d" ] || continue
    base="$(basename "$d")"
    grep -qF -- "$base" "$bench" || echo "sequential/$base" >>"$log"
  done
  if [ -s "$log" ]; then
    bad runs-logged "$(wc -l <"$log") capture folder(s) not named in benchmarks.md"
    detail 10 <"$log"
  else
    ok runs-logged "every capture is named in benchmarks.md"
  fi
}

# ------------------------------------------------------------------ main ----

all_checks=(build tests scorer replay cli-doc prompt-sha pointers budgets runs runs-logged)

usage() {
  cat <<EOF
usage: scripts/check.sh [check ...]

Runs every pre-flight check, or only the named ones. Available:
  ${all_checks[*]}

Exit 0 if nothing failed (warnings allowed), 1 otherwise.
EOF
}

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  usage
  exit 0
fi

selected=("$@")
if [ ${#selected[@]} -eq 0 ]; then
  selected=("${all_checks[@]}")
fi

for name in "${selected[@]}"; do
  case "$name" in
    build)      check_build ;;
    tests)      check_tests ;;
    scorer)     check_scorer ;;
    replay)     check_replay ;;
    cli-doc)    check_cli_doc ;;
    prompt-sha) check_prompt_sha ;;
    pointers)   check_pointers ;;
    budgets)    check_budgets ;;
    runs)       check_runs ;;
    runs-logged) check_runs_logged ;;
    *) echo "unknown check '$name'" >&2; usage >&2; exit 2 ;;
  esac
done

printf '\n%d passed, %d failed, %d warning(s)\n' "$pass" "$fail" "$warn"
if [ "$fail" -ne 0 ]; then
  printf 'failed: %s\n' "${failed[*]}"
  exit 1
fi
