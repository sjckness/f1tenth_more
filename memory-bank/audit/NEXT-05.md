# NEXT-05 — audit

- Audited: 2026-12-14 (re-audit 3), code commit uncommitted (HEAD `54e10568`, working tree dirty)
- Verdict: FIX THESE

| # | Item | Verdict | Evidence |
|---|---|---|---|
| 1 | gate | PASS | `scripts/check.sh` (re-run) → `9 passed, 0 failed, 2 warning(s)`; the new `runs-logged` check prints `PASS runs-logged every capture is named in benchmarks.md`; warnings are the two known baseline ones (`budgets progress.md has 14 bullets (rule: last 10)`, `runs 1 capture(s) predate the input snapshot (NEXT-02-first-capture)`) |
| 2 | report | PASS | `memory-bank/queue/NEXT-05.report.md` updated: `check.sh: 9 passed, 0 failed, 2 warnings`, lists the 10-check gate and `scripts/benchmarks_row.py`, and now names the workflow scaffolding; load-bearing claims reproduce: test log `341 passed, 25 skipped` (366 collected), prompt-sha `84ab53aa1ea8`, `analytics_runs/` untouched |
| 3 | diff scope | PASS | uncommitted, no brief (task predates the queue convention); no changes under `analytics_runs/` or `prompts/`; no test file deleted; new files are `scripts/check.sh`, `scripts/benchmarks_row.py`, queue/audit/agent scaffolding, all named in report or context |
| 4 | acceptance | PASS | row's Done when `colcon_build.sh test --packages-select llm` green → `check.sh` `PASS tests 341 passed`; log `341 passed, 25 skipped`; stale payload assertions path-aware and prompt-example count `17` |
| 5 | planner row | PENDING | `llm_analytics/planner.md:74` NEXT-05 is still `Idea`, Evidence `—`; no code commit sha exists yet. Cleared by the integration pass after the human commits the code |
| 6 | log + changelog | PENDING | no diff on `llm_analytics/planner_log.md`, `llm_analytics/benchmarks.md`, or `changelog.md`; append-only holds trivially; `benchmarks.md` row not required (no run and no `prompts/` or `llm/llm_analytics.py` change). Cleared by the bookkeeping pass |
| 7 | docs match code | FAIL | `memory-bank/01-index.md:60,74` names `scripts/check.sh` and `.opencode/`, and `memory.md:99-103` remains corrected, but the new `scripts/benchmarks_row.py` is not indexed (and the gate row does not mention the new `runs-logged` check). `check.sh` `PASS pointers` still holds |
| 8 | housekeeping | PENDING | `memory-bank/progress.md` unchanged (14 bullets, cap 10): bullet + pruning belong to the bookkeeping pass. No stray scratch files: `git status --short --untracked-files=all` shows intended files only, including `scripts/benchmarks_row.py` and `scripts/check.sh` |

## Findings
- FAIL: `memory-bank/01-index.md` — new `scripts/benchmarks_row.py` is not named (the index lists `scripts/check.sh` at line 60 and `.opencode/` at line 74, but not the benchmarks skeleton printer). Smallest fix: add a row under Non-ROS / support for `scripts/benchmarks_row.py` (and optionally mention `runs-logged` in the `scripts/check.sh` row).
- RESOLVED: `src/f1tenth_intelligence/llm/memory.md:99-103` — drift register carries the "Fixed 2026-12-14 (NEXT-05)" note; remaining items renumbered 1-5.
- RESOLVED: prior scope note — `memory-bank/queue/NEXT-05.report.md` now lists the workflow scaffolding (`.clinerules`, `.opencode/`, `opencode.json`, `active-task.md`, `01-index.md`, `structure.md`) and the new scripts.
- Baseline (not failed): the two `check.sh` warnings are the known baseline — `progress.md` 14 bullets and `NEXT-02-first-capture` lacking `commands.txt` (predates D-F).

## PENDING
- `llm_analytics/planner.md:74` NEXT-05 row: flip to `Done` with Evidence naming the code commit sha once the human commits (integration pass).
- `llm_analytics/planner_log.md`: append dated entry naming NEXT-05 and the code sha (append-only; no entry yet).
- `changelog.md`: add one dated line (bookkeeping pass).
- `memory-bank/progress.md`: add one bullet and prune to ≤10 (bookkeeping pass).
- `memory-bank/active-task.md`: close out in the bookkeeping pass if the convention requires it.
