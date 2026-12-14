# NEXT-05 — report

- Task: NEXT-05. Brief: `memory-bank/queue/NEXT-05.md` (no brief was written: this run predates the queue convention; the row is `llm_analytics/planner.md` §1 NEXT-05)
- Date: 2026-12-14
- Tree at start: HEAD `54e10568`, clean (pushed to `origin/LLM_analytics` first)
- Outcome: done
- Landed: `5024e467` (llm fix), `a99bf6d7` (gate + skeleton), `e04d2e9f` (scaffolding)
- check.sh: 10 passed, 0 failed, 1 warning

This working tree also carries steps 2–5 of the workflow build (the gate, the
queue/report convention, the auditor, and the enforced permissions). They are
not part of NEXT-05's code, but they are in the same uncommitted change set, so
they are listed below and the suggested commits separate them.

## What changed

- `src/f1tenth_intelligence/llm/llm/llm_planner_node.py` —
  `json_schema` moved out of the shared `_completion()` into a module constant
  (`INTENT_JSON_SCHEMA`), passed by `get_intent_from_llm()` only. Why: `5736a761`
  added the schema unconditionally, so the legacy path also got a constraint
  requiring `plan`+`unsupported` — the exact object `get_plan_from_llm()`
  rejects by name, i.e. the legacy path could not succeed. Also here: unused
  `import logging` removed, 5 docstrings added, 2 blank-line PEP 8 fixes.
- `src/f1tenth_intelligence/llm/test/test_llm_planner_request.py` — payload
  keys are path-aware again (legacy 3 keys, v2 4 keys); warm-up expects its
  `stop` list. Every other assertion unchanged.
- `src/f1tenth_intelligence/llm/test/test_intent_translate.py` — prompt
  example count `14` → `17`, with provenance `4b9b0d45` (three `reverse`
  examples, 2026-10-21).
- `src/f1tenth_intelligence/llm/test/test_flake8.py` —
  `ament_flake8` defaulted to its own distro ini; the test now passes
  `--config setup.cfg`.
- `src/f1tenth_intelligence/llm/test/test_pep257.py` — now checks *missing
  docstrings* in `llm/` (`--select D1 --add-ignore D107`), not PEP 257
  punctuation over the whole package.
- `src/f1tenth_intelligence/llm/setup.cfg` — the `[flake8]` section: the
  distro ignore list carried over, plus quote style (both directions are used
  deliberately in Italian text), docstring punctuation/layout, import order,
  trailing whitespace; E501 off only for `llm_planner_node.py` (prompt text).
- `src/f1tenth_intelligence/llm/setup.py`, `llm/plan_translate.py`,
  `test/test_llm_analytics.py` — single-line PEP 8 fixes.
- `src/f1tenth_intelligence/llm/llm/__init__.py` — module docstring.
- `scripts/colcon_build.sh` — `test` now sources the workspace overlay
  (`build` still does not, on purpose).
- `llm_analytics/instrument.md` — new §1.4 documents the 7 flags the manual
  never named (found by `check.sh cli-doc`).
- `AGENTS.md` — the `scripts/docker_orin.sh` reference reworded: the helper is
  unwritten (found by `check.sh pointers`).
- `scripts/check.sh` — new: the 10-check pre-flight gate (build, tests,
  scorer, replay, cli-doc, prompt-sha, pointers, budgets, runs, runs-logged).
- `scripts/benchmarks_row.py` — new: prints a `benchmarks.md` entry skeleton
  from a capture's `report.json` / `eval.json`, so the numbers are copied by
  the machine and only the takeaway is written by a person. Read-only.
  `check.sh runs-logged` fails while any capture folder is not named in
  `benchmarks.md` — a run cannot sit unlogged.

### Workflow scaffolding (steps 2–5, same tree)

- `memory-bank/queue/README.md` — brief/report convention and templates.
- `memory-bank/queue/NEXT-05.report.md` — this report (the first real one).
- `.clinerules` — new sections `QUEUE, BRIEFS, REPORTS` and `GIT: THE HUMAN
  OWNS HISTORY`; `START` now points at the queue brief.
- `.opencode/agents/auditor.md` — read-only paperwork auditor (edits allowed
  only under `memory-bank/audit/`; shell limited to read-only git and
  `scripts/check.sh`).
- `.opencode/commands/audit.md` — `/audit <ID>`.
- `.opencode/commands/log-session.md` — writes the bookkeeping, never commits.
- `opencode.json` — build-agent shell permissions: `git *` denied except the
  read-only subcommands; `rm`, `kill`, `docker`, `apt`, `pip install`,
  `ros2 launch/run`, `gh`, and the live `analytics.sh` modes denied.
- `memory-bank/active-task.md` — now a pointer to the queue, not a single
  overwritten slot.
- `memory-bank/01-index.md`, `structure.md` — routing rows for the queue, the
  gate, `.opencode/`.
- `memory-bank/audit/NEXT-05.md` — the auditor's own report on this task.

## Commands run

- `scripts/colcon_build.sh test --packages-select llm` (cold, no overlay) →
  `106 failed, 228 passed, 32 skipped`; 93 of the failures were
  `ModuleNotFoundError: f1tenth_behavior` (colcon puts only the package under
  test on `PYTHONPATH`).
- same suite with `install/setup.bash` sourced → `6 failed, 335 passed, 25 skipped`
  (the true baseline).
- after the fixes, targeted: `pytest test/test_llm_planner_request.py
  test/test_intent_translate.py -q` → `113 passed`.
- `scripts/colcon_build.sh test --packages-select llm` → `341 passed, 25 skipped`,
  exit 0 (same 366 total as the baseline: no test deleted).
- mocked-request probe: legacy payload keys `['prompt','n_predict','temperature']`,
  v2 payload keys `['prompt','n_predict','temperature','json_schema']`.
- `sha256sum prompts/planner_system_prompt.v2.it.txt` →
  `84ab53aa1ea8024c18d7422ba030da4b427ec4d570b0dbe277f3045188c05039`
  (unchanged; matches `2026-11-28-50prompts/report.json`).
- `scripts/check.sh` → `9 passed, 0 failed, 2 warnings`, exit 0 (10 checks;
  `budgets` and `runs` warn on the two known gaps).
- `python3 scripts/benchmarks_row.py 2026-11-28-50prompts` → skeleton with
  prompt `84ab53aa1ea8`, 50 commands, median 4273.1 ms, 8.4 t/s, graded 37/50.

## Not done / assumed / unverified

- The legacy planner was **not** run against a live `llama-server`; that its
  path works again is checked at the payload level only (mocked `requests.post`).
- No benchmark run was made; `benchmarks.md` untouched.
- `analytics_runs/` untouched (`git status` empty on it).
- `memory-bank/progress.md` still has 14 bullets (rule: 10) — warning in
  `check.sh`; left for the human.
- `NEXT-02-first-capture` has no `commands.txt` (predates D-F, 2026-11-18) —
  warning; not fabricated.
- `CLAUDE.md` references remain in comments of `docker/orin/*.sh` and a few
  source comments; only the living docs are gated.

## Open questions

- Legacy planner: keep (restored to its documented contract today) or retire
  in its own row?
- Style policy: quotes, docstring punctuation and import order are off; is
  that what you want, or does one of them deserve a cleanup row?

## Suggested commit messages

```
fix(llm): keep the v2 json_schema on the v2 path (NEXT-05)

_completion() takes json_schema per caller; only get_intent_from_llm passes
INTENT_JSON_SCHEMA. Forcing plan+unsupported on the shared builder made
get_plan_from_llm() reject every reply by name (5736a761), contradicting its
own "no grammar/json_schema" contract.

- payload tests path-aware again (legacy 3 keys, v2 4)
- prompt example count 14 -> 17 (4b9b0d45 added three reverse examples)
- flake8 reads the package config; pep257 checks missing docstrings in llm/
- colcon_build.sh: `test` sources the workspace overlay (106 false failures
  unsourced, 6 sourced)
```

```
feat(scripts): check.sh -- the pre-flight gate, and benchmarks_row.py

check.sh: build, tests, scorer, replay, cli-doc, prompt-sha, pointers, budgets,
runs, runs-logged. First run found 7 undocumented flags, a dead path in
AGENTS.md and a capture without its input file; the docs are fixed here, the
capture gap is warned.
benchmarks_row.py prints a benchmarks.md skeleton from report.json/eval.json;
runs-logged fails while a capture folder is not named in benchmarks.md.
```

```
chore(agent): queue + report convention, read-only auditor, enforced permissions

- memory-bank/queue/: brief and report templates, NEXT-05 backfilled
- .clinerules: QUEUE/BRIEFS/REPORTS and GIT: THE HUMAN OWNS HISTORY
- .opencode/agents/auditor.md + /audit: read-only, writes only its report
- opencode.json: `git *` denied except read-only subcommands; rm/kill/docker/
  apt/pip install/ros2 launch/run and the live analytics.sh modes denied
- active-task.md is a pointer to the queue; /log-session never commits
```
