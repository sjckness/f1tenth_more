# planner_log.md — the append-only log

> **Append only, newest first, never pruned.** Split verbatim out of `planner.md` §9 on
> 2026-12-11 (session 3), because one file was carrying a year of history stacked above the
> backlog. No entry was rewritten, reordered or trimmed; only the heading above them and the
> file they live in changed.
>
> **Old section numbers still appear inside entries.** They mean what they meant when the
> entry was written. The map:
>
> | then | now |
> |---|---|
> | `planner.md` §1–§2, §2.1 | `instrument.md` |
> | `planner.md` §3 | `pipeline.md` |
> | `planner.md` §4 | `instrument.md` §3 |
> | `planner.md` §5 | `planner.md` §1 |
> | `planner.md` §6 | `planner.md` §2 |
> | `planner.md` §7 | `planner.md` §3 |
> | `planner.md` §8 | `structure.md` |
> | `planner.md` §9 | this file |
>
> **Paths inside entries are as of their date.** From 2026-12-11 (session 4) `planner.md`, `planner_log.md`,
> `benchmarks.md`, `pipeline.md` and `instrument.md` all live in `llm_analytics/`; an entry that says
> `benchmarks.md` means `llm_analytics/benchmarks.md`.
>
> A note under the old §9 heading already said the same about the 2026-11-25 renumbering;
> that note is preserved below, unedited.

## Log — append only, newest first, never pruned

*Entries older than the 2026-11-25 (session 2) entry below use the numbering of their day:
"§7" there is this log (now §9), "§8" is the bug register (now §7), "§9" is the set of
pointers (now §8). No entry text was rewritten when the log moved to the end of the file.*

### 2026-12-14 (session 5) — NEXT-05 green, and the loop around the code (gate, queue, auditor, permissions)

- **Why:** the suite was red (6 failures), so nothing could separate a break from background noise;
  and "run a task, review it, log it" had no handover format — the log protocol assumed the agent
  updates everything at session end, with no gate and no git boundary.
- **NEXT-05 — not stale tests: one regression and three slips.** `5736a761` (2026-10-20) added a
  `json_schema` requiring `plan`+`unsupported` to the shared `_completion()`, which the legacy
  planner also calls; `get_plan_from_llm()` rejects exactly that shape by name, so the legacy path
  could not succeed. The schema is now `INTENT_JSON_SCHEMA`, passed only by
  `get_intent_from_llm()`; payload tests are path-aware again (legacy 3 keys, v2 4); the
  prompt-example count 14→17 records `4b9b0d45`; flake8/pep257 read the package's `setup.cfg`
  (quote style and docstring punctuation off, docstring presence in `llm/` on);
  `scripts/colcon_build.sh test` now sources the workspace overlay (106 false failures unsourced
  vs 6 sourced). Suite: 341 passed, 25 skipped. Prompt sha unchanged `84ab53aa1ea8`.
- **The gate:** `scripts/check.sh` — 10 checks (build, tests, scorer, replay, cli-doc, prompt-sha,
  pointers, budgets, runs, runs-logged), ~40 s, no GPU or server, writes only in a tmp dir. Pins
  the v2 prompt sha and the 19-flag CLI; first run found 7 undocumented flags (now
  `instrument.md` §1.4), a dead `scripts/docker_orin.sh` path in `AGENTS.md`, and a capture
  without `commands.txt` (NEXT-02-first-capture, predates D-F — warned, not fabricated).
  `scripts/benchmarks_row.py` prints a `benchmarks.md` skeleton from `report.json`/`eval.json`;
  `runs-logged` fails while a capture folder is not named in `benchmarks.md`.
- **The loop:** `memory-bank/queue/{README.md,<ID>.md,<ID>.report.md}` — brief before code, report
  after (claims are quoted commands, never adjectives); `.clinerules` gains `QUEUE, BRIEFS,
  REPORTS` and `GIT: THE HUMAN OWNS HISTORY`; `.opencode/agents/auditor.md` + `/audit <ID>`
  (read-only, writes only `memory-bank/audit/<ID>.md`; its first runs found the `memory.md` drift
  register still listing NEXT-05 as unfixed, and `benchmarks_row.py` missing from the index);
  `opencode.json` denies `git *` except the read-only subcommands, plus rm/kill/docker/apt/
  pip-install/ros2 launch/run and the live `analytics.sh` modes; `active-task.md` is a pointer to
  the queue.
- **Commit:** `5024e467` (llm fix), `a99bf6d7` (gate + skeleton), `e04d2e9f` (scaffolding).

### 2026-12-11 (session 4) — the documents moved into `llm_analytics/`

- **Why:** eight markdown files at the workspace root, five of them about one subject. Root now
  keeps only what has to be there — `README.md`, `AGENTS.md`, `structure.md`, `changelog.md` —
  and everything else about this work is one folder with an index.
- **Moved with `git mv`** so history follows: `planner.md`, `planner_log.md`, `benchmarks.md`,
  `pipeline.md` and `docs/instrument.md` → `llm_analytics/`. The new `llm_analytics/README.md`
  indexes them and gives the reading order.
- **Three homes, now explicit** in `structure.md`: `src/f1tenth_intelligence/llm/{README,memory}.md`
  are the **code**, `llm_analytics/` is the **experiment**, `memory-bank/` is the agent's **state**.
- **References updated** in the same commit: `structure.md`, `AGENTS.md`,
  `.opencode/commands/log-session.md`, `memory-bank/{01-index,03-decision-log}.md`, the
  `models.yaml` comment, and the five files' own cross-references (`docs/instrument.md` →
  `instrument.md`, now that they share a directory).
- **Historical references left alone:** the 23 paths inside entries still read `benchmarks.md` and
  so on. A note at the top of this file says paths are as of their date and that the five now live
  in `llm_analytics/`. Verified: entries from 2026-11-28 down are byte-identical, every `§N`
  reference resolves, 18/18 scorer tests pass.
- **Commit:** `b3b81d93`.

### 2026-12-11 (session 3) — `planner.md` split by lifetime (plan / instrument / log)

- **Why:** one file, 1106 lines, eight jobs. Reaching the backlog meant scrolling past 431 lines
  of history, and the same question — "where do I read about X?" — had three answers.
- **The split:** `planner.md` (327 lines) keeps what *changes* — §0, backlog §1, decisions §2,
  bugs + rulings §3, pointers §4. `planner_log.md` keeps what *happened* — the old §9, moved as
  one block. `instrument.md` keeps what the *tool does* — old §1, §2 and §4, with §4
  renumbered §3.
- **Dropped, not moved:** old §3, the pipeline summary, because `pipeline.md` owns it. Its five
  `RESULT` statuses were added to `pipeline.md` §4 *first*, so the drop lost nothing.
- **Renumbering:** old §5→§1, §6→§2, §7→§3. Every **live** pointer was updated in the same commit
  — `AGENTS.md`, `structure.md`, `benchmarks.md`, `memory-bank/{01-index,03-decision-log}.md`,
  `.opencode/commands/log-session.md`, the `models.yaml` comment. References *inside* log entries
  were left alone: the old→new map is at the top of this file.
- **Verified, not assumed:** the log body is byte-identical to the old §9 block; all 954
  non-blank lines of the old file are accounted for (61 differ, each a deliberate rename, moved
  pointer or updated reference); every bare `§N` reference in the new files resolves to a
  section that exists.
- **Not changed:** not one log entry, not one backlog row, not one decision or ruling. This was a
  move, not an edit.
- **Commit:** `116c5c58`.

### 2026-12-11 (session 2) — grading is part of `analytics.sh`, not a second command

- **Why:** after the key and the scorer existed, grading was still a second command that
  had to be remembered after every run — exactly the failure class D-F was written about
  ("the step somebody must remember is the step that goes missing"). A benchmark that
  measures latency and forgets to measure correctness is the situation this whole day was
  meant to end.
- **Where it lives now:** `scripts/analytics.sh grade [<label|path>|--last]`, a reading mode
  beside `replay`, plus an automatic hook after `cmd_one`, `cmd_sweep`, `cmd_exec`,
  `cmd_idle` and each `compare_one` arm. `compare` closes with
  `correctness   A 37/50 · B 27/50`.
- **The rule that makes it safe:** the automatic hook **never changes a run's exit
  status**. `grade_run()` swallows every outcome and returns 0 — a missing key, a scorer
  bug, a malformed capture are reported, never fatal — because otherwise `compare`'s
  `rc_a`/`rc_b` logic would start reacting to the grader instead of the model. The `grade`
  *mode* is the one that propagates status: `0` all correct, `1` some wrong, `3` no key.
- **Tool change:** `score_capture.py` gained `--quiet` (only the summary line, so the
  wrapper owns the layout) and `find_key()` now returns `None` instead of exiting, so
  "this corpus has no key" is a decision for the caller rather than an error inside a
  helper. Two tests replaced one; **18/18**.
- **Verified offline** (no server on this host): `grade` on a keyed capture (rc 1, the
  37/50 line + `eval.md` path), on a keyless one (clear skip, rc 3), with `--no-grade`
  (silent, rc 0), and the `grade_run` body executed in isolation for all three cases plus
  `correctness_line` (37/50, 27/50). **Not verified live:** that the hook fires inside a
  real `sweep` — it needs a `llama-server`, and the body is the same function tested above.
- **Docs:** `.clinerules` analytics protocol gains rule 8; `planner.md` §2 gains the
  `grade` row; `structure.md` says `analytics.sh` also grades.
- **Commit:** `327eca52` — the mode, the hook, `--quiet`, and the test reshuffle.

### 2026-12-11 — the answer key: question 3 gets an instrument (D-H…D-K, R1–R8)

- **The gap this closes.** Everything the project measured answered "is the JSON legal?"
  (the airlock). Nothing answered "is the plan the right action?" — `pipeline.md` question 3.
  The only correctness evidence was **9/20, hand-judged, on the adversarial 20-command set**
  (`2026-11-18-20_first_attempt/NOTES.md`), produced as a by-product of that session.
- **The key.** `analytics_runs/answer_key/key_3d6989555a72.json`: all **50** commands of the
  shared corpus, one entry each with the expected plan or the expected refusal, a `why` per
  entry, `thresh_source` so a dropped *default* is distinguishable from a dropped *spoken*
  number, and `interpretive: true` on #14. Judged tier by tier (10/10/8/6/8/8); the corpus's
  own tier comments supplied the refusals and the `go_to` targets. Ownership is D-H: the key
  belongs to the **corpus**, never to a run folder.
- **The grader.** `scripts/score_capture.py` reads a capture's `events.jsonl`
  (`input.command` + `thought.raw_output`), finds the key by `commands_sha256`, and
  **refuses to grade a key for another corpus**. Two verdicts (D-I), blame axis (D-J), writes
  `eval.json` + `eval.md` beside the capture, and records the **key sha256** with its ruling
  ids so a score is re-derivable. 16 tests; no server, no ROS.
- **First numbers, all 50 judged:**

  | arm | manoeuvre | exact | accepted-wrong | wrong plan |
  |---|---|---|---|---|
  | Qwen (standalone `2026-11-28-50prompts`) | 37/50 | 36/50 | 4 | 9 |
  | Qwen (compare arm A) | 37/50 | 36/50 | 4 | 9 |
  | Llama (compare arm B) | 27/50 | 26/50 | 3 | 18 |

  The airlock scored the same captures **43 vs 41**. Correctness is **37 vs 27** — the gap is
  four times larger — and **14 of Llama's 18 wrong plans are the same substitution**:
  `guard: "wall"` where the command says "advance N metres", i.e. "stop N m from the wall"
  instead of "drive N m". Schema-valid, in range, accepted by the airlock. Qwen makes that
  substitution zero times. The two Qwen runs agree exactly, so the key and the grader are
  deterministic.
- **Rulings filed (R1–R8), canonical in §7.** R1 rules beat examples; R2 `front_object` 1.0
  is `system` blame (BUG-02); R3 key owns the corpus; R4 two verdicts; R5 inherited fixtures
  are read-only; R6 overspecified commands are two phases (#14 `interpretive`); R7 the
  corpus's tier headings are expectations, not rules; R8 a non-class destination refuses the
  whole command, a non-class later clause keeps the executable part.
- **R7 corrected the record.** #44 `semaforo` = `traffic light`, one of the 80 classes, so
  the "correct refusal" recorded in `benchmarks.md` §4.1.1 was a **false** refusal; #43 stays
  a refusal (destination) and #48 is a partial plan. Expected refusals: **8 declared → 6
  real**. The correction is a new `benchmarks.md` §5 entry, not an edit of the old one.
- **Not done, deliberately.** #14's competing reading is not resolved (flagged, counted
  separately by the eval); there is no `--no-go-to` key yet; and **no model was re-run** —
  every number above comes from captures already on disk, re-graded offline.
- **Docs:** `pipeline.md` (new — the chain, the two gates, the vocabulary, the three
  questions) and `structure.md` (new — the filing system). `pipeline.md` §8 records the
  overspecification limit as a limit of the intent vocabulary, not a bug.
  `memory-bank/03-decision-log.md` stopped being an empty file and became a pointer index.
- **Suite.** `test_llm_analytics.py` **91/91**, without a `PYTHONPATH` hack — drift 8 was a
  *build* problem: `f1tenth_behavior` had never been built on this host. `scripts/
  test_score_capture.py` **16/16**. Package total 6 failed / 334 passed / 2 skipped, the six
  being the pre-existing NEXT-05 set, unchanged by this work.
- **Commit:** `98e54341` — key, `answer_key/README.md`, `score_capture.py`, its 16 tests and
  the three `eval.*` artefacts.

### 2026-11-28 — captures are tracked, and the prompt travels with them (D-B reversed)

- **Why:** D-B kept `analytics_runs/` untracked because a capture was "machine-specific
  timings, not source". That reasoning does not survive the thesis requirement: a measurement
  whose evidence exists on one laptop is a measurement nobody can audit, and `report.md` already
  names the prompt by sha256 without keeping the text it hashed. **Reversed:** the package
  `.gitignore` now ignores only `analytics_runs/_server/` (PID + `current_model` + rotating
  `llama-server.log` — state of a running server, not a run), and every capture folder is
  committed: 11 existing folders, ~5.9 MB, `report.json`/`report.md`/`events.jsonl`/
  `commands.txt`/`llama-server.log`.
- **New artifact:** `system_prompt.txt` beside `--events`, from
  `write_system_prompt_snapshot()`. `--exec-file` copies the prompt file byte for byte
  (`prompt_file_path()` finds it in the source tree, falling back to the install share), so the
  copy hashes to the `system_prompt_sha256` every exchange records; serve/`--exec`/idle keep the
  prefix before `\ncomando:` of the first real request — once, from the first non-warm-up
  exchange, so a retry cannot restate it. Skipped under `--no-events`, atomic (`.tmp` +
  `os.replace`), and a write failure is a warning, not an abort, like `commands.txt` (D-F).
- **Backfill:** the 11 captures already on disk were made by a build that did not write the file, so
  each received a copy of `prompts/planner_system_prompt.v2.it.txt` only *after* `report.md` /
  `events.jsonl` proved the run's own `system_prompt_sha256` was `84ab53aa1ea8` — a copy that can be
  re-hashed, not a copy that is merely claimed. The two armed-but-empty `llama32_3b_instruct` arms
  (killed during a reload, never captured) have no exchanges and no file: nothing to describe.
- **Report:** `session.system_prompt_snapshot` / `system_prompt_source` /
  `system_prompt_sha256`, and a `- prompt snapshot:` line in `report.md`. The per-exchange
  `system_prompt_sha256` is untouched: the snapshot is evidence beside the record, never a
  replacement for it.
- **Tests:** 8 new in `test/test_llm_analytics.py` (`TestSystemPromptSnapshot`) — the path, the
  byte-for-byte copy and its hash identity, the raw request prefix, nothing written for
  `--no-events`/idle, rerun replacement, the once-only live extraction, and the whole
  `main() --exec-file` path. **91/91 green.**
- **Note on scope:** historical §9 entries below still say "untracked (D-B)" because they
  described the tree of their day; this entry, not a rewrite, is the correction.


- **Why:** §9 was accumulating captures — a hand-judged 20-command sweep, two 50-command sweeps, two
  model comparisons — and that is *evidence*, not tool history. **Moved:** every run, model, setting
  and result now lives in workspace-root `benchmarks.md` (§0 comparability keys, §1 hardware+models,
  §2 phases, §3 run ledger, §4 head-to-heads, §5 per-run findings); this file keeps the instrument.
- **Inherited:** 11 capture folders pre-populated from `analytics_runs/` (9 usable, 2 aborted Llama
  arms), numbers copied from each `report.md`/`report.json`/`comparison.md`; append-only and exempt
  from memory-bank pruning. Docs only — no code, no shell, `analytics_runs/` untouched.

### 2026-11-25 (session 4) — `llama32_3b_instruct` registered; `compare` verified live

- **Registered:** `config/models.yaml` gains `llama32_3b_instruct` →
  `~/projects/llm/models/Llama-3.2-3B-Instruct-Q5_K_M.gguf`, `port: 8083` (same port as
  qwen on purpose: `compare` hands it back between arms), same three-key schema as
  `qwen25_3b_instruct`.
- **One deliberate difference in `extra_args`:** `["-ngl", "999", "-c", "16384"]` instead
  of qwen's `["-ngl", "999"]`. `llm.launch.py` passes no `-c`, so llama-server adopts the
  GGUF's `n_ctx_train` — **131072** for Llama-3.2 — and at ~115 KB of KV per token
  (28 layers × 8 KV heads × 128 dim × 2 × 2 B) that is ~15 GB of cache. Measured, twice:
  the load stalls after `load_model: loading model '...'` and the kernel kills it
  (`journalctl -k`: `Out of memory: Killed process 200902 (llama-server) … total-vm:15567340kB,
  anon-rss:8904528kB`). At 16384 the KV cache is ~1.9 GB and the live run measured ~4.2 GB
  peak RSS. **Cost:** the arms differ in `n_ctx` (32768 vs 16384) — a comparison caveat
  recorded in §2.1, not a model difference.
- **Live smoke, one command:**
  `scripts/analytics.sh compare qwen25_3b_instruct llama32_3b_instruct /tmp/smoke_2models.txt
  --label smoke-two-model` → `analytics_runs/sequential/2026-11-25-smoke-two-model-3/`.
  Both arms `up` (`/health` ok) → 2 commands → `down` (`:8083 no longer answers`), tool exit
  0 twice, `llama32_3b_instruct` detected from `/props` and recorded. All four checks
  `match`: command file `6c185c307322`, prompt `84ab53aa1ea8`, 2/2 identical request
  `body_sha256`, 2/2 identical command text.
- **Result:** both arms 2/2 JSON-valid, 0 failures, 0 retries. Airlock: qwen 1 accepted /
  1 rejected (`IntentSchemaError` on `{'mode': 'straight'}`, BUG-01 reproduced) vs Llama 2
  accepted. Median wall 36519 vs 38948 ms — command 1 pays the ~65 s cold prefill in both,
  command 2 is 7.7 s vs 11.7 s. Decode 6.1 vs 4.5 tok/s. Peak RSS 3657 vs 4175 MiB. The
  page is `comparison.md`; `scripts/analytics.sh last --sequential` reprints checks +
  tables, `runs --sequential` lists it.
- **Append-only, so two partial attempts stay:** `2026-11-25-smoke-two-model` (killed while
  Llama reloaded) and `-2` (the OOM). Each holds a complete qwen arm and an empty Llama arm;
  `-3` is the only folder with a `comparison.md`. The input `commands.txt` is kept in all
  three (D-F); the `/tmp` input file was deleted after the run.
- **Untouched:** `llm_analytics.py` and its 83 tests (still 83/83 green).

### 2026-11-25 (session 3) — `compare A B`: two models, one page

- **Why:** the question the capture cannot answer is "is this model better than that one?",
  and answering it by hand means two sweeps, two prompt checks and a diff nobody writes.
  `llm_analytics` stays untouched (83/83 still pass): this is orchestration plus a reader.
- **Server selection:** `up --model NAME` validates `NAME` against `config/models.yaml`, passes
  `model:=NAME` to `llm.launch.py`, adopts that entry's port unless `--port` was explicit, and
  records the live name (from `/props` `model_path`, else the gguf basename) in
  `_server/current_model` — `status` prints it.
- **`compare A B [FILE]`:** strictly sequential (`up A` → sweep → `down` → `up B` → sweep →
  `down`), so RAM, page cache and thermals do not turn into a second variable. Both models read
  one copy of the command file, `analytics_runs/sequential/<date>-A-vs-B/commands.txt`.
- **Safety:** a server on `:8083` that this script did not start is never killed — `compare`
  exits `3` and says how to stop it; a server it did start is stopped and the port polled until
  it is really free. Each model keeps its own `llama-server.log` before `up` rotates the shared one.
- **`scripts/compare_reports.py`:** new stdlib-only reader with explicit flags (`--a/--b/--out/
  --name-a/--name-b/--commands/--exit-a/--exit-b`, no sidecar file). It checks the command file
  (session sha256, or each capture's own `commands.txt` for pre-2026-11-19 reports), the system
  prompt sha256 and every request `body_sha256`; a mismatch is printed with its position.
  Then: one aggregate table (completions, JSON valid, airlock accepted/rejected/by_error, median
  and mean wall ms, decode tok/s, peak RSS) and one row per command with `≠ airlock` / `≠ json`
  / `missing` flags. Missing `summary`/`server` blocks fall back to the exchanges instead of
  crashing. 8 tests in `scripts/test_compare_reports.py`.
- **Listing:** `runs`/`last` skip `sequential/`; `runs --sequential` / `last --sequential` list
  the comparisons, so the single-model history stays comparable run-for-run.
- **Limit:** `models.yaml` currently has one entry, so a live two-model comparison needs a second
  one before it can run on this host; everything up to `up` is exercised by fixtures and tests.

### 2026-11-25 (session 2) — the log moved to the end of the file

- **Why:** the Log is append-only history. It was §7, wedged between the decision table and
  the bug register, so a first read hit the longest section before the two short ones it
  cites. Rule 4 still holds — this file is *written to* the log, not read from it.
- **Moved:** §7 Log is now **§9**, the last section; §8 Backlog & Known Bugs is now **§7**
  and §9 Pointers is now **§8**, so the numbering stays monotonic (same rule as
  2026-11-13). The entries themselves are byte-identical: renumbered heading, nothing
  rewritten, nothing pruned.
- **References:** every live cross-reference was updated — §0 rules 2–3, §2.1's italic
  note, §3's BUG-02 pointer, §4's drift pointer, the NEXT-02/07/09/10 rows and D-B, and
  the maintenance contract. References *inside* older entries keep their original numbers;
  the note under the §9 heading says so, so "see §8" in a 2026-11-13 entry still resolves.
- **Docs only:** no section content changed except the numbers those references carry; no
  code and no other project file touched.

### 2026-11-25 — §1–§2 slimmed around `scripts/analytics.sh`

- **Why:** since D-G (2026-11-19) the wrapper is the daily path, so §2's manual walkthrough
  described the ritual the script exists to remove, and §1.4's 5-mode table + §1.5's 19-flag
  table restated §2 and `ros2 run llm llm_analytics --help`. Two references to learn from
  (`scripts/analytics.sh help`, §2's table) is enough; a third copy only drifts.
- **§1:** deleted §1.4 (five modes) and §1.5 (options), plus the CWD-relative defaults note
  under the §1.2 diagram (the wrapper always passes `--out`/`--events` into its own folder).
  Old §1.6 is now **§1.4 Artifacts and exit codes**; §1.1–§1.3 unchanged. The mode/flag facts
  survive in §2's command table, the wrapper's `help`, and `--help` (§9).
- **§2:** collapsed to one `scripts/analytics.sh` table — server lifecycle (`up`/`status`/
  `down`/`probe`), the five measurement modes (`one`/`sweep`/`node`/`live`/`idle`) and reading
  (`replay`/`runs`/`last`) — plus a single subsection, **§2.1 What to read & conceptual
  pitfalls**, keeping only the five traps the wrapper cannot fix: no node and no retries under
  `--exec-file`; a `node` dry run still writes `llm_generated/`; two runs need matching prompt
  `sha256` **and** `request.body_sha256` (`--no-go-to` swaps the prompt file); a non-zero sweep
  exit means at least one exchange failed (`session.warnings`); `/metrics` 501 is expected
  (NEXT-06). Gone: §2.1 setup, §2.2 manual server startup, the Path A/B/C bash walkthroughs
  and every `mkdir -p "$RUN"` block.
- **Also:** §4's stale "the next row that changes this table's ✗ columns is NEXT-02" replaced
  (NEXT-02 is `Done`; the ✗ left are the live `--exec` row and `/metrics`). Footer date bumped
  to 2026-11-25. §0, §3–§6, §8, §9 untouched; the older §7 references to §2.1–§2.4 are
  historical and were **not** rewritten (rule 4) — §2.1 carries a note saying so.

### 2026-11-19 — `scripts/analytics.sh`: the ritual becomes one command

- **The gap:** §2 was correct and unusable at 1 a.m. Four things had to be true before a
  measurement (`cd`, `source scripts/env/jazzy.sh`, `mkdir -p $RUN`, a unique
  `YYYY-MM-DD-<task-name>`) and §2.4 lists what each omission costs — `--events` into a
  missing folder aborts at startup, `--out`/`--events` default to the current directory and
  truncate on purpose, a rerun into the same names destroys the previous capture, and no
  server means forty 502s instead of an error. All memory work, and memory is what fails.
- **Decided (D-G):** a bash wrapper at `scripts/analytics.sh`, **no change to
  `llm_analytics.py`**. Modes: `up/status/down/probe` for the server, `one/sweep/node/live/idle`
  for the five documented paths, `replay/runs/last` for reading, `help` for the cheat sheet.
  Options: `--label --no-airlock --no-go-to --port --timeout --wait --force
  --simple-discovery --verbose`. Bash + `set -euo pipefail`, in the `colcon_build.sh` house
  style; nothing to build (`install/` is a symlink install).
- **What it enforces:** sources `scripts/env/jazzy.sh` in-process (with `set +u` around the
  ROS setup — `setup.bash` reads `$AMENT_TRACE_SETUP_FILES` unguarded), `mkdir -p` **before**
  the tool starts, always passes `--out`/`--events` into that folder, `/health` preflight →
  **exit 3** with the fix printed, and prints the equivalent `ros2 run llm llm_analytics ...`
  line before running it so the long form stays learnable.
- **Label rule:** `--label` is a name. Slugged, `YYYY-MM-DD-` prepended unless already dated,
  then the first free `-2`, `-3` … (`new_run_dir`). `replay` takes a bare label (newest
  match wins, and says which), an exact folder, a path, or `--last`.
- **Server:** `up` autodetects the binary (`$LLAMA_SERVER_BIN` → `stack_params.yaml` *if it
  exists here* → `~/projects/llm/llama.cpp/build/bin/llama-server`) and cwd (three levels up,
  never `dirname(binary)`), passes both launch args, `setsid`s the launcher, polls `/health`
  for 120 s, logs to `analytics_runs/_server/llama-server.log` (previous log rotated to
  `.prev`, pid file beside it). `down` signals the launcher it started (SIGINT → SIGTERM →
  `--force` SIGKILL), leaves a foreign server alone with a hint.
- **Verified live on `alex-desktop`** (server up/down through the wrapper, not by hand):
  `up` 45 s to `/health`; `status` (pid, 3547 MiB rss, cmdline); `probe` (`/metrics` 501 as
  expected); `one "vai dritto e gira a sinistra alla parete"` → `2026-11-19-test/`
  (51.0 s, 2635-token cold prefill, airlock rejected `{'mode': 'straight'}` → the
  `IntentSchemaError` of BUG-01, JSON valid); same label again → `2026-11-19-test-2/`;
  `replay` from label and from bare label; `last` prints the verdict table; a one-line
  `sweep` → `2026-11-19-sweep-smoke/` with `commands.txt` byte-identical to its input;
  `down` twice (second says nothing was running). `runs` sorts by mtime, so legacy
  `NEXT-02-first-capture/` no longer pretends to be newest.
- **Not exercised live:** `node`/`live` (need the full stack for `/test/plan_result` and the
  mission services; the `live` confirmation prompt was checked — a non-`yes` answer aborts
  before anything runs) and `idle`. `probe` with the server down exits **3**, by design.
- Unchanged: **83 passed** for `test/test_llm_analytics.py` from a sourced workspace (81/83
  unsourced — drift 8, not a regression). `scripts/analytics.sh` is the only new tracked file;
  the validation captures stay in the untracked `analytics_runs/` (D-B).

### 2026-11-18 (session 2) — the capture keeps its own input (`commands.txt`)

- **The gap:** `analytics_runs/` is untracked (D-B) and every artifact in it is truncated
  on purpose, so a folder holding `report.{json,md}` and `events.jsonl` but not the commands
  can be replayed forever and *re-run* never. §2.3 told the operator to keep `commands.txt`
  beside its capture, while the line below it said the repo sweep is "never copied into the
  run folder": the two rules contradicted each other, and neither was enforced by anything.
- **Decided (D-F):** the tool does it, with no flag. `llm_analytics` writes `commands.txt`
  next to `--events` **before the first command goes out** — `--exec-file` copied byte for
  byte (comments, blank lines and line endings included, so the file can be handed straight
  back to the same flag), `--exec` written one command per line, which is the format
  `load_command_file()` reads back. A failed copy is a warning, never an abort: the
  measurement is the point. Skipped with `--no-events` (no folder) or an idle recorder (no
  input).
- **Recorded, not just written:** the `session` block gains `commands_snapshot`,
  `commands_source` (`exec-file`/`exec`), `commands_count`, `commands_sha256`, and
  `report.md` prints them as one line beside the exec-file path and the prompt sha — the
  keys that make two runs comparable now name the **input** as well as the prompt.
- **The existing capture was retrofitted:** `2026-11-18-20_first_attempt/commands.txt` is a
  copy of `test/commands.sample.txt` whose 20 command lines were checked against every
  `input.command` in `events.jsonl` and match one for one (its comment header was reworded
  after the sweep, so the comments are the current text and the commands are the run's —
  stated in `NOTES.md`, not glossed over).
- 7 new tests (`TestInputSnapshot`, one end-to-end through `main()` on an ephemeral port) →
  **83 passed**.

### 2026-11-18 — 20-command Italian sweep (`2026-11-18-20_first_attempt`)

- Second live capture, and the first big enough to be a benchmark: the operator's 20
  Italian commands in `test/commands.sample.txt`. The file had been pasted in **fully
  commented out** — `load_command_file` skips `#`, so it would have run 0 commands; the
  20 lines were enabled and the header rewritten as a benchmark sweep rather than a
  smoke test. `--exec-file --airlock`, capture in
  `analytics_runs/2026-11-18-20_first_attempt/` (untracked, D-B) with `report.{json,md}`,
  `events.jsonl`, a `--replay` twin, and a **`NOTES.md`** carrying the per-command human
  verdict — the one column no report field can produce.
- Numbers: 20 exchanges in **139 s**, 0 failures, 0 retries, **20/20 JSON-valid**,
  airlock **12 accepted / 8 rejected** (IntentSchemaError 5, EmptyPlanError 3). Latency
  median 4.28 s / p95 7.96 s; the **52.9 s max is the first request only** (2644-token
  cold prefill at 54.6 t/s = 48.4 s), then 14–200 new tokens per command against 2658
  cached ones (53337 cached / 52767 evaluated over the run) → 0.7–1.7 s prefill. Decode
  8.2 tok/s steady, budget used 5 % median / 10 % max, `stop_type: eos` everywhere:
  nothing was truncated. `--replay` reproduces the summary offline with no server.
- **Host finding:** this `llama-server` build prints `no usable GPU found … compiled
  without GPU support`, so `-ngl 999` (`config/models.yaml`) is a **no-op on this
  machine** and 8.2 tok/s is 4-thread CPU. `stack_params.yaml`'s `llama_server_path`
  default (`/home/llm/...`) does not exist on `alex-desktop`: the launch needs both
  `llama_server_path:=` and `llama_server_cwd:=` overrides (recorded in `NOTES.md`).
- **The headline is not the rejection count.** Judged against the prompt's own rules,
  **9/20 produced the intended plan**; 3 of the 12 *accepted* plans were semantically
  wrong — command 6 emitted `distance 2.0` where the operator said "**if** you find an
  obstacle stop at 2 m", command 11 mapped `divano` to `dining table`, command 17
  mapped `automobile blu` to `car` and invented a `thresh 1.0` the operator never said.
  The airlock validates schema and range; it cannot see intent. That is the argument for
  an exact-plan layer (`test/golden/` + `test_intent_evals_live.py`) on top of it, and
  "accepted but wrong" is now the more expensive failure class.
- **BUG-02 filed (§8):** a `front_object`/`distance` phase without `thresh` is fatal,
  while the prompt explicitly promises `front_object` a default of 1.0 and only `wall`
  has a defaulter. Commands 5 and 8 both died on it. **BUG-01 recurred once** (command
  20: `{"mode":"straight"}` plus two invented values) — a third data point that the
  trailing-clause grammar is the trigger, not the particular command set.
- `go_to` class mapping measured **3/5**: tavolo, bicicletta, automobile right; divano
  wrong class, zaino falsely refused although `backpack` is in the enum → **NEXT-08**
  prompt work, not a tool defect. Command 13 (`20 cm`) exercised the clamp path: 0.2 is
  the schema floor and the translator reports both the spoken and the clamped number.

### 2026-11-13 — Markdown twin for `--out` + BUG-01 filed

- `llm_analytics` now writes `<stem>.md` beside every `--out` JSON, in both live and
  `--replay` mode: a metadata block (replay source, upstream/proxy, airlock + go_to,
  prompt sha256, warnings, the console summary verbatim) and a 7-column per-exchange
  table (`Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens |
  Tok/s`). One JSON Schema file, one human one — the JSON stays the machine contract.
  `write_report()` untouched, stdlib only, 5 new tests → **76 passed**. NEXT-02 was
  replayed into `analytics_runs/NEXT-02-first-capture/replayed.{json,md}`; the live
  `report.json` / `events.jsonl` were **not** rewritten (one run, one directory);
  `analytics_runs/` stays untracked (D-B), conclusions only.
- The replayed table is what exposed the actual cause of NEXT-02's 3 rejections, so
  **§8 is new**: BUG-01 is the **missing `guard`**, not the missing `thresh`. Two of five
  raw outputs carry a bare `{"mode":"straight"}`, and `_default_wall_thresh()` only fills
  a thresh when `guard == "wall"` is *already there* — so nothing rescues it and the
  schema answers with the generic `oneOf` sentence. One of those two rows also invents a
  third phase, moving the wall condition onto a move the operator never asked for.
  Proposed A′ (explicit Python rejection before `jsonschema.validate`) + B (prompt rule +
  negative example); **deliberately not implemented**, so the 2/5 first-attempt rate
  stays measurable and the fix can be shown against a baseline.
- §8 Pointers became **§9** to keep numbering monotonic (a second §8 would have been a
  defect of its own); the single cross-reference (NEXT-09) was updated.

### 2026-11-12 (session 3) — NEXT-02 closed: **first live capture**

- The blocker is dead: `llama-server` runs on `alex-desktop` (pid 95960, `:8083`) with
  `qwen2.5-3b-instruct-q5_k_m.gguf` (2.4 GB, `/home/alex/projects/llm/models/`). `/health`,
  `/props`, `/slots` → 200 (4 slots, n_ctx 32768); **`/metrics` → 501** on this build, so the
  poller disabled itself and logged a warning instead of inventing KV numbers → NEXT-06 is
  now confirmed live, not hypothetical.
- **Cold vs warm prefill is the whole latency story.** First generation of the session:
  **59.1 s wall**, of which prefill **54.7 s** (2635 tokens @ 48.1 t/s, 93 %) and decode 4.3 s
  (29 tokens, 6.5 tok/s). Every later call re-used that prompt cache: prefill fell to
  **~0.19–1.2 s** and the 5-command sweep averaged **4718 ms** wall (p95 7089 ms). Prompt
  sha256 `84ab53aa1ea8` (`planner_system_prompt.v2.it.txt`) is the comparability key — the
  cache only hits because the bytes were identical.
- Path A over `test/commands.sample.txt`: **5/5 JSON-valid, 0 failures, 0 retries**, 6.8 tok/s,
  proxy `overhead_ms` **7.4** (the hop is free), budget 5–8 % of 512, `stop=eos` every time,
  `trailing_chars` 0 (one answer was pretty-printed across 3 lines and still parsed).
  13177 tokens evaluated vs 13307 cached; RSS 3660 → 3661 MiB; `kv` unknown (no slot reports
  `n_past`).
- **The finding: the airlock rejected 3 of 5 — on a *model* deviation, not a prompt defect.**
  Commands 1 and 3 emitted `{"mode":"straight"}` with **no `guard`/`thresh`**, which
  `intent_v1.json` marks required; the prompt teaches both and every worked example carries
  them. `--exec-file` cannot retry by design — `--exec` would feed the validator error back
  (`MAX_INTENT_RETRIES` = 2). Command 5 `vai dalla porta` returned `plan: []` with
  `unsupported: ['vai dalla porta']` because "porta" is not in the `go_to` target enum
  (data for NEXT-08). Commands 2 and 4 translated cleanly (`straight/wall` + `turn/right` +
  `straight/distance 2.0`; `straight/front_object 1.0`).
- Determinism noted: the rejected command produced byte-identical output cold and warm —
  at `temperature 0.0` a re-run buys nothing, only a repaired prompt does.
- Artifacts persisted untracked, per D-B: `llm/analytics_runs/NEXT-02-first-capture/`
  (`report.json` 76 kB, `events.jsonl` 66 kB) with a package `.gitignore` entry, so the logs
  survive `/tmp` reaping and still replay with `--replay events.jsonl`.
- Drift 7 half retired (see §4): `--exec-file` is `verified-live`; `--exec` is still not.
  `memory.md` drift 7 carries the correction inline.

### 2026-11-12 (session 2) — §2 restructured; NEXT-01 committed

- §2 read as a mandatory sequence (Step 0 → 7) when it is really *two prerequisites and one
  choice*. Rewritten as four blocks: **2.1 Mandatory setup** (every new terminal), **2.2
  Server startup** (once per session), **2.3 Execution paths** (A `--exec-file`, B `--exec`,
  C idle recorder — stated as alternatives with a pick-one table), **2.4 Results & pitfalls**
  (read order + the trap table). Every command and trap survives; none is new.
- One stale pointer repaired rather than left dangling: the previous entry's "§2 Step 7" now
  means **§2.4**. No log text was deleted.
- NEXT-01: baseline committed as **`60c2ce46`** — the `--exec-file` pass (code, 9 tests,
  README runbook, `memory.md`), `test/commands.sample.txt`, `planner.md`, `memory-bank/`,
  `changelog.md`, `.clinerules`. Files outside the `llm` package that were already modified in
  the tree (root `README.md`, `output/`, `f1tenth_sim/`, `f1tenth_perception/`) were left
  untouched and unstaged — they belong to other work.

### 2026-11-12 — planner.md created
- Scope agreed: the whole `llm` package, **anchored on `llm_analytics`** — the instrument,
  not the AI. §3 keeps the measured pipeline to one screen and points at the package docs.
- Correction recorded for the record: `llm_analytics` runs no model and authors no plan;
  `llama-server` + `llm_planner_node` do the reasoning. Calling it "the AI" was wrong.
- Evidence axis introduced (`built` / `unit-tested` / `verified-live`) because the package
  is fully built and fully unit-tested while **no live generation has ever been recorded on
  this machine**.
- Traps catalogued in §2.4: CWD-relative outputs; `--exec-file` seeing no retries /
  `/mission/*`; `--exec-file` being v2-only; dry run still writing a mission JSON; timeout
  ordering 90 < 120 < 180; prompt sha256 as the only valid comparability key.
- `NEXT-03` deliberately kept as its own row (user's call) rather than folded into NEXT-02.
- This file is exempt from the 800-word cap and from `progress.md` pruning, by instruction:
  it grows forever.

*Last updated 2026-11-25 — maintained by hand, never pruned.*
