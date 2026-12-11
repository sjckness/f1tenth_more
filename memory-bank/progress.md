# Progress Log

- **2026-12-11 (session 4) — the LLM-analytics docs moved into `llm_analytics/`.** Root had
  eight markdown files; five were about one subject. `planner.md`, `planner_log.md`,
  `benchmarks.md`, `pipeline.md` and `instrument.md` moved with `git mv` (history follows),
  plus a `README.md` index. Root now keeps only README/AGENTS/structure/changelog. The three
  homes are explicit in `structure.md`: package = the code, `llm_analytics/` = the experiment,
  `memory-bank/` = agent state. Every live reference updated in the same commit; historical
  paths in log entries untouched, with a path note at the top of the log. Verified: log entries
  from 2026-11-28 down byte-identical, all `§N` resolve, 18/18 tests. Commit `b3b81d93`.

- **2026-12-11 (session 3) — `planner.md` split by lifetime.** It was 1106 lines doing eight
  jobs; it is now `planner.md` (327 lines: backlog §1, decisions §2, bugs + rulings §3,
  pointers §4), `planner_log.md` (the old §9, byte-identical, append-only) and
  `docs/instrument.md` (the old §1/§2/§4). Old §3 dropped into `pipeline.md`, whose §4 gained
  the five RESULT statuses first so nothing was lost. Renumbered §5→§1, §6→§2, §7→§3, every
  live pointer updated in the same commit, log entries and their historical references
  untouched. Verified: log body byte-identical, 954 old lines accounted for, all bare `§N`
  references resolve. Commit `116c5c58`.

- **2026-12-11 (session 2) — grading is part of `scripts/analytics.sh`.** A `grade` reading
  mode beside `replay` (0 all correct, 1 some wrong, 3 no key) plus an automatic hook after
  `one`/`sweep`/`node`/`live`/`idle` and each `compare` arm, so the correctness number lands
  with the run instead of being a second command to remember. `compare` closes with
  `correctness A 37/50 · B 27/50`. The hook never changes a run's exit status; `--no-grade`
  suppresses it. `score_capture.py` gained `--quiet`; 18/18 tests. Commit `327eca52`.

- **2026-12-11 — answer key + offline grader: question 3 ("is it the right plan?") is now
  measured.** `analytics_runs/answer_key/key_3d6989555a72.json` judges all 50 shared commands
  (plan or refusal, per-entry `why`, `thresh_source`, #14 `interpretive`), and
  `scripts/score_capture.py` grades any capture from its `events.jsonl`, refusing to grade
  across corpora and recording the key's sha256 with its rulings. First numbers, 50/50 judged:
  **Qwen 37/50 vs Llama 27/50** manoeuvre-correct, with 4 vs 3 accepted-wrong — against an
  airlock that scored them 43 vs 41. 14 of Llama's 18 failures are `wall` where the command
  said "advance N metres". Rulings R1–R8 filed in `planner.md` §7 (D-K), D-H…D-K in §6; R7
  corrected `benchmarks.md` §4.1.1 (`semaforo` = `traffic light` is a class, so refusing it
  was a *false* refusal). 16 new tests; `test_llm_analytics` 91/91 after building
  `f1tenth_behavior` (drift 8 was a build problem).

- **2026-12-11 — `LLM_analytics` synced to `2afbda3f` (+3 commits) and all six pinned submodules
  re-cloned** (ff-pull `19c63179..2afbda3f`; 91/91 + 8/8 offline tests green); `build/`/`install/`
  are absent on this host, so run `scripts/colcon_build.sh` before anything ROS-side.

- **2026-12-01 (session 6) — session-5 analytics work committed and pushed to `LLM_analytics`:** commit
  `3a374b06` (85 files, +40,932/−106) puts all 11 `analytics_runs/` captures in git (D-B reversed,
  `_server/` still ignored), ships the 50-command sweep input beside its runs, and adds `benchmarks.md`
  + planner/README/memory doc updates; validated 91/91 (`test_llm_analytics`) and 8/8
  (`test_compare_reports`) with the ROS overlay sourced; pushed `19c63179..3a374b06`, tree clean.

- **2026-11-28 (session 5) — `analytics_runs/` is tracked (D-B reversed) and every capture carries its
  prompt:** the package `.gitignore` now ignores only `analytics_runs/_server/`, so all 11 capture
  folders (~6.1 MB) are staged in git, and `llm_analytics` writes `system_prompt.txt` beside
  `--events` (prompt file's own bytes for `--exec-file`, first request's prefix otherwise, atomic,
  once) that every older capture received as a hash-verified backfill; 8 new tests, **91/91 green**.

- **2026-11-28 — `benchmarks.md`, the append-only thesis experiment log:** workspace-root
  `benchmarks.md` now holds every thesis capture — comparability keys, host + `models.yaml` table, the
  four experiment phases, an 11-row run ledger with the `Acc / Refused / SchemaErr` legend, the
  50-command head-to-head including its 12 diverging positions, and per-run notes newest-first —
  pre-populated from all 11 `analytics_runs/` folders; `planner.md` §8/§9 and `01-index.md` point to
  it. Docs only.

- **2026-11-25 (session 4) — second model registered, 2-model `compare` verified live:**
  `llama32_3b_instruct` added to `config/models.yaml` (`:8083`, `-c 16384` to stop the OOM its
  GGUF's 131072-token default caused) and one command,
  `scripts/analytics.sh compare qwen25_3b_instruct llama32_3b_instruct --label smoke-two-model`,
  ran clean end to end — both arms boot/answer/shutdown, 2/2 identical request bodies, 2/2
  JSON-valid each, median 36519 vs 38948 ms, 6.1 vs 4.5 tok/s; capture
  `sequential/2026-11-25-smoke-two-model-3/` (untracked, D-B). `planner.md` §2/§2.1/§4/§9 and
  `llm/README.md` + `llm/memory.md` updated; `llm_analytics.py` untouched (**83/83**),
  `scripts/test_compare_reports.py` 8/8.

- **2026-11-25 (session 3) — two-model comparison (`up --model` + `compare A B`):**
  `scripts/analytics.sh` can now launch a named `config/models.yaml` entry (`model:=`, the
  entry's port adopted, live name in `_server/current_model`, shown by `status`) and run two
  of them strictly back to back in `analytics_runs/sequential/<date>-A-vs-B/`, one shared
  `commands.txt`, one `llama-server.log` per model, refusing (exit 3) to kill a server it did
  not start. New `scripts/compare_reports.py` (stdlib reader, explicit flags) writes the single
  `comparison.md`: metadata + command-file/prompt/`body_sha256` checks with positions, aggregate
  table (completions, JSON valid, airlock accept/reject/by_error, median/mean wall ms, tok/s,
  peak RSS) and one row per command with `≠ airlock` / `≠ json` / `missing`; stripped reports
  degrade to the exchanges. `runs`/`last` skip `sequential/` unless `--sequential`. `llm_analytics.py`
  untouched (**83/83** still pass); 8 new tests in `scripts/test_compare_reports.py` plus a
  fixture render from `2026-11-18-20_first_attempt` (mutated copy) exercised the diff paths.
  Live 2-model run still needs a second `models.yaml` entry.

- **2026-11-25 — `planner.md` §2.1 metric cheat sheet:** one 13-row table now decodes
  every line the `llm_analytics` summary and `report.md` header print (labels checked against
  `format_summary()`/`_server_lines()`), including `warmup 0`/`retries 0` in `sweep`/`one`,
  the two airlock error classes, median-vs-cold latency, prompt-cache tokens, and the RSS/KV/
  `/metrics` limits that stay until NEXT-06. Docs only; no source touched.

- **2026-11-25 — `planner.md` rebuilt around `scripts/analytics.sh`, Log moved last:** §1–§2 were
  trimmed and deduplicated (one wrapper command table + §2.1's five traps the script cannot fix),
  then the file was renumbered so it reads §0–§9 with the **Log as §9** (bugs §7, pointers §8),
  13 live cross-references updated plus a note mapping the old numbers for older entries, and every
  historical body verified byte-identical. Docs only — `planner.md` plus memory-bank bookkeeping.

- **2026-11-25 — `01-index.md` reconciled with the tree (15 discrepancies):** the router now points
  where things actually are — legacy Foxy container scripts at `src/scripts/` (not `scripts/`), four
  uninitialised submodules plus a dead `transport_drivers` gitlink called out, six packages' code dirs
  and `scripts/colcon_build.sh` routed, the false `corridor_perception` "empty description" and the
  VESC-node-ownership claims fixed, mux corrected to 200/100/50/10; 124 paths machine-verified,
  0 unresolved. Docs only — no source touched.

- **2026-11-19 — `scripts/analytics.sh`, the `llm_analytics` front door (D-G):** one command
  per intent replaces the four-step ritual — `up/status/down/probe` own the server (overrides
  autodetected, `stack_params.yaml`'s path is the Jetson's), `one/sweep/node/live/idle` the five
  documented paths, `replay/runs/last` the reading. It sources the env in-process, makes and
  names the dated run folder *before* the tool starts, always passes `--out`/`--events`,
  preflights `/health` (exit 3) and prints the equivalent `ros2 run` line. `llm_analytics.py`
  untouched (**83/83** tests from a sourced shell); validated live end to end
  (`up → status → probe → one → -2 → replay → last → sweep → down`) with 4 real defects fixed on
  the way; `node`/`live`/`idle` need the full stack and stay unexercised.

**Open items:** populate `03-decision-log.md` once a real design decision is made.
