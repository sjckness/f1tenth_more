# instrument.md — `llm_analytics`, how to run it and read it

> Split out of `planner.md` on 2026-12-11 (session 3) so the plan stopped carrying the
> manual. Moved verbatim; the only changes are the heading numbers (§1 and §2 unchanged,
> old §4 is now §3) and the cross-references, which now point at the files the targets
> actually live in.
>
> The flow itself is `pipeline.md` (old §3 was a compressed restatement of it and was
> dropped rather than moved). The backlog, decisions and bugs are `planner.md`; the log is
> `planner_log.md`; the document map is `structure.md`.

## 1. The tool — how it works

### 1.1 What it is, and what it is not

It is a **recording proxy and analyser**. It forwards `/completion` traffic and writes
down what went past, so the numbers it reports are the numbers the node really saw.

It is **not** the AI. It runs no model, authors no plan, and makes no decision. The
"AI" is `llama-server` (the GGUF weights) plus `llm_planner_node` (which authors intent);
`llm_analytics` is the instrument pointed at them. In `--exec-file` and `--replay` modes
it does not even start ROS.

Three properties make its measurements trustworthy:

- **Read-only by construction.** Nothing in `llm_planner_node.py`, `plan_translate.py`,
  `llm.launch.py` or `models.yaml` is modified for it to work. The node is redirected by
  one parameter, `llm_url`, and the recording happens on the extra localhost hop.
- **Byte-exact records.** It stores the request body it forwarded (with its sha256) and
  the response body it received, before `plan_translate`'s airlock looks at either.
- **Pure analyser.** `analyse_exchange()` is bytes-in/dict-out with no sockets and no
  clock, so the whole analysis path is testable against canned llama.cpp responses.

### 1.2 Architecture

```
        llm_planner_node                          (or --exec-file: no node at all,
        (v2 path: prompt file -> /completion)      just the request the node would send)
                  |
                  |  POST /completion
                  |  raw prompt, n_predict 512, temperature 0.0,
                  |  json_schema {plan,unsupported}, no `stop` list, no ChatML
                  v
     :8084  llm_analytics  <-- records request + response + wall clock
                  |              (one record per exchange, in order, "occurrence")
                  v
     :8083  llama-server   -m ~/projects/llm/models/qwen2.5-3b-instruct-q5_k_m.gguf
                           --port 8083 -ngl 999

     side channel, one background thread (0.5 s):
        MemoryPoller --> GET /slots, GET /metrics, /proc/<llama-server pid>/status (RSS)
        finds the pid by matching the listening socket inode to /proc/<pid>/fd

     --replay:  JSONL on disk --> summary + report     (no proxy, no server, no ROS)
```

### 1.3 One exchange, field by field

Every `/completion` exchange becomes one record with these sections (this is what the
JSONL line and the report carry):

| Section | What it answers | Notes |
|---|---|---|
| `input` | what exactly was sent | system prompt, command, **retry feedback** (any text after `risposta:` on a retry), `n_predict`, temperature, whether `json_schema` was present, `is_retry`, `occurrence` (nth time this command was seen) |
| `thought` | what exactly came back | raw model output verbatim, `json_valid` (the node's own `raw_decode`), `trailing_chars` discarded after the JSON, move / unsupported counts, and the `--airlock` verdict when asked |
| `timings` | how fast | prompt-eval and generation tok/s and ms, `server_ms` (their sum), `overhead_ms` (proxy wall clock minus `server_ms`), prefill vs decode share |
| `load` | how hard the server worked | `n_predict` requested vs applied, `budget_used`, `hit_token_limit`, `stop_type`, tokens evaluated / predicted / cached |
| `memory` | KV and RSS | KV occupancy from `/slots` (`kv unknown of N` when the build reports no `n_past`, never a fake `0%`), server RSS / peak / delta from `/proc/<pid>/status` |

Plus, per record: `request.body_sha256` + `body_chars` (so two runs are provably the same
request), `response.http_status`, `response.error`, `response.model`, `response.stop_type`,
`response.truncated`, `response.slot_id`, `response.unknown_keys` (fields this build
returns that the analyser does not know yet), and `warnings[]`.

Two deliberate silences: **GPU utilisation is not measured** (no `nvidia-smi` dependency —
KV + RSS are the proxy for load), and **`/metrics` needs llama-server `--metrics`, which
`llm.launch.py` does not pass** — the poller tries once, disables itself for the run and
says so. `/slots` and RSS keep working.

Warm-up calls (`_wait_for_llama_server` sends prompt `ciao`, `n_predict 8`) are recorded
and timed **separately** in the summary: they hit a cold server and would otherwise
dominate the per-command averages.

### 1.4 Artifacts and exit codes

- `llm_analytics.json` — one report: `session` block (upstream, prompt file + sha256,
  input snapshot + sha256, the prompt snapshot's path/sha256, paths, warnings,
  start/finish), `summary` (aggregates, warm-up separated), `server` block (props, KV,
  RSS), `runs[]` (`--exec` only), `exchanges[]`.
- `llm_analytics.md` — the human twin, written automatically beside `--out`
  (`report.json` -> `report.md`, same folder): metadata, the same summary block, then
  one row per exchange — `Command Prompt | Temp | JSON Valid | Airlock Verdict |
  Latency | Tokens | Tok/s` (`Tokens` = evaluated + predicted, `Tok/s` = decode rate).
- `llm_analytics.jsonl` — one JSON line per exchange, appendable across runs, the only
  thing `--replay` needs.
- `commands.txt` — this run's own input, written beside `--events` before the first
  command goes out: `--exec-file` byte for byte (comments and line endings included, so it
  can be handed straight back to the same flag), `--exec` one command per line. Named in
  `report.md` as `- input:`, with a count and a sha256; skipped with `--no-events` (no
  folder) and for an idle recorder (no input). Truncated like the rest: one run, one copy.
- `system_prompt.txt` — the prompt that framed those commands, written beside `--events`:
  with `--exec-file` a byte-for-byte copy of the file the tool loaded (so editing the prompt is
  a diff, and the copy hashes to the `system_prompt_sha256` printed on every exchange); in
  serve/`--exec`/idle the prefix before `\ncomando:` of the first real request, kept once (a
  warm-up has no prompt, a retry never replaces it). Named in `report.md` as
  `- prompt snapshot:`. Skipped with `--no-events`; a write failure is a warning, never an
  abort — the same rule as `commands.txt`. A capture without its prompt is a number nobody can
  re-derive (`planner_log.md`, 2026-11-28).
- Exit codes: `0` clean, `1` at least one exchange or node run went wrong (the sweep still
  finishes and reports), `2` usage/IO problem (cannot listen, unreadable command file,
  `--live` with `--exec-file`).


---

### 1.4 Flags the wrapper never passes

`scripts/analytics.sh` covers the five modes; these seven are used by hand when tuning or
relocating the instrument itself, and none of them changes what is measured (they change
what is printed, where it listens, or how the proxy talks to the server):

| Flag | What it does |
|---|---|
| `--listen ADDR` | where the proxy records: `host:port` (default `127.0.0.1:8084`); change it only when that port is taken |
| `--no-memory` | do not poll `/slots`, `/metrics` or `/proc` — the summary loses KV/RSS |
| `--poll-interval S` | seconds between memory samples (default 0.5) |
| `--upstream-timeout S` | timeout of the proxy→`llama-server` hop, seconds (default 120) |
| `--raw-chars N` | truncate the raw model output printed on the console |
| `--no-raw` | do not print the raw model output at all |
| `--verbose` | log every proxied request on stderr |

## 2. Workflow guide

`scripts/analytics.sh` **is** the workflow. It sources `scripts/env/jazzy.sh`, owns the
server, makes and names the run folder — `analytics_runs/YYYY-MM-DD-<label>/`, holding
`report.json`, `report.md`, `events.jsonl`, `commands.txt` and `system_prompt.txt` — preflights
`/health`, and prints the equivalent `ros2 run llm llm_analytics ...` line before each run. The
folder is committed (D-B, reversed 2026-11-28): the run is evidence, so it travels with the
repository that produced it. The tool itself is untouched: every flag the wrapper passes is one
of the tool's own 19. The proxy only records, so with no upstream server a run cannot produce a
plan — the wrapper exits `3` before the tool starts rather than collecting 502s.

Comparing two `models.yaml` entries is the one thing the wrapper restarts the server for:
`compare A B` runs one model at a time (`up A` → sweep → `down`, then the same for B),
because two llama-servers would compete for the same RAM and every latency in the report
would measure contention instead of the model. Both captures land under
`analytics_runs/sequential/<date>-A-vs-B/` (`A/` and `B/`, each with its own
`report.json`, `report.md`, `events.jsonl`, `commands.txt`, `system_prompt.txt` and
`llama-server.log`), and
`scripts/compare_reports.py` writes the one `comparison.md`. That script is a stdlib-only
*reader*: metadata + the input checks, one aggregate table, one row per command.

| Task | Command | What it does |
|---|---|---|
| server — start | `scripts/analytics.sh up [--wait S] [--model NAME]` | starts `llama-server`, waits for `/health` (120 s), logs to `analytics_runs/_server/`; `--model` launches `model:=NAME` from `config/models.yaml` and records it in `_server/current_model` |
| server — inspect | `scripts/analytics.sh status` | `/health`, active model, launcher pid, RSS, log path |
| server — stop | `scripts/analytics.sh down [--force]` | SIGINT → SIGTERM → `--force` SIGKILL; a server it did not start is left alone |
| server — probe | `scripts/analytics.sh probe` | what this build actually exposes (`/metrics` 501 is expected, NEXT-06) |
| one prompt, no node | `scripts/analytics.sh one "<command>"` | `--exec-file`: one generation, the node's v2 payload |
| a whole file, no node | `scripts/analytics.sh sweep [FILE]` | `--exec-file`, one generation per line (default `test/commands.sample.txt`) |
| two models, back to back | `scripts/analytics.sh compare A B [FILE]` | `up A` → sweep → `down`, `up B` → sweep → `down`; one `comparison.md` under `analytics_runs/sequential/` |
| real node, dry run | `scripts/analytics.sh node "<command>"` | `--exec`: the node's retries, verdict and `RESULT` line; no `/mission/*` calls |
| real node, mission loads | `scripts/analytics.sh live "<command>"` | `--exec --live`; asks for confirmation first |
| idle recorder | `scripts/analytics.sh idle` | prints the node command to start by hand; Ctrl-C on the recorder writes the report |
| replay a capture | `scripts/analytics.sh replay <label>` · `replay <path>` · `--last` | offline: no server, no ROS; writes that folder's `replayed.json` / `replayed.md` |
| **re-grade a capture** | `scripts/analytics.sh grade <label>` · `grade <path>` · `grade --last` | offline: compares the capture to `analytics_runs/answer_key/` and writes `eval.json` / `eval.md` beside it. Exit `0` = every judged command correct, `1` = some wrong, `3` = this corpus has no key. Also runs **automatically** after `one`/`sweep`/`node`/`live`/`idle` and after each `compare` arm; `--no-grade` suppresses it, and the automatic hook never changes a run's exit status |
| list runs | `scripts/analytics.sh runs [--sequential]` | run folders, newest first (`--sequential`: the comparisons) |
| newest run | `scripts/analytics.sh last [--sequential]` | the newest folder plus its verdict table |

**Copy-pasteable — one model, then two models.** `up` is optional: `one`/`sweep`/`node`
call `ensure_server` and exit `3` when nothing answers on the port, so either start the
server once and reuse it, or start it per label (as below).

```bash
# one model: one server, one capture folder per --label
scripts/analytics.sh up --model qwen25_3b_instruct   # /health awaited, name recorded
scripts/analytics.sh sweep --label qwen-sweep        # FILE defaults to the package sample
scripts/analytics.sh down                            # SIGINT -> SIGTERM -> --force

# two models: one command file, one comparison.md, strictly sequential
scripts/analytics.sh compare qwen25_3b_instruct llama32_3b_instruct --label qwen-vs-llama

# read either history (sequential/ never pollutes the single-model one)
scripts/analytics.sh runs --sequential               # comparisons, newest first
scripts/analytics.sh last --sequential               # newest one: checks + tables
```

`up --model NAME` and `compare A B` resolve `NAME` through `config/models.yaml`
(`model_path`, `port`, `extra_args`) and adopt that entry's port; each model folder keeps
its own `report.json`, `report.md`, `events.jsonl`, `commands.txt` and `llama-server.log`
beside the shared `commands.txt` and the one `comparison.md`. The verified-live example is
`analytics_runs/sequential/2026-11-25-smoke-two-model-3/` (a 2-line input, kept as that
folder's `commands.txt`; §3, `planner_log.md`).

Options that change what is measured: `--label NAME` (the date is prepended; a same-day
rerun of the same name becomes `-2`, `-3` …), `--model NAME` (`up`/`compare`), `--no-airlock`,
`--no-go-to` (swaps the prompt file), `--timeout S`, `--port N`, `--simple-discovery`.
`--sequential` re-points `runs`/`last` at the comparisons. Exit codes: `0` ok, `1` an
exchange failed (the report still exists), `2` usage, `3` preflight — no server, no binary,
nothing to replay, or (for `compare`) a server on the port that this script did not start.

**`scripts/analytics.sh help` is the cheat sheet; `ros2 run llm llm_analytics --help` is the
source of truth for the raw flags.**

### 2.1 What to read & conceptual pitfalls

Read, in this order: the per-exchange console line (`http 200 | 4200 ms | 38.4 tok/s | JSON
ok`), the summary block (warm-up timed apart), then the run's `report.md` / `report.json` —
the markdown twin is written automatically beside `--out`. `events.jsonl` is the log of
record and replays with no server and no ROS. To diff two runs, compare
`request.body_sha256` per command: same hash ⇒ same request, so a latency difference is the
machine, not the prompt.

**Reading the output — metric cheat sheet** (labels verbatim from `format_summary()`)

| Line in the summary | What it counts | How to read it |
|---|---|---|
| `exchanges N (warmup N, completion N, other N)` | every recorded call, split by `classify_exchange` | `warmup 0` is **normal** in `sweep`/`one`: only the node's `ciao` probe (`n_predict 8`) is tagged warm-up, and `--exec-file` never sends it. `warmup wall ms` keeps that cold call out of the averages. |
| `failures` · `retries` | exchanges with HTTP ≠ 200 · completions carrying `is_retry` | `retries 0` in `sweep`/`one` — no node, so no retry loop; use `node` when retries are the subject. |
| `prompt parsed` | request prompt carried the v2 template header (`PROMPT_HEAD`) | below `exchanges` means some line was not a planner request (or the prompt file changed). |
| `json valid N (trailing text in M)` | node's own `raw_decode` found JSON first · completions with bytes after it | `M > 0` is not a failure — the JSON parsed and the model kept talking (console: `+N chars after the JSON`). |
| `airlock accepted A rejected R (…)` | `--airlock` verdicts, tallied by error class | `IntentSchemaError` = valid JSON failing the intent schema/**range** check; `EmptyPlanError` = no move survived (ambiguous/impossible command — the correct refusal). It checks schema and ranges, **not semantic intent**: a schema-valid plan can still be the wrong action. |
| `wall ms mean/median/p95/max (n=…)` | end-to-end latency per completion | **median is the steady-state warm latency**; `max` (and to a lesser degree `mean`) is skewed by the cold first call — compare medians across runs. |
| `prompt eval … t/s` (+ `prefill ms`, `prefill share`) | prompt processing rate / time | call 1 pays the full cold prefill (~55 s at 3B q5 on CPU); warm calls hit the prompt cache and drop to ~1 s. `prefill share` is its % of server time. |
| `generation … t/s` (+ `decode ms`) | token generation rate / time | the steady-state model speed (e.g. 6.8 t/s); prompt-cache hits do not change it, so compare this, not `wall ms`, across prompts. |
| `overhead ms` | proxy wall clock minus `server_ms` | cost of the extra localhost hop (~7 ms expected); a spike blames the proxy, not the model. |
| `tokens total evaluated/predicted/cached` | prompt tokens actually processed · generated · prompt-cache reuse | `cached` climbing across a sweep is the cache working; `evaluated` is what prefill really recomputed. |
| `budget used …%` · `budget limited N` | share of `n_predict 512` consumed · answers that hit it | read alongside per-exchange `stop=` / `load.stop_type`: `eos` finished on its own, `limit` hit the budget (the plan may be cut mid-JSON). |
| `rss MiB baseline/peak/last/delta` | `llama-server` host RAM from `/proc/<pid>/status` | **host RAM (`VmRSS`/`VmHWM`), not GPU VRAM**; a growing `delta` across a sweep is the leak signal. |
| `kv cache …` · `metrics delta` | KV occupancy from `/slots` · counter deltas from `/metrics` | expect `kv unknown of N tokens` and `metrics not served (llama-server without --metrics)` until NEXT-06 — a known limit of this build, not a broken run. |

The wrapper owns the folder, both flags and the `/health` check. These are the traps it
cannot do for you:

- `one` / `sweep` (`--exec-file`) **do not start the node and test no retries** — use `node`
  when the retry loop is the thing under test.
- A `node` dry run **still writes** the generated mission to
  `f1tenth_behavior/share/f1tenth_behavior/missions/llm_generated/` — expected; inspect or
  delete it.
- Two runs are comparable only when the prompt `sha256` **and** every `request.body_sha256`
  match. `--no-go-to` swaps the prompt **file**, so its numbers describe a different system.
- **Context length is a model property here, not a launch decision.** `llm.launch.py` passes
  no `-c`, so `llama-server` adopts the GGUF's own `n_ctx_train`: **32768** for
  `qwen25_3b_instruct`, but **131072** for `llama32_3b_instruct` — at ~115 KB of KV per token
  that is ~15 GB of cache, and on this 16 GiB host the kernel OOM-killed the server mid-load
  (2026-11-25, `journalctl -k`). `models.yaml` therefore pins `-c 16384` on the Llama entry
  (~1.9 GB KV, ~4.2 GB RSS). Consequence for a comparison: the two arms can differ in `n_ctx`
  by necessity — read `server … n_ctx` in each arm's `report.md` before attributing a latency
  difference to the model.
- A non-zero exit on a sweep means **at least one exchange failed** (the sweep still finishes
  and writes its report); read `session.warnings` for which line.
- `/metrics` returning **501** is expected on this build — `llm.launch.py` passes no
  `--metrics`, so the poller disables itself and says so (NEXT-06). RSS and `/slots` keep
  working.

*References to §2.1–§2.4 inside older `planner_log.md` entries date from the pre-2026-11-25 layout and are
kept as written.*


---

## 3. Current state — built / unit-tested / verified-live

**The headline, stated plainly: the tool is fully built, offline-tested and — since
2026-11-12 — verified live against a real model.** `alex-desktop` now runs
`llama-server` (pid 95960, `:8083`) on
`/home/alex/projects/llm/models/qwen2.5-3b-instruct-q5_k_m.gguf`, so the refusal path
(5 × HTTP 502) is no longer the only evidence: NEXT-02 recorded **5 real generations,
5/5 JSON-valid, 0 transport failures** through the proxy. Artifacts are kept untouched
in `src/f1tenth_intelligence/llm/analytics_runs/NEXT-02-first-capture/` (tracked since
2026-11-28, D-B reversed) and replay offline with `--replay events.jsonl`.

**Second capture, 2026-11-18 — the first one large enough to benchmark:** 20 Italian
commands, 139 s, **20/20 JSON-valid, 0 failures, 0 retries**, airlock 12 accepted /
8 rejected. Judged by hand against the prompt's own rules, **9/20 produced the intended
plan** and **3 of the 12 accepts were silently wrong** — the airlock validates schema and
range, not intent. `analytics_runs/2026-11-18-20_first_attempt/` (tracked since 2026-11-28,
D-B reversed) holds
`report.{json,md}`, `events.jsonl`, the replayed twin, the `NOTES.md` verdict table and
`commands.txt` — the input itself, copied beside the capture since D-F.
It also filed **BUG-02** (`planner.md` §3) and gave `reverse` its first live evidence.

The model under test is **Qwen2.5-3B-Instruct, q5_k_m** — 3 B parameters, 4 slots,
n_ctx 32768 — measured at **6.8 tok/s** decode. Its one systematic failure mode, visible
for the first time here, is dropping `guard`/`thresh` on a `straight` move, which the
schema rejects; the airlock caught it 2 of 5 times.

**Two models, 2026-11-25 — the sequential `compare` pipeline is verified live.**
`config/models.yaml` now holds **two** entries on the same port: `qwen25_3b_instruct`
(`qwen2.5-3b-instruct-q5_k_m.gguf`, :8083, GGUF default `n_ctx` 32768) and the newly
registered `llama32_3b_instruct` (`Llama-3.2-3B-Instruct-Q5_K_M.gguf`, :8083,
`extra_args: ["-ngl", "999", "-c", "16384"]` — the `-c` exists because this GGUF's
`n_ctx_train` is 131072 and the uncapped server was OOM-killed, §2.1 / `planner_log.md`). One command,
`scripts/analytics.sh compare qwen25_3b_instruct llama32_3b_instruct /tmp/smoke_2models.txt
--label smoke-two-model`, booted each server in turn, ran the same 2 Italian commands,
stopped it and rendered
`analytics_runs/sequential/2026-11-25-smoke-two-model-3/comparison.md` (tracked since
2026-11-28, D-B reversed;
the `/tmp` input was deleted afterwards, but its text — and a byte-identical copy in each
arm's folder — is that run's `commands.txt`, D-F).
Both arms booted, answered and stopped cleanly (`down :8083 no longer answers` twice, tool
exit 0 twice) and every check read `match` (command file `6c185c307322`, prompt
`84ab53aa1ea8`, 2/2 identical `body_sha256`). Result: both 2/2 JSON-valid, 0 failures,
0 retries; airlock qwen 1 accepted / 1 rejected (`IntentSchemaError` on
`{'mode':'straight'}`, BUG-01 again) vs Llama 2 accepted; median wall 36519 vs 38948 ms;
decode 6.1 vs 4.5 tok/s; peak RSS 3657 vs 4175 MiB. Two same-label attempts (`-` and `-2`)
remain on disk as partial captures — one killed mid-run, one by the OOM killer — and are
kept, not deleted: `-3` is the only folder with a `comparison.md`. Read it with
`scripts/analytics.sh last --sequential`.

| Component | Built | Unit-tested | Verified-live | Note |
|---|---|---|---|---|
| Recording proxy (`CompletionProxy`, `:8084`→`:8083`) | ✓ | ✓ | **✓ 2026-11-12** | 5 exchanges recorded live; refusal path (5 × 502) was the only earlier evidence |
| Exchange analyser (`analyse_exchange` + parse/summarise helpers) | ✓ | ✓ | **✓ 2026-11-12** | real `timings`, `overhead_ms`, budget, `stop_type` on live traffic |
| `--exec` (node-driven, dry run default) | ✓ | ✓ | ✗ | unchanged: no node was run this session; 5 × 502 from the earlier attempt |
| `--exec-file` (batch, node's v2 payload) | ✓ (committed) | ✓ (9 new tests) | **✓ 2026-11-12, ✓ 2026-11-18** | NEXT-02: 5 commands, 5/5 JSON-valid, 0 failures, 0 retries. 2026-11-18: 20 commands, 20/20 JSON-valid, 0 failures, 0 retries, airlock 12 accepted / 8 rejected, 139 s |
| `--replay` (offline summary) | ✓ | ✓ | n/a | offline by design, no server needed |
| `--probe` (`/health`, `/props`, `/slots`, `/metrics`, 8-token gen) | ✓ | ✓ | **✓ 2026-11-12** | every endpoint answered; `/metrics` **501** on this build |
| `--airlock` (`translate()` verdict) | ✓ | ✓ | **✓ 2026-11-12** | 2 accepted / 3 rejected, reason recorded per command |
| `MemoryPoller` (`/slots`, `/metrics`, `/proc` RSS) | ✓ | ✓ (canned fixtures) | **✓ RSS + `/slots`** / ✗ `/metrics` | 501 → poller disables itself and says so (NEXT-06) |
| `console_script` (`ros2 run llm llm_analytics`) | ✓ | — | ✓ 2026-11-04 | symlink install → source edits live |
| `llama-server` bringup (`llm.launch.py`) | ✓ | — | **✓ 2026-11-12 on `alex-desktop`** | Qwen2.5-3B q5_k_m, 4 slots, n_ctx 32768; ~20–30 s load |
| Sequential 2-model `compare` + `scripts/compare_reports.py` | ✓ | ✓ (8 tests) | **✓ 2026-11-25** | `sequential/2026-11-25-smoke-two-model-3`: both arms clean, 2/2 identical bodies, qwen 1 acc/1 rej vs Llama 2 acc, 36519 vs 38948 ms median, 6.1 vs 4.5 tok/s |
| Pipeline measured: v2 node + translator + prompts/schema | ✓ | ✓ | partially | translator verified via `--airlock`; node + `/mission/*` still unrun |

**Test surface** (test functions per file, `llm/test/`): `test_llm_analytics.py` 83 ·
`test_intent_go_to.py` 59 · `test_intent_translate.py` 37 · `test_plan_translate.py` 36 ·
`test_planner_path.py` 15 · `test_llm_planner_request.py` 10 · `test_intent_evals_live.py` 3
(marker `llm`, needs the real model) · copyright/flake8/pep257 1 each — plus
`scripts/test_compare_reports.py` 8 (outside `llm/test/`, run from the workspace root).

**Last measured suite state (2026-11-04, not re-verified since — that is NEXT-03):**
llm package **71/71 green** from a sourced workspace; workspace-wide
`pytest -m "not llm"` = **6 failed / 306 passed / 1 skipped**. The 6 are the stale-payload
and prompt-example drifts (NEXT-05).

**Baseline is committed (2026-11-12, `60c2ce46`) and the package tree is clean.** That
commit carries the `--exec-file` pass (`llm_analytics.py` +211, 9 tests,
`test/commands.sample.txt`, README runbook +107, `memory.md` +23) together with
`planner.md`, `memory-bank/`, `changelog.md` and `.clinerules` — 13 files, 1337 insertions.
`git status --short -- src/f1tenth_intelligence/llm/` is empty. Files belonging to *other*
packages are still modified in the tree and were deliberately left out of it (root
`README.md`, `output/`, `f1tenth_sim/`, `f1tenth_perception/`, `f1tenth_more/`). NEXT-01 and
NEXT-02 are both `Done`; the ✗ left in this table are the live `--exec` row and `/metrics`
(NEXT-06).

**Documented drifts that touch this tool** (full register in `llm/memory.md`):
drift 7 was **half retired on 2026-11-12** — `--exec-file` is now `verified-live`, and the
"no GGUF, no `llama-server` on `alex-desktop`" clause is simply false (both exist; see `planner_log.md`);
`--exec` is still unexercised live. Standing: standalone
`pytest test/test_llm_analytics.py` needs `src/f1tenth_behavior` on `PYTHONPATH` — 70/71
unsourced, 71/71 sourced (drift 8); the setuptools 84.2.1 build trap (drift 9);
`llm_analytics` is referenced by nothing else in the workspace.

