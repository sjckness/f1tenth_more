# benchmarks.md — thesis experiment log (runs, models, settings, results)

> Append-only experimental record. **Exempt by decision (2026-11-28) from the memory-bank's
> 800-word limit and from the `progress.md` pruning rules. History is never truncated, and no
> logged run is ever overwritten or deleted.**

**What this file is.** The evidence: every benchmark sweep that was actually run against a real
`llama-server`, which model and settings produced it, and what came out — separated from tool
development so that a thesis chapter can be assembled from it without reading the instrument's
changelog.

**What this file is not.** The instrument. `planner.md` (workspace root) keeps the backlog,
the open decisions and the BUG + ruling register; `docs/instrument.md` is the tool's own
manual (modes, CLI flags, metric cheat sheet); `planner_log.md` is its append-only session
log. When they disagree about the *tool*, those and
`src/f1tenth_intelligence/llm/memory.md` win; when they disagree about a *number*, the
capture under `analytics_runs/` wins over all of them.

**Where the raw evidence lives.** `src/f1tenth_intelligence/llm/analytics_runs/<YYYY-MM-DD-label>/`
(`report.json`, `report.md`, `events.jsonl`, `commands.txt`, `system_prompt.txt`,
`llama-server.log`), and `.../analytics_runs/sequential/<YYYY-MM-DD-label>/` for two-model
comparisons (a shared `commands.txt` + `comparison.md`, one sub-folder per model arm). **That tree
is committed** (decision D-B, reversed 2026-11-28: `planner.md` §2): this file keeps the
conclusions, the tree keeps the bytes, and `git log` keeps the day each capture appeared. A number
this file states can therefore be checked against the folder that produced it, offline, with
`--replay`. `system_prompt.txt` is the prompt that framed the run — byte-identical to the file
`--exec-file` loaded, and hashing to the `system_prompt_sha256` on every exchange — added the same
day because a prompt named only by its hash is a prompt nobody can read back. The 11 captures made
before the tool wrote it were backfilled afterwards, each only where the run's recorded sha256 proved
the copy (`84ab53aa1ea8`); the two empty `llama32_3b_instruct` arms never captured an exchange and so
have neither a report nor a prompt.

**Outline.** §0 rules and comparability keys → §1 hardware and model configurations → §2 thesis
experiment phases → §3 master run ledger → §4 sequential head-to-head comparisons → §5 run notes and
findings (newest first).

---

## 0. Rules & Comparability Keys

1. **Append at the top; never edit an existing entry.** New runs go above older ones in §3 and §5.
   A correction is a *new* entry that says what changed and why — the superseded number stays
   visible. This is the same rule as the `.clinerules` ANALYTICS RUN PROTOCOL, one level up.
2. **One run, one folder.** Every sweep writes into its own `analytics_runs/YYYY-MM-DD-<label>/`
   (`-2`, `-3` … on a same-day rerun). `--out` and `--events` truncate by design, so the per-run
   folder is the only thing protecting history.
3. **Five comparability keys. A run missing any of them is a rumour, not a measurement:**

   | Key | Where it comes from | Why it is the key |
   |---|---|---|
   | `commands_sha256` | the `- input:` line of `report.md`; the `commands.txt` written beside `--events` | same input = same questions. §3's `Cmds` column is only the *count* |
   | `system_prompt_sha256` | the `- system prompt sha256:` line of `report.md`, verifiable against `system_prompt.txt` beside it | a prompt edit (including `--no-go-to`, which swaps the prompt *file*) is a new system, not a new run |
   | model key | `config/models.yaml` (`qwen25_3b_instruct`, `llama32_3b_instruct`) | one name for GGUF + path + port + `extra_args` |
   | `n_ctx` | the `server … n_ctx` line of `report.md` | a **configuration** difference, never a model difference |
   | host machine | §1 | CPU, thread count and RAM decide tok/s and peak RSS |

4. **Compare medians and decode tok/s, not means and maxima.** `mean`/`max` wall time carry the cold
   first request (≈47–66 s of prefill). The median is steady state; decode tok/s is the only figure
   that isolates the model from the prompt cache.
5. **The airlock is not a correctness oracle.** It checks JSON validity, the intent schema and the
   per-guard ranges. A schema-valid plan can still be the wrong action, so `Semantic OK` is a human
   column and is only filled where a `NOTES.md` was written next to the capture — a dash means
   *not judged*, never *passed*.
6. **`JSON Valid` is not `correct`.** `json valid N (trailing text in M)` counts the node's own
   `raw_decode` succeeding. Refusing a command (`EmptyPlanError`) is a **correct** outcome for an
   ambiguous or impossible command, and it is still JSON-valid.
7. **Re-analysis reads the saved JSONL, never a live server:**
   `ros2 run llm llm_analytics --replay <run>/events.jsonl --out <run>/replayed.json`. A `replayed.*`
   file is an artefact of a capture already in §3 — never a second row.
8. **A partial attempt is still evidence.** A comparison killed mid-run keeps its folder and its
   ledger row, marked ⚠, because the aborted attempt usually explains the configuration that fixed
   it (§4.3).

9. **Re-grading reads the saved JSONL too.** `python3 scripts/score_capture.py <capture>`
   re-derives `eval.*` from `events.jsonl` with no server. A capture re-graded by a later
   key overwrites its own `eval.*` and records the new key sha in `eval.json` — that is not
   a new run and never a new ledger row. The capture beside it is still never rewritten.
   The **key sha256** is the comparability key for correctness, the way the prompt sha is
   for latency: the same capture can legitimately be scored by two keys, and each eval says
   which one did it.

## 1. Hardware & Model Configurations

### 1.1 `alex-desktop` — the only host that has produced a capture so far

| | |
|---|---|
| Hostname | `alex-desktop` |
| CPU | Intel Core i5-6600K @ 3.50 GHz — **4 cores / 4 threads** |
| GPU | **none.** `llama-server` prints `warning: no usable GPU found, --gpu-layers option will be ignored` and `one possible reason is that llama.cpp was compiled without GPU support` |
| RAM | 15 927 MiB total (**≈15.6 GiB**, quoted as "16 GiB") + 4 095 MiB swap |
| llama.cpp build | `b12347-8ca5a8008` per `llama-server --version` (the server's own log carries **no** version line, so per-capture build identity is only recorded for the sequential arms — see §5 *Evidence gaps*); `init: llama threadpool init, n_threads = 4` |
| Binary / cwd | `~/projects/llm/llama.cpp/build/bin/llama-server`, cwd `~/projects/llm/llama.cpp` — **must be overridden at launch**: `stack_params.yaml`'s `llama_server_path` default (`/home/llm/llama.cpp/build/bin/llama-server`) is the Jetson's path and does not exist here (`planner.md` D-G, `scripts/analytics.sh up` autodetects) |
| Model store | `~/projects/llm/models/` |
| `/metrics` | HTTP **501** — `llm.launch.py` passes no `--metrics`, so KV occupancy is unmeasured (`planner.md` NEXT-06) |

Two consequences for reading §3: `-ngl 999` is a **no-op** on this host, so every tok/s figure is
4-thread CPU inference; and the ~3.6 GiB (Qwen) / ~4.2 GiB (Llama) RSS ceilings against 15.6 GiB are
exactly why two models cannot coexist, hence the strictly sequential `compare`.

### 1.2 Target hardware (Phase 4) — placeholder, no captures yet

| | |
|---|---|
| Board | Jetson Orin / Thor — the `stack_params.yaml` defaults and `docker/{cpu,gpu,jetson-thor}/` target it |
| Offload | GPU via `-ngl` (meaningful there; a no-op on `alex-desktop`) |
| RAM / VRAM | `TBD` |
| Memory + thermals | `tegrastats` (GPU sampling is still a stated blind spot, `planner.md` NEXT-06) |
| Captures | **none** — no row in §3 may be attributed to this host until a folder exists under `analytics_runs/` |

### 1.3 Registered models (`src/f1tenth_intelligence/llm/config/models.yaml`)

| Key | GGUF under `~/projects/llm/models/` | Size | Port | `extra_args` | `n_ctx` in practice | Measured peak RSS | Measured decode |
|---|---|---|---|---|---|---|---|
| `qwen25_3b_instruct` | `qwen2.5-3b-instruct-q5_k_m.gguf` | ~2.3 GB | 8083 | `-ngl 999` | **32768** (the GGUF's own `n_ctx_train`) | 3654–3661 MiB | 5.5–8.5 t/s |
| `llama32_3b_instruct` | `Llama-3.2-3B-Instruct-Q5_K_M.gguf` | ~2.3 GB | 8083 | `-ngl 999 -c 16384` | **16384** (pinned — see below) | 4175–4178 MiB | 4.5–6.4 t/s |

- **Same port on purpose.** `scripts/analytics.sh compare A B` runs the two arms strictly one after
  the other and hands `:8083` back between them; a second port would only invite a stale server to
  survive a run nobody noticed.
- **`-c 16384` is a defect workaround, not a tuning choice.** Llama-3.2's GGUF declares
  `n_ctx_train 131072`; `llm.launch.py` passes no `-c`, so `llama-server` would adopt it → ~115 KB of
  KV per token → ~15 GB of cache → instant OOM on a 16 GiB host. Measured 2026-11-25: the kernel
  killed the server at `anon-rss:8904528kB` mid-load (`journalctl -k`). At 16384 the KV cache is
  ~1.9 GB and the server settles at ~4.2 GiB.
- **The cost of the workaround:** the arms differ in `n_ctx` by necessity (32768 vs 16384). Read
  `server … n_ctx` before attributing a latency difference to the model.
- **Unregistered but still on disk:** `v2_MPCLLM_structpruned_10-q5_k_m.gguf` (was port 8082, for the
  removed `llm_mpc_tuner_node`). Deliberately not deleted, deliberately not a benchmark arm.

## 2. Thesis Experiment Phases

Cumulative, and measured **against** the Phase 1 baseline on the same command file. A prompt change
is a new phase, not a new run of the old one: each phase records its own `system_prompt_sha256`.

| Phase | Name | What changes | Status | Evidence |
|---|---|---|---|---|
| **1** | **Unconstrained baseline** | Nothing beyond today's system: `planner_system_prompt.v2.it.txt` (sha `84ab53aa1ea8`), envelope-only `json_schema` (`plan: array of object`), no guard defaulter, `--exec-file` = one generation per command (**no retries**) | Instrument as built; `--airlock` on, `go_to` enabled | **every capture in §3** (2026-11-12 → 2026-11-28) |
| **2** | **Prompt & retry fixes A′/B** | **A′** — reject explicitly in Python *before* `jsonschema.validate` (`plan[0]: straight phase is missing guard (wall\|front_object\|distance)`), so the node's retry finally receives actionable text while validation stays strict. **B** — one explicit prompt rule plus a negative example; changes the prompt sha, so it needs a **fresh live** capture (`--replay` cannot validate it: it replays generations the old prompt produced) | **Proposed, deliberately not implemented** (`planner.md` §3 BUG-01 / BUG-02) so the baseline rejection rate stays measurable | none yet |
| **3** | **GBNF grammar** | Replace the envelope-only `json_schema` with decode-time grammar — either a hand-written GBNF, or a llama.cpp build whose JSON→grammar path supports `oneOf` / `required` / `additionalProperties:false` — so a guardless `straight` or a `front_object` without `thresh` cannot be emitted at all | Not started. JSON validity is already 100 %, so the metric is **first-attempt schema errors → 0**, not JSON | none yet |
| **4** | **Jetson hardware validation** | Same command files, same prompts, on Orin/Thor with GPU offload (`-ngl`); `tegrastats` for memory and thermals | Placeholder, §1.2 | none yet |

**How to read across phases.** Phase 1 is the control: 100 % JSON-valid, 0 failures, 0 retries — but
the airlock rejects 7–40 % depending on the command mix, and the rejects are almost entirely **two
named defects** (BUG-01: a `straight` phase with no `guard`; BUG-02: `front_object`/`distance` with no
`thresh`). A Phase 2/3 improvement must be reported against a *new* prompt sha; a Phase 4 result must
carry the same `commands_sha256` and `n_ctx` as its `alex-desktop` control.

## 3. Master Run Ledger

Newest first; one row per **capture folder**, so a `compare` contributes one row per model arm. Every
row below: host **`alex-desktop`** (§1.1), `system_prompt_sha256` **`84ab53aa1ea8`**
(`planner_system_prompt.v2.it.txt`), airlock **on**, `go_to` **enabled**, Phase **1** (§2).

| Date / Run Folder | Phase | Model | Cmds | Prompt SHA | JSON Valid | Airlock (Acc / Refused / SchemaErr) | Semantic OK | Median ms | Decode tok/s | Peak RSS |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-28 / `sequential/2026-11-28-50prompts/llama32_3b_instruct` | 1 | `llama32_3b_instruct` @16384 | 50 | `84ab53aa1ea8` | 50/50 | 41 / 5 / 4 | — | 6275.9 | 6.4 | 4177.7 MiB |
| 2026-11-28 / `sequential/2026-11-28-50prompts/qwen25_3b_instruct` | 1 | `qwen25_3b_instruct` @32768 | 50 | `84ab53aa1ea8` | 50/50 | 43 / 2 / 5 | — | 4238.1 | 8.4 | 3659.2 MiB |
| 2026-11-28 / `2026-11-28-50prompts` | 1 | `qwen25_3b_instruct` @32768 | 50 | `84ab53aa1ea8` | 50/50 | 43 / 2 / 5 | — | 4273.1 | 8.4 | 3659.1 MiB |
| 2026-11-25 / `sequential/2026-11-25-smoke-two-model-3/llama32_3b_instruct` | 1 | `llama32_3b_instruct` @16384 | 2 | `84ab53aa1ea8` | 2/2 | 2 / 0 / 0 | — | 38948.4 | 4.5 | 4175.1 MiB |
| 2026-11-25 / `sequential/2026-11-25-smoke-two-model-3/qwen25_3b_instruct` | 1 | `qwen25_3b_instruct` @32768 | 2 | `84ab53aa1ea8` | 2/2 | 1 / 0 / 1 | — | 36518.9 | 6.1 | 3656.8 MiB |
| 2026-11-25 / `sequential/2026-11-25-smoke-two-model-2/qwen25_3b_instruct` ⚠ | 1 | `qwen25_3b_instruct` @32768 | 2 | `84ab53aa1ea8` | 2/2 | 1 / 0 / 1 | — | 36226.9 | 6.0 | 3656.8 MiB |
| 2026-11-25 / `sequential/2026-11-25-smoke-two-model/qwen25_3b_instruct` ⚠ | 1 | `qwen25_3b_instruct` @32768 | 2 | `84ab53aa1ea8` | 2/2 | 1 / 0 / 1 | — | 38527.1 | 5.5 | 3657.0 MiB |
| 2026-11-25 / `2026-11-25-one-vai-dritto-e-alla-parete-gira-a-destra` | 1 | `qwen25_3b_instruct` @32768 | 1 | `84ab53aa1ea8` | 1/1 | 1 / 0 / 0 | — | 61325.0 | 6.7 | 3654.0 MiB |
| 2026-11-19 / `2026-11-19-test` | 1 | `qwen25_3b_instruct` @32768 | 1 | `84ab53aa1ea8` | 1/1 | 0 / 0 / 1 | — | 51000.4 | 8.4 | 3658.1 MiB |
| 2026-11-18 / `2026-11-18-20_first_attempt` | 1 | `qwen25_3b_instruct` @32768 | 20 | `84ab53aa1ea8` | 20/20 | 12 / 3 / 5 | **9/20** | 4282.8 | 8.2 | 3660.5 MiB |
| 2026-11-12 / `NEXT-02-first-capture` | 1 | `qwen25_3b_instruct` @32768 | 5 | `84ab53aa1ea8` | 5/5 | 2 / 1 / 2 | — | 4496.6 | 6.8 | 3661.3 MiB |

**Legend — `Airlock (Acc / Refused / SchemaErr)`.** Three counts that always sum to `Cmds`:

- **Acc** — accepted by the airlock (schema-valid, in range).
- **Refused** — `EmptyPlanError`: no executable phase survived, i.e. an ambiguous or impossible
  command. This is the *correct* refusal, not a defect.
- **SchemaErr** — `IntentSchemaError` **+** `IntentRangeError`: the model emitted a plan the intent
  schema, or a per-guard range, rejects. Today this is where BUG-01 and BUG-02 live.

**The other columns.**

- `Phase` → §2. A change here without a new prompt sha is a mistake, not a phase.
- `Cmds` — exchanges in the run's `commands.txt`. The *count* only; the `commands_sha256` for each
  row is recorded in that run's §5 key line.
- `Model` — the `models.yaml` key **and** the `n_ctx` the server actually used (read from
  `server … n_ctx`). The two arms differ here by necessity, not by choice (§1.3).
- `JSON Valid` — `summary.json_valid` / `exchanges`; `trailing text in 0` on every run so far.
- `Semantic OK` — hand-judged against the prompt's own rules, only where a `NOTES.md` sits next to the
  capture. **9/20 is the only judged sweep**; a dash means *not judged*, never *passed*.
- `Median ms` — `summary.wall_ms.median`, the steady state. `mean` and `max` carry the cold first
  request and are not comparable between runs.
- `Decode tok/s` — `summary.predicted_per_second.mean`. Qwen's *median* prints as 8.5 even when the
  mean is 8.2–8.4, so the mean is the honest cross-run figure.
- `Peak RSS` — `server.rss_peak_mb`: host `VmHWM` of the `llama-server` process, **not** VRAM.

**The two ⚠ rows** are aborted comparisons: each holds a complete Qwen arm and an **empty** Llama
folder (killed during reload / kernel OOM, §4.3). They stay because the append-only rule says a
partial attempt is still evidence — and `-2` is the capture that produced `-c 16384`.

**Not rows.** `analytics_runs/_server/` (rotating `llama-server.log` + `current_model`) and every
`replayed.json` / `replayed.md` (offline re-analysis of a capture already counted) are artefacts, not
runs. `NEXT-02-first-capture` is a row; its `replayed.*` files are not a second one.

## 4. Sequential Head-to-Head Comparisons

`scripts/analytics.sh compare A B [FILE]` runs the two arms **one at a time** — the second starts only
after the first is down and its RAM is released — so a latency difference is the model's, not
contention. `scripts/compare_reports.py` writes each folder's `comparison.md`, which first checks the
things that would otherwise invalidate the delta (same `commands_sha256`, same system prompt,
`body_sha256` identical position by position) and only then reduces the two captures.

### 4.1 `2026-11-28-50prompts` — 50 commands, the headline comparison

| Check | Result |
|---|---|
| command file `commands_sha256` | `3d6989555a72` — A match · B match |
| system prompt `84ab53aa1ea8` | A · B → match |
| request bodies (`body_sha256`, position by position) | **50/50 identical** |
| command text | 50/50 identical |

| Metric | `qwen25_3b_instruct` (A) | `llama32_3b_instruct` (B) | **B − A** |
|---|---|---|---|
| Exchanges / failures / retries | 50 / 0 / 0 | 50 / 0 / 0 | ±0 |
| JSON valid | 50/50 (100 %) | 50/50 (100 %) | ±0 |
| Airlock accepted / rejected | 43 / 7 | 41 / 9 | −2 acc / +2 rej |
| Airlock error classes | `IntentSchemaError` 5, `EmptyPlanError` 2 | `EmptyPlanError` 5, `IntentRangeError` 2, `IntentSchemaError` 2 | classes differ (§4.1.1) |
| **Median wall** | **4238.1 ms** | **6275.9 ms** | **+2038 ms (+48 %)** |
| Mean wall / p95 | 5617.6 / 7888.1 ms | 7619.6 / 10974.5 ms | +2002 / +3086 ms |
| **Decode speed (mean)** | **8.4 t/s** | **6.4 t/s** | **−2.0 t/s (−24 %)** |
| Median decode ms / median prefill ms | 3076.2 / 1098.0 | 4677.6 / 1729.9 | +52 % / +58 % |
| Prompt eval (mean) | 19.9 t/s | 12.4 t/s | −7.5 t/s |
| Predicted tokens (50 cmds) | 1555 | 1588 | +33 (+2 %) |
| **Peak server RSS** | **3659 MiB** | **4178 MiB** | **+519 MiB** |
| Wall duration | 281.9 s | 381.6 s | +99.7 s |
| `n_ctx` | 32768 | 16384 | *config, not model* |

**The delta is throughput, not verbosity.** The two arms emitted almost the same number of tokens
(1555 vs 1588), so nothing about the +2038 ms median is "Llama talks more": it is ~1.5× slower in
**both** phases (median prefill +58 %, median decode +52 %) on the same 4 threads. Contention is ruled
out by construction, and `body_sha256` matching rules out the harness. The +519 MiB RSS is independent
of the context setting and is what forbids ever running both concurrently.

#### 4.1.1 Where the verdicts diverge — 12 of 50 positions

**Llama refuses, Qwen accepts (7).**

| Positions | Llama's error | What Llama did | What Qwen did |
|---|---|---|---|
| #3, #10 | `IntentRangeError` — `guard 'wall': thresh 5.0` / `6.0 outside the permitted range` | expressed "percorri **5** metri" / "dritto per **6** metri" as a **wall** guard carrying the spoken number verbatim | accepted 1 / 2 moves (a bounded forward distance) |
| #23, #28 | `IntentSchemaError` — `{'mode': 'go_to', 'tar…` | converted an *ostacolo* / *scatola* pass-through into a `go_to` with a target the schema rejects | accepted 1 move |
| #35, #43, #44 | `EmptyPlanError` — no executable phase | refused "sedia", "finestra", "semaforo" | accepted 1 move each |

**Qwen refuses, Llama accepts (5).** All five are Qwen emitting a `guard` block the schema rejects:

| Positions | Qwen's error | Llama |
|---|---|---|
| #6, #25, #26, #27 | `IntentSchemaError` — `{'mode': 'straight', …` / `{'mode': 'go_to', 'gua…` (a guard the schema rejects: BUG-02 family) | accepted 2 / 3 / 3 / 2 moves |
| #50 | `IntentSchemaError` — `intent does not validate: {'mode': 'straight'}` — **no guard at all** (BUG-01) | accepted 3 moves |

Read together: **the two models fail on opposite sides of the same document.** Qwen gets the
cross-guard semantics right and forgets the `guard`/`thresh` shape; Llama gets the guard shape right
and then invents a `wall` threshold from the literal number, or a `go_to` target for an object it
cannot name. Neither failure is JSON, and neither is fixable by prompt wording alone — #6/#25/#26/#27/#50
are exactly the cases Phase 2 (A′/B) and Phase 3 (GBNF) target.

**Same verdict, different plan — 5 positions (both accepted).** #2 (1 move vs 1 move + 1 `unsupported`
+ `requires_confirmation`), #7 (2 vs 3 moves), **#14 (3 vs 5)**, **#20 (5 vs 6)**, #48 (2 moves +
2 `unsupported` vs 2 moves + 1). A plan that validates is not a plan that is right; that gap is why
§3's `Semantic OK` exists and why the airlock cannot fill it.

`scripts/analytics.sh last --sequential` reprints both tables from the capture;
`comparison.md` keeps the per-position latencies.

### 4.2 `2026-11-25-smoke-two-model-3` — 2 commands, the first live `compare`

| Metric | `qwen25_3b_instruct` (A) | `llama32_3b_instruct` (B) | **B − A** |
|---|---|---|---|
| command file `commands_sha256` `6c185c307322` | match | match | — |
| Request bodies / command text | 2/2 identical | 2/2 identical | — |
| Exchanges / failures / JSON valid | 2 / 0 / 2 | 2 / 0 / 2 | ±0 |
| Airlock | 1 accepted / 1 rejected (`IntentSchemaError` 1) | 2 accepted / 0 rejected | +1 acc |
| Median wall (= mean, n=2) | 36519 ms | 38948 ms | +2429 ms |
| Decode (mean) | 6.1 t/s | 4.5 t/s | −1.6 t/s |
| Peak RSS | 3657 MiB | 4175 MiB | +518 MiB |
| `n_ctx` | 32768 | 16384 | *config* |

Only position 1 diverges: `vai dritto e gira a sinistra alla parete` → Qwen `IntentSchemaError` on
`{'mode': 'straight'}` (BUG-01), Llama `Accepted: 2 moves`; 65.4 s vs 66.2 s (both cold). Position 2
(`vai dritto, al muro gira a destra e avanza 2 metri`) → both `Accepted: 3 moves`, 7.7 s vs 11.7 s.
With n=2 read this as a **harness verification, not a model ranking** — but the +518 MiB RSS gap and
the BUG-01 divergence both reproduce at 50 commands (§4.1), which is why this smoke was worth keeping.

### 4.3 Aborted attempts (kept on purpose)

| Folder | Qwen arm | Llama arm | Why it stopped |
|---|---|---|---|
| `2026-11-25-smoke-two-model` | complete: 2/2 JSON, 1 acc / 1 rej, median 38527.1 ms, 5.5 t/s, 3657.0 MiB | **empty folder** | killed while Llama reloaded |
| `2026-11-25-smoke-two-model-2` | complete: 2/2 JSON, 1 acc / 1 rej, median 36226.9 ms, 6.0 t/s, 3656.8 MiB | **empty folder** | kernel OOM at `anon-rss ~8.9 GiB` — Llama adopting its 131072-token `n_ctx` |
| `2026-11-25-smoke-two-model-3` | complete | complete | — **the only folder with a `comparison.md`** |

`-3` exists because `-2` failed; `-c 16384` in `models.yaml` exists because of `-2`. Deleting either
partial folder would erase the reason the configuration looks the way it does — and a benchmark log
that silently drops its failures is not a benchmark log.

### 4.4 Reproducibility check — Qwen, same 50 commands, twice

`2026-11-28-50prompts` (standalone sweep, started 15:40) and the Qwen arm of
`sequential/2026-11-28-50prompts` (started 15:51) are two independent sweeps of the same
`3d6989555a72` file on the same host:

| | standalone | sequential arm | Δ |
|---|---|---|---|
| JSON valid / failures / retries | 50/50 / 0 / 0 | 50/50 / 0 / 0 | ±0 |
| Airlock | 43 acc / 7 rej (`IntentSchemaError` 5, `EmptyPlanError` 2) | **identical** | ±0 |
| Median wall | 4273.1 ms | 4238.1 ms | **−0.8 %** |
| Decode (mean) | 8.4 t/s | 8.4 t/s | ±0 |
| Peak RSS | 3659.1 MiB | 3659.2 MiB | +0.1 MiB |

Same verdicts, same counts, median within 1 %: that is the run-to-run noise floor on this host, and it
is the bar any Phase 2/3 change has to clear before it is worth reporting.

### 4.5 Correctness against the answer key (2026-12-11)

The airlock counts accepted and rejected. It cannot say whether the plan was the
**right action** — that is `planner.md` question 3. `analytics_runs/answer_key/`
now defines it for all 50 commands of `3d6989555a72`, and
`scripts/score_capture.py` grades any capture offline from its `events.jsonl`.

The comparability key for correctness is the **key sha256** recorded in each
`eval.json` (with the rulings it carries), not the prompt: the same capture can
be re-graded by a later key, and the eval names which one did it.

| Arm | Judged | Manoeuvre | Exact | Accepted-wrong | Wrong plan |
|---|---|---|---|---|---|
| `qwen25_3b_instruct` (standalone) | 50 | **37 (74 %)** | 36 | 4 | 9 |
| `qwen25_3b_instruct` (sequential arm A) | 50 | **37 (74 %)** | 36 | 4 | 9 |
| `llama32_3b_instruct` (sequential arm B) | 50 | **27 (54 %)** | 26 | 3 | 18 |

**The point.** The airlock scored these two models 43 vs 41 accepted — a 5 %
difference. Correctness scores them 37 vs 27 — a 20-point difference. Everything
between the two figures is plans that validate, pass the schema, and drive the
car somewhere the operator did not ask for.

**Llama's failure mode is systematic.** 14 of its 18 wrong plans emit
`guard: "wall"` where the command says "advance N metres":

> *"Avanza dritto per 2 metri e fermati."* → `{"mode":"straight","guard":"wall","thresh":2.0}`

That is "stop when the wall is 2 m away", not "drive 2 metres" — in a long
corridor the car drives to within 2 m of the wall. It is schema-valid, in range,
and the airlock accepts it. Qwen makes this substitution **zero** times.

**Qwen's failure mode is the opposite.** 4 of its 13 failures are
`accepted_wrong`: it produced an executable plan for a command the key says
should be refused. Those are the "silently wrong" accepts that
`2026-11-18-20_first_attempt/NOTES.md` described qualitatively; here they are
counted.

Qwen's two runs (a standalone sweep at 15:40 and the comparison's arm A at
15:51) agree exactly at 37/50 and 4 accepted-wrong, which is the same
reproducibility result §4.4 established for latency — the key and the grader are
deterministic.

## 5. Run Notes & Findings

Newest first, one entry per capture folder — except the three `smoke-two-model` folders, which share
one entry because they were one session. Each entry carries its **Keys** (the five comparability keys of
§0.3) so a row in §3 can be found, replayed or re-run without opening the JSON, and a **Takeaway** —
the sentence that belongs in the thesis. Raw numbers stay in the capture.

### 2026-12-11 · answer key + the first correctness numbers — and a correction to §4.1.1

**Keys.** `commands_sha256 3d6989555a72` · `system_prompt_sha256 84ab53aa1ea8`
· `qwen25_3b_instruct` @ 32768 vs `llama32_3b_instruct` @ 16384 · host
`alex-desktop` · key `key_3d6989555a72.json`, rulings R1–R8 · captures
unchanged (`2026-11-28-50prompts` and both arms of
`sequential/2026-11-28-50prompts`), graded offline by
`scripts/score_capture.py`.

**Result.** 37/50 vs 27/50 manoeuvre-correct; 4 vs 3 accepted-wrong. Full table
in §4.5.

**Correction to §4.1.1 (append-only: the old text stays).** §4.1.1 lists
positions #35, #43 and #44 as `EmptyPlanError` — *correct* refusals of "sedia",
"finestra", "semaforo". **#44 is wrong.** `semaforo` is `traffic light`, which
is one of the 80 classes in `intent_v1.json`, so refusing it is a **false
refusal**, not a correct one. #43 (`finestra`) stays a refusal under ruling R8,
because the non-class thing is the destination; #48 (`clacson`) is a partial
plan, not a refusal. The corpus's own tier heading called all eight "expected
refusals" — ruling R7 records that the headings are expectations, not rules.

**Takeaway.** The correctness gap (37 vs 27) is four times the airlock gap
(43 vs 41) on the same captures. A benchmark that reports only acceptance is
measuring whether the car was told *something legal*, not whether it was told
the right thing — and the two models differ far more on the second question.

### 2026-11-28 · `sequential/2026-11-28-50prompts` — A/B on 50 commands (headline)

**Keys.** `commands_sha256 3d6989555a72` · `system_prompt_sha256 84ab53aa1ea8` ·
`qwen25_3b_instruct` @ `n_ctx 32768` **vs** `llama32_3b_instruct` @ `n_ctx 16384` ·
host `alex-desktop` · airlock on, `go_to` enabled · `body_sha256` 50/50 identical · windows
15:51→15:56 (A) and 15:56→16:02 (B).

**Result.** 43 acc / 7 rej vs 41 acc / 9 rej; median 4238.1 vs 6275.9 ms; 8.4 vs 6.4 t/s;
3659 vs 4178 MiB. Full tables in §4.1, divergence map in §4.1.1.

**Takeaway.** The +48 % wall / −24 % decode gap is *throughput on identical output volume*
(1555 vs 1588 predicted tokens), not verbosity and not contention — so it survives any prompt-only
change and is the number Phase 4 has to move. Accuracy diverges on 12/50 positions and the failures
are mirror images: Qwen owns the semantics, Llama owns the guard shape. Do not quote the latency
without the `n_ctx` beside it (§1.3).

### 2026-11-28 · `2026-11-28-50prompts` — Qwen standalone, 50 commands

**Keys.** `commands_sha256 3d6989555a72` · `system_prompt_sha256 84ab53aa1ea8` ·
`qwen25_3b_instruct` @ `n_ctx 32768` · host `alex-desktop` · airlock on, `go_to` enabled · started
15:40, 11 minutes before the comparison's arm A.

**Result.** 50/50 JSON valid, 0 failures, 0 retries, 43 acc / 7 rej (`IntentSchemaError` 5,
`EmptyPlanError` 2), median 4273.1 ms, 8.4 t/s, 3659 MiB.

**Takeaway.** This is the **reproducibility anchor**: same file, same host, separate sweep, and it
agrees with arm A to 0.8 % in median with an identical airlock tally (§4.4). Any Phase 2/3 delta
smaller than ~1 % on this host is noise. Keep running the single-arm form for prompt experiments —
`compare` exists for model questions, not for every change.

### 2026-11-25 · `sequential/2026-11-25-smoke-two-model{,-2,-3}` — the smoke trio

**Keys.** `commands_sha256 6c185c307322` (all three) · `system_prompt_sha256 84ab53aa1ea8` ·
Qwen arms @ `n_ctx 32768`, the one Llama arm (`-3`) @ `n_ctx 16384` · host `alex-desktop` · airlock
on, `go_to` enabled.

**Result.** `-3` is the only folder with both arms (A 1 acc / 1 rej, median 36519 ms, 6.1 t/s,
3657 MiB; B 2 acc, 38948 ms, 4.5 t/s, 4175 MiB — §4.2). `-` and `-2` hold a complete Qwen arm and an
empty Llama folder (§4.3).

**Takeaway.** One session of harness iteration recorded in full: killed during reload → kernel OOM at
8.9 GiB → success after `-c 16384`. n=2 proves the *plumbing* (`body_sha256`, sequential teardown,
RSS capture) and reproduces both the BUG-01 divergence and the +518 MiB gap, but two commands where one
is cold cannot rank models — that is what the 50-command file is for.

### 2026-11-25 · `2026-11-25-one-vai-dritto-e-alla-parete-gira-a-destra` — 1 command

**Keys.** `commands_sha256 69b8025a9a70` · `system_prompt_sha256 84ab53aa1ea8` ·
`qwen25_3b_instruct` @ `n_ctx 32768` · host `alex-desktop` · 1 exchange, `vai dritto e alla parete
gira a destra`.

**Result.** 1/1 JSON valid, accepted 2 moves, 61325.0 ms, 6.7 t/s, 3654 MiB.

**Takeaway.** A one-command liveness check after registering `llama32_3b_instruct` — and the
counterpart to the 2026-11-19 refusal: with the clause order swapped, the same sentence is accepted.
`prefill share 94 %` (57.6 s of 61.3 s) means a single-command run measures **cold prefill, not
throughput**; never put one in a latency table.

### 2026-11-19 · `2026-11-19-test` — 1 command, minimal BUG-01 reproduction

**Keys.** `commands_sha256 28d827990549` · `system_prompt_sha256 84ab53aa1ea8` ·
`qwen25_3b_instruct` @ `n_ctx 32768` · host `alex-desktop` · 1 exchange, `vai dritto e gira a sinistra
alla parete`.

**Result.** 1/1 JSON valid, **0 accepted / 1 rejected** (`IntentSchemaError` on
`{'mode': 'straight'}`), 51000.4 ms (prefill 47.7 s = 94 % of wall), 8.4 t/s, 3658 MiB.

**Takeaway.** BUG-01 reduced to five words and one generation: the model emits a `straight` phase with
no `guard` at all, JSON is perfect, and the airlock rejects the whole plan. Same sentence, 47.7 s
prefill here and 57.6 s on 2026-11-25 — n=1 runs vary 21 % with nothing changed, which is the second
reason §4.4's ≤1 % reproducibility figure needed 50 commands to be believable.

### 2026-11-18 · `2026-11-18-20_first_attempt` — 20 commands, the only hand-judged sweep

**Keys.** `commands_sha256 7cb67840d37b` (the `commands.txt` beside the capture — the tool did not
write that file yet, so `NOTES.md` records that its 20 lines were checked against every
`input.command` in `events.jsonl` and match one for one; the sha identifies the copy, not the run-time
bytes) · `system_prompt_sha256 84ab53aa1ea8` · `qwen25_3b_instruct` @ `n_ctx 32768` · host
`alex-desktop` · window 14:27:46→14:30:05 (139.0 s) · `--replay` reproduces the summary identically.

**Result.** 20/20 JSON valid, 0 failures, 0 retries; **12 acc / 8 rej** (`IntentSchemaError` 5,
`EmptyPlanError` 3); median 4282.8 ms, p95 7962.5, max 52902.4 (the cold first request: 2644 tokens at
54.6 t/s = 48.4 s of prefill); 8.2 t/s steady; 3660.5 MiB.

**Semantic — 9/20 gave the operator the plan they asked for** (#1, 2, 3, 4, 7, 9, 10, 12, 13).
Three of the twelve accepts were silently wrong: #6 `distance 2.0` where the operator asked for the
*obstacle* condition, #11 divano → `dining table` (`couch` is in the enum), #17 "automobile blu" →
`car 1.0` with the attribute dropped and the threshold invented. Of the eight rejects, five were right
(#15, 16, 18, 19, 20) and three should have run (#5, #8, #14).

**Takeaway.** This is where the vocabulary of every later run comes from: BUG-02 named (only `wall`
has a `thresh` defaulter while the prompt *promises* `front_object` 1.0), the `go_to` class mapping
measured at **3/5**, and the distinction between "airlock accepted" and "actually right" established.
Its 40 % reject rate is **not** comparable with the 50-command file's 14 %: this sample is deliberately
adversarial wording in 20 lines. Comparability is `commands_sha256`, so Phase 2/3 must reuse
`3d6989555a72` and treat this set as a separate, harder probe.

### 2026-11-12 · `NEXT-02-first-capture` — 5 commands, the first capture ever

**Keys.** `system_prompt_sha256 84ab53aa1ea8` · `qwen25_3b_instruct` @ `n_ctx 32768` · host
`alex-desktop` · 5 exchanges · **no `report.md` and no `commands.txt`**: the folder holds only
`report.json`, `events.jsonl` and `replayed.{json,md}`, both artefacts of `--replay`, so the `input` sha
this file would normally carry does not exist and the command text survives only in `replayed.md` /
the events.

**Result.** 5/5 JSON valid, 0 failures, 0 retries; **2 acc / 3 rej** (`IntentSchemaError` 2,
`EmptyPlanError` 1); median 4496.6 ms, p95 7088.9; 6.8 t/s; 3661.3 MiB (from `report.json`).
Commands: the BUG-01 sentence twice (#1 `vai dritto e gira a sinistra alla parete`, #3 `gira a
sinistra, vai dritto, poi gira di nuovo a sinistra`), two accepted, and `vai dalla porta` correctly
refused as `unsupported`.

**Takeaway.** BUG-01 is present in the **first capture ever** and still present on 2026-11-28 (#50):
sixteen days of evidence with the defect intact and unpatched, which is precisely what lets Phase 2
measure a delta on the same input. The 6.8 t/s here versus 8.4 t/s on 2026-11-28 is *not* a build
regression claim — no build identity was recorded for this capture (§5 *Evidence gaps*).

### Evidence gaps (as of 2026-11-28)

The honest holes in the record, in the order a thesis chapter would need them closed:

1. **Phases 2, 3 and 4 have no captures** (§2). Phase 1 is the whole dataset today.
2. **The `--no-go-to` arm has never been swept.** Every row in §3 ran with `go_to` **enabled**, so
   "how often does the model invent a target when the capability is denied" is unmeasured — and that
   is the one command class where Llama's `go_to`-on-a-box failures (§4.1.1) would disappear.
3. **Retries are unmeasurable in Phase 1 by construction:** `--exec-file` sends one generation per
   command, so `retries 0` everywhere says nothing about the node's retry loop. Fix A′ has to be
   evaluated through the node, not through `llm_analytics`.
4. **No KV-cache occupancy:** `/metrics` returns 501, so the "is it context pressure or model speed"
   question cannot be answered from these captures (NEXT-06).
5. **Build identity is not per capture.** Only the six sequential arms and `_server/` keep a
   `llama-server.log`, and it has no version line; the six single-arm folders keep none. Record
   `llama-server --version` in the run notes whenever the binary changes.
6. **Only one sweep is hand-judged** (9/20). §3's `Semantic OK` is therefore mostly dashes — judging
   the 50-command file is the highest-value next step, because it is the file every phase shares.
7. **No Jetson capture** (§1.2), therefore no GPU-offload comparison and no thermal data.
