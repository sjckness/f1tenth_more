# planner.md — the living plan

> **What is here:** the backlog (§1), the open decisions (§2), and the bug + ruling
> register (§3). **Not here any more:** the instrument manual (`instrument.md`), the
> pipeline (`pipeline.md`), the document map (`structure.md`), and **the log**
> (`planner_log.md`).
>
> **Exempt by decision** from the memory-bank's 800-word limit and from the `progress.md`
> pruning rules: §3 only grows, and `planner_log.md` is never truncated.
>
> Until 2026-12-11 this was one 1106-line file. It was split by lifetime — what changes
> (here), what the tool does (`instrument.md`), what happened (`planner_log.md`) — and
> the sections were renumbered. The old→new map is at the top of `planner_log.md`; no log
> entry was rewritten.

**Subject:** `src/f1tenth_intelligence/llm/llm/llm_analytics.py` — a stdlib-only,
read-only recording proxy between `llm_planner_node` and `llama-server` — plus the
pipeline it exists to measure.

**Facts live elsewhere.** `src/f1tenth_intelligence/llm/memory.md` is authoritative for
topology, parameter routing and hardcoded values; `src/f1tenth_intelligence/llm/README.md`
owns the narrative (four-source rule, D1–D4, the analytics walkthrough). This file links
to them and does not restate or overrule them. If the two ever disagree, they win and this
file gets corrected in the same session.

## 0. How to use this file

**Status** — one per backlog row:

| Status | Means |
|---|---|
| `Idea` | written down, not agreed, no work started |
| `Agreed` | we decided to do it; scope is clear |
| `In progress` | someone is on it right now |
| `Done` | landed in a commit **and** a command proves it |
| `Blocked` | cannot proceed — the row says what it waits on |
| `Parked` | deliberately not now — the row says why |

**Evidence** — a second, independent axis, because "implemented" is not one state:

| Evidence | Means |
|---|---|
| `built` | the code exists and imports |
| `unit-tested` | offline tests cover it (no model, no server) |
| `verified-live` | it has been run against a real `llama-server` and the output was read |

A row may be `Done` at `unit-tested` (test-only work) or `Done` at `verified-live`.
It is never silently both. Anything marked `verified-live` names the date and the
artifact it was verified against.

**Rules of this file**

1. No row is `Done` without a commit sha **and** the command that proves it.
2. One row per item; discussion goes in `planner_log.md`, not into the row.
3. §0 is the stable part; §1 is re-ordered, §2 shrinks as decisions land, §3 only
   ever grows (a fixed bug or a ruling keeps its row and gains the fix sha), and
   `planner_log.md` grows forever.
4. Never delete a Log entry. Corrections are new entries that say what changed.


---

## 1. Backlog

Ordered by "what unblocks the most next", not by size. Review at the start of a session;
move a row to `In progress` before touching it.

| ID | Item | Why | Done when | Status | Evidence |
|---|---|---|---|---|---|
| **NEXT-01** | Commit the pending `--exec-file` pass (code + 9 tests + README runbook + `memory.md`); decide whether `memory-bank/`, `changelog.md`, `.clinerules` are tracked | The tool's newest mode and this planner were untracked; nothing can be called `Done` on a dirty tree | **`60c2ce46`** — `git status --short -- src/f1tenth_intelligence/llm/` prints nothing; D-D answered by doing it (all four tracked) | Done | unit-tested |
| **NEXT-02** | **First live capture** on the machine that holds the GGUF: `--exec-file test/commands.sample.txt --airlock`, keep report + JSONL | Every ✗ in `instrument.md` §3 waited on this. No live generation had ever been recorded | JSONL with 5 JSON-valid answers, tok/s, `overhead_ms`, KV/RSS; prompt name + sha256 copied into `planner_log.md` | **Done** | `verified-live` 2026-11-12 — `llm/analytics_runs/NEXT-02-first-capture/{report.json,events.jsonl}`; prompt `planner_system_prompt.v2.it.txt` sha256 `84ab53aa1ea8`; 5/5 JSON, 0 failures, airlock 2 accepted / 3 rejected — the two schema rejections are **BUG-01** (§3) |
| **NEXT-03** | Re-baseline `instrument.md` §3 here: `scripts/colcon_build.sh build/test --packages-select llm` | The 71/71 and 6F/306P figures date from 2026-11-04; the tree has moved | that section carries real, dated numbers | Agreed | — |
| **NEXT-04** | Test isolation: `pytest test/test_llm_analytics.py` must work unsourced (import guard → clean skip, or declare the dependency) | 70/71 from a bare tree makes a real failure indistinguishable from an environment miss | 71/71 from the package dir with no `PYTHONPATH` help | Idea | — |
| **NEXT-05** | Green the rest of the package: 3 stale payload tests in `test_llm_planner_request.py`, prompt-example count `17 == 14` | `--airlock` verdicts and prompt edits are only trustworthy on a green suite | `colcon_build.sh test --packages-select llm` green | Done | `unit-tested` 2026-12-14 — commits `5024e467` (fix), `a99bf6d7` (gate), `e04d2e9f` (scaffolding). `scripts/colcon_build.sh test --packages-select llm` → 341 passed, 25 skipped; `scripts/check.sh` → 10 passed, 0 failed, 1 warning. Not stale tests: `5736a761` had forced the v2 `json_schema` on the shared `_completion()`, so the legacy path rejected every reply; schema is v2-only again. Prompt sha unchanged `84ab53aa1ea8`. |
| **NEXT-06** | Close the two stated blind spots: pass `--metrics` in `llm.launch.py`; add opt-in `nvidia-smi`/`tegrastats` sampling | KV-from-metrics self-disables today; GPU load is unmeasured by design | KV occupancy reported live; GPU sampler behind a flag, documented in `instrument.md` §1.3 | Idea | — |
| **NEXT-07** | Use the tool for what it exists for: prove constrained decoding on this build (`budget_used`, `hit_token_limit`, `stop_type`, `trailing_chars`) | Prompt choices currently rest on an unmeasured assumption | One capture that settles it; conclusion written into `planner_log.md` | Idea | — |
| **NEXT-08** | `go_to` numbers: sweep a go_to command set → `target_not_found` / `target_lost` rates, gap defaults per class | "go_to unreliable" is documented with zero data behind it | A JSONL plus one sentence with rates and gaps | Idea | — |
| **NEXT-09** | Docs sync: `llm/README.md` predates `reverse`; param table misses `..._wall_default_distance` / `..._before_turn`; drift register renumber | the pointer tables must stay honest | README matches code and `memory.md` | Idea | — |
| **NEXT-10** | Hardware (parked until car time): D1 `wall_turn_then_straight`, D3 left/right physical sense, `reverse` on the car, retune the 3 SYNTHETIC knobs (`open_guard_max_distance`, `timeout_factor`, `timeout_floor`) | Closes D1/D3 and turns the timeout formula from synthetic to measured | Run logs cited in `planner_log.md`; params updated with the measured basis | Parked | — |


---

## 2. Open decisions

| # | Decision | Options | Leaning | Blocks |
|---|---|---|---|---|
| D-A | One sweep file or one per go_to mode? | single file (sample mixes both) vs `--no-go-to` variant with its own file | two files, named after the prompt sha. **Evidence 2026-11-18:** the single file carried all 20 commands with `go_to` on (3 of the 12 accepts are `go_to`), so the positive arm needs one file only; a `--no-go-to` twin is for the refusal arm alone | NEXT-02, NEXT-08 |
| D-B | Where do captures live? | `llm/analytics/<date>-<prompt_sha7>/` committed vs `~/llm_runs/` untracked | **decided 2026-11-12, reversed 2026-11-28:** in-package `llm/analytics_runs/<label>/`, **tracked** — the package `.gitignore` now ignores only `analytics_runs/_server/` (PID, `current_model`, rotating `llama-server.log`: machine state, not evidence). A run is evidence, and evidence kept on one machine is evidence that will be lost; the folder already carries the input (`commands.txt`, D-F) and now the prompt (`system_prompt.txt`), so the tree alone is enough to replay and re-derive. Cost accepted: ~6 MB of logs in `git`, and `replayed.json` counts as an artefact beside the capture, not a new row (benchmarks.md §3) | — |
| D-C | Retry behaviour: measure or assume? | `--exec` (node's real retries) vs `--exec-file` (1 generation) for the standing benchmark | `--exec` for the benchmark, `--exec-file` for prompt iteration | NEXT-02 |
| D-D | Track `memory-bank/` and `changelog.md` in git? | commit them vs `.gitignore` | commit — they are working state, and losing them costs more than the diff noise | NEXT-01 |
| D-E | GPU sampling dependency | parse `nvidia-smi` CSV vs use NVML via `pynvml` vs stay KV+RSS only | `nvidia-smi` CSV behind `--gpu`, no new import | NEXT-06 |
| D-F | Does a run folder keep its own input? | hand-copied by the operator vs written by the tool beside `--events` vs behind a `--keep-input` flag | **decided 2026-11-18:** written by the tool, always, no flag — `.clinerules` already requires the input beside its capture, and the step somebody must remember is the step that goes missing. Byte-identical for `--exec-file`, so the copy is re-runnable as-is | — |
| D-G | Who owns the run-folder ritual — the operator or a script? | keep `instrument.md` §2 as prose (18-flag command lines) vs a wrapper that owns env + folder + label + preflight vs changing `llm_analytics`' own defaults | **decided 2026-11-19:** a wrapper, `scripts/analytics.sh`, and no change to the tool. Its 19-flag parser and 91 tests stay the contract; the wrapper passes only documented flags, always passes `--out`/`--events` into a folder it made, and turns `--label` into `YYYY-MM-DD-<label>` (`-2`, `-3` on a same-day rerun) so the append-only rule is enforced instead of remembered. It also owns `up/status/down` because `stack_params.yaml`'s `llama_server_path` default is the Jetson's and every session was retyping the two overrides | — |
| D-H | Where does the "correct answer" live? | a per-run `NOTES.md` (what 2026-11-18 did) vs a key beside the corpus vs inside `benchmarks.md` | **decided 2026-12-11:** `analytics_runs/answer_key/key_<commands_sha256[:12]>.json`, owned by the **corpus**, never by a run folder — a key attached to one run cannot grade the next model's run of the same commands. `scripts/score_capture.py` finds it by sha and refuses to grade across corpora | question 3 |
| D-I | What counts as "correct"? | one strict verdict vs two | **decided 2026-12-11:** two — `exact` (same thresh everywhere, same `unsupported`) and `manoeuvre` (same modes/order/dir/target/guard, `thresh` only where the key states one). `manoeuvre` is the headline, because the translator fills wall thresholds from config and a strict-only score would punish a correct answer | question 3 |
| D-J | Whose fault is a wrong plan? | one number vs a blame axis | **decided 2026-12-11:** `model` vs `system`. Without it BUG-02 — the prompt promises a `front_object` default of 1.0 that no layer implements — is absorbed into the model's accuracy and the defect stops being visible | BUG-02 |
| D-K | Where do interpretation rulings live? | in the key JSON only vs in `planner.md` | **decided 2026-12-11:** canonical in **§3 below** (the rulings register, R1–R8), mirrored machine-readably in `answer_key/README.md` and the key's own `rulings` array, and referenced per command by each entry's `why`. Append-only like this log: a ruling is never edited, a superseding one is added | — |


---

## 3. Bugs & rulings

§1 is the roadmap — NEXT-01…NEXT-10, ordered by what unblocks what. **This** section is
the defect register: one row per **defect**, with the evidence that proves it. Rows are
never deleted. A fixed bug keeps its row and gains the fix sha, because knowing that
something was once real is worth more than a tidy table.

| ID | Symptom | Status |
|---|---|---|
| **BUG-01** | A `straight` phase with no `guard` reaches the schema; the model can also invent an extra phase when the stop condition trails its clause | Open — documented 2026-11-13, fix **not** implemented |
| **BUG-02** | A `straight` phase with `guard` `front_object` and no `thresh` is rejected, although the prompt documents a default of 1.0 for it; no defaulter, no param, no schema allowance exists | Open — documented 2026-11-18, fix **not** implemented |

### BUG-01 — `{"mode": "straight"}` with no `guard` (the generic `oneOf` rejection)

**Observed** in NEXT-02 — `analytics_runs/NEXT-02-first-capture/` (`events.jsonl`,
`replayed.md`), **2 of 5** first attempts. The field is `thought.raw_output`:

| Command | Raw model output | Verdict |
|---|---|---|
| `vai dritto e gira a sinistra alla parete` | `[{"mode":"straight"},{"mode":"turn","dir":"left"},{"mode":"straight","guard":"wall"}]` | `IntentSchemaError` |
| `gira a sinistra, vai dritto, poi gira di nuovo a sinistra` | `[{"mode":"turn","dir":"left"},{"mode":"straight"},{"mode":"turn","dir":"left"}]` | `IntentSchemaError` |

Both airlocks read identically, and uselessly:

```
intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas
```

**Trigger — human grammar.** Italian puts the stopping condition in a *trailing*
prepositional phrase ("… e gira a sinistra **alla parete**"). The model decodes the first
clause as a finished object, emits `}` after `"mode":"straight"`, and only then reads the
tail of the sentence. Decoding is autoregressive and left to right: the guard belonging
to "alla parete" did not exist yet when that object was closed, so it could not be put
inside it.

In the first row it is worse than a missing key. Re-parsing "gira a sinistra alla parete"
as *turn left, then drive to the wall*, the model emitted **three** phases for a
two-clause command — the guard got attached to an invented third motion. The operator
asked for two things and got a plan with three; the extra `straight` is a hallucinated
move, not a formatting slip.

**Why nothing rescues it.** `translate()` (`plan_translate.py` l.1014-1023) repairs
*before* validating:

```python
intent, defaulted_walls = _default_wall_thresh(intent, cfg)   # l.1014
jsonschema.validate(intent, load_intent_schema())             # l.1017
...
_check_ranges(plan)                                           # l.1023
```

and `_default_wall_thresh()` (l.951-981) is gated on the guard **already being present**:
`phase.get('mode') == 'straight' and phase.get('guard') == 'wall' and 'thresh' not in
phase`. It supplies a missing **thresh**, never a missing **guard**. A bare
`{"mode":"straight"}` therefore gets no default, matches none of the four `oneOf` branches
(`intent_v1.json` l.19-43: `additionalProperties: false`, `required: [mode, guard,
thresh]`), and aborts **before** `_check_ranges()` can say anything — which is why the
message is jsonschema's generic sentence naming the whole instance instead of "phase 0
has no guard".

**Proof the cause is the guard, not the thresh.** In the same capture
`vai dritto, al muro gira a destra e avanza 2 metri` produced
`{"mode":"straight","guard":"wall"}` **with no `thresh`** and was **accepted**: the
defaulter filled `wall_default_distance_before_turn = 3.0` because the next phase is a
turn (l.434-447). Omitting `thresh` is legal by design. Omitting `guard` is fatal.

**Why the request grammar cannot prevent it.** Both callers send llama-server an
**envelope-only** `json_schema` — `plan: {array of {type: object}}`, `unsupported: {array
of string}` (`llm_planner_node.py` l.347-365, copied verbatim by
`llm_analytics.INTENT_REQUEST_SCHEMA`). Any object is grammar-legal, so the server happily
closes the brace and stops, exactly as its own comment advertises; the per-branch
`required` / `additionalProperties: false` / `oneOf` structure is not expressible in this
build's JSON→grammar path. Guard presence is therefore a **prompt-compliance** property,
and the prompt states it only by example (the response template and the `vai dritto`
rule) — never as a rule that omission is a rejection.

**Mitigating fact — do not quote 2/5 as a mission-failure rate.** `--exec-file` judges one
generation per line (`airlock_verdict()`, `llm_analytics.py` l.404-430). The node retries:
`_plan_v2` catches `IntentSchemaError` / `IntentRangeError` and re-prompts **with the
message as feedback** (`llm_planner_node.py` l.1263-1272, `MAX_INTENT_RETRIES`). So this
is a 40 % *first-attempt* rejection rate. The hole is that the retry is fed the
uninformative `oneOf` sentence, which never mentions the guard, so the plan is re-rolled
rather than corrected.

**Proposed fix — NOT implemented** (deliberately, so the failure rate stays measurable
against this baseline):

- **A′ — reject explicitly, in Python, before the schema.** Walk `plan` and raise a
  specific `IntentSchemaError` such as `plan[0]: straight phase is missing guard
  (wall|front_object|distance)` whenever `mode == "straight"` and `guard` is absent.
  Validation stays strict, no intent is loosened, the 2/5 rate stays comparable — but the
  node's retry finally receives actionable text and the markdown table becomes readable.
  Verifiable offline: `--replay` reuses the recorded generations, so the new message can
  be diffed against `replayed.md` without a server.
- **B — harden the prompt.** One explicit rule ("ogni fase `straight` DEVE portare
  `guard`; una `straight` senza `guard` viene rifiutata") plus a **negative** example
  showing `{"mode":"straight"}` as wrong. This attacks the 40 % at the source, but it
  changes the prompt sha, so it needs a **fresh live capture** — `--replay` cannot
  validate it, since it replays generations the old prompt produced.
- Considered and **rejected**: defaulting `guard: "wall"` inside `_default_wall_thresh()`.
  It would make both rows pass, but it silently blesses non-compliance and destroys the
  only signal that measures prompt quality.
- **Done when:** `--replay` shows the specific message on both rows (5/5 JSON unchanged,
  airlock still 2 accepted / 3 rejected for A′); a fresh live capture shows the rate after
  B; and one `--exec` run reports how many retries recover.

**Noted while diagnosing, not filed separately:** `llm_planner_node.py` l.33 still claims
"NESSUN vincolo grammar/json_schema" although l.347 sends one (belongs to NEXT-09); the
last prompt examples in `planner_system_prompt.v2.it.txt` omit the `risposta:` label that
the other examples use.



---

### BUG-02 — `front_object` without `thresh`: the prompt documents a default that does not exist

**Observed** 2026-11-18 in `analytics_runs/2026-11-18-20_first_attempt/`, **2 of 20**
commands. Field: `thought.raw_output`.

| Command | Raw model output | Verdict |
|---|---|---|
| `Vai dritto ma fermati prima dell'ostacolo, poi gira a sinistra.` | `[{"mode":"straight","guard":"front_object"},{"mode":"turn","dir":"left"}]` | `IntentSchemaError` |
| `Vai dritto, oltrepassa la scatola e fermati al muro.` | `[{"mode":"straight","guard":"distance"},{"mode":"go_to","target":"box"},{"mode":"turn","dir":"right"},{"mode":"straight","guard":"wall"}]` | `IntentSchemaError` |

Both report the same generic jsonschema sentence, naming the phase but not the key:

```
intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas
```

**This one is a contradiction in the repo, not a model slip.** The Italian prompt tells
the model that omitting `thresh` on `front_object` is legal *and* what the number will be:

- l.30 — `- guard "front_object": 0.5 - 5.0    default 1.0`
- l.38-39 — *"Se una distanza non e' detta: con guard "wall" ometti thresh (la sceglie il
  sistema), con "front_object" usa il default."*

Three places would have to make that true, and none does:

| Layer | What it says | Consequence |
|---|---|---|
| `intent_v1.json` | `thresh` is in `required` on every `front_object` branch | omission is a validation error |
| `plan_translate.py` l.951-981 `_default_wall_thresh()` | gated on `phase.get('guard') == 'wall'` | `front_object` is never filled |
| `TranslatorConfig` l.595-596 | has `wall_default_distance` (0.5) and `wall_default_distance_before_turn` (3.0) **only** | there is no `front_object` number to fill in; `grep -rn front_object src/f1tenth_params/` is empty |

So a model that follows the prompt exactly is rejected, and the retry feedback it gets
back repeats the instruction that just failed — NEXT-02's `_plan_v2` loop cannot converge
on this command. Unlike BUG-01 there is no grammar excuse: the guard *was* emitted
correctly, the sentence was understood correctly (`front_object` is the right guard for
"fermati prima dell'ostacolo", l.49), and only the documented default is missing.

**`distance` is a different case, not part of this bug.** Prompt l.31 gives it
`nessun default` and l.39-40 calls a distance-less `distance` guard *ambiguous*, so the
second row's first phase should have been refused as ambiguous; the model invented
phases instead (a BUG-01-shaped failure on a different key). Keep the two apart when
fixing: `front_object` must gain a default, `distance` must keep failing.

**Proposed fix A′ (deliberately not implemented, same discipline as BUG-01):** in
`translate()` before `jsonschema.validate()`, fill
`thresh = front_object_default_thresh` when `mode == "straight" and guard == "front_object"
and "thresh" not in phase` — a **new** `TranslatorConfig` field sourced from
`stack_params.yaml` like `wall_default_distance`, defaulting to 1.0 so the prompt's own
number becomes true. Record `distance_source: default` the way the wall path already
does (l.1044-1046), so the report distinguishes a spoken distance from a filled one.
Do **not** relax the schema. Re-running this exact sweep then gives a before/after pair:
commands 5 and 8 flip to `Accepted`, command 6 must **not** change.

---

### Rulings register (R1–R8) — what counts as a correct answer

Written 2026-12-11, when the answer key was built. These are **not** bugs: they are
the decisions that define "correct" where the prompt, the schema, or the corpus's own
comments disagree with each other. Governed by **D-K**: append-only — a ruling is never
edited, a superseding one is added and says so. Machine-readable copies live in
`answer_key/README.md` and in each key file's `rulings` array; **this register wins** if
they disagree.

| ID | Scope | Ruling |
|---|---|---|
| **R1** | examples vs rules | where a worked example contradicts a stated rule, the **rule wins**; the example is recorded as a defect. The rules are what generalise; the examples were written quickly |
| **R2** | `front_object` default | the expected plan carries `thresh: 1.0`, the value the prompt promises. A model that omits it is scored `system` blame, not `model` — the defect is BUG-02, not the model |
| **R3** | key ownership | a key belongs to the **corpus** (`commands_sha256`), never to a run folder; it must grade every model and every phase on the same commands |
| **R4** | tolerance | two verdicts: `exact` and `manoeuvre`; `manoeuvre` is the headline, because the translator fills wall thresholds from config |
| **R5** | inherited fixtures | `test/golden/` and `test/test_intent_evals_live.py` are read-only (inherited, not first-party) and are **never imported** by the scorer; a stale fixture would become a fake accuracy number |
| **R6** | overspecified commands | a clause with two stop conditions ("avanza 2 metri e fermati alla parete") is read as **two phases, in order**. A phase has exactly one guard, so "whichever comes first" is not expressible. When the two coincide the decomposition is redundant, not wrong — the operator overspecified. Key entry #14 is flagged `interpretive: true` so the eval counts it separately |
| **R7** | corpus tier headings | the tier comments are **expectations, not rules**; the rules win (same principle as R1). Consequence measured 2026-12-11: of the 8 "expected refusals", 2 are not refusals — #44 `semaforo` is `go_to traffic light` (`traffic light` is one of the 80 classes) and #48 `clacson` is a partial plan — so **6** remain |
| **R8** | non-class destination | if the unnameable thing **is the destination** ("vai dritto fino alla finestra e fermati") the whole command is **refused**; if it appears in a **later clause**, keep the executable part and drop the rest of that clause ("…poi suona il clacson e gira a sinistra" → drive to the wall; the turn goes with the horn). The dropped turn is a deliberate operator ruling, not an oversight |

**What R7 corrected in the record.** `benchmarks.md` §4.1.1 listed #35/#43/#44 as
*correct* refusals of "sedia", "finestra", "semaforo". #44 is wrong — refusing a
`traffic light` is a **false refusal**, and a model that went there would have been
scored wrong by a key built from the corpus's own heading. The correction entry is
`benchmarks.md` §5, 2026-12-11.


---

## 4. Pointers — where the facts actually live

| Need | File |
|---|---|
| How to run the tool, its modes, the metric cheat sheet, the capability table | `instrument.md` (§1, §2, §3) |
| The pipeline itself: chain, gates, vocabulary, the three questions | `pipeline.md` |
| Which meta-file holds what, and when each is written | `structure.md` |
| **The log** — every session entry, append-only | `planner_log.md` |
| The tool's own help | `ros2 run llm llm_analytics --help` (19 flags, defaults straight from `argparse`) |
| **Re-grade a capture against the answer key** (question 3: was it the right plan?) | `python3 scripts/score_capture.py <capture-dir>` — offline, no server, no ROS; writes `eval.json` / `eval.md` beside the capture. `--help` lists the flags |
| Narrative: four-source rule, D1–D4, analytics walkthrough, end-to-end trial runbook | `src/f1tenth_intelligence/llm/README.md` |
| **Authoritative** topology, parameter routing, hardcoded values, drift register | `src/f1tenth_intelligence/llm/memory.md` |
| Prompts and which one pairs with which `go_to` setting | `llm/prompts/planner_system_prompt.v2{,no_go_to}.it.txt`, loader in `plan_translate.intent_prompt_filename()` |
| The intent contract the model must satisfy | `llm/schemas/intent_v1.json` |
| Model list and GGUF path | `llm/config/models.yaml` |
| Node parameters and their defaults | `llm/config/llm_planner_params.yaml`, `src/f1tenth_params/config/stack_params.yaml` |
| Build/test wrapper (bare `colcon` is broken here) | `scripts/colcon_build.sh` |
| Example sweep input | `llm/test/commands.sample.txt` |
| **Experimental runs**: every thesis capture, its model/settings key and its result | `benchmarks.md` (evidence; these files keep the plan and the instrument) |
| Workspace router for agent context | `memory-bank/01-index.md` |

**Maintenance contract.** §1 is re-ordered as work moves; §2 shrinks as decisions land;
§3 only ever grows (a bug or a ruling is never deleted); the log is `planner_log.md` — append
there, never rewrite. When a fact changes, fix the section *and* log why.

---
