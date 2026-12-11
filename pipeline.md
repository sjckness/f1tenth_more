# pipeline.md — how a command becomes a mission

What the system *does*. The rules themselves live in `prompts/`, `schemas/` and
`plan_translate.py`; the authoritative facts (topology, parameters, hardcoded
values, drift register) in `llm/memory.md`; the narrative in `llm/README.md`.
This file is the map of the flow, so a report makes sense without re-reading the
code.

## 1. The chain

```
operatore (IT)
  -> prompt = system_prompt + '\ncomando: "<cmd>"\nrisposta:'
  -> POST /completion   n_predict 512, temperature 0.0, envelope-only json_schema
  -> llama-server :8083         (or :8084 llm_analytics when measuring)
  -> raw_decode()               first JSON value only; trailing text logged, dropped
  -> INTENT {plan:[...], unsupported:[...]}
  -> translate()                GATE 1, the airlock
  -> MISSION 3.0 (5.0 when the plan has a go_to)
  -> missions/llm_generated/<id>.json    id = llm_<sha1(canonical intent)[:12]>
  -> /mission/abort_mission -> /mission/load_mission -> /mission/start_mission
```

Two laws, and everything else follows from them:

- the LLM authors **intent only** — never speed, timeouts, turn magnitude, ids;
- the translator **invents nothing** — every emitted field is `INTENT`, `CONFIG`,
  `DERIVED` or `CONST`, and a value with no source is not emitted at all.

## 2. Two gates, two documents

| Gate | Checks | Failure |
|---|---|---|
| `translate()` on the **intent** | `intent_v1.json` + `GUARD_THRESH_RANGE` | `IntentSchemaError`, `IntentRangeError` |
| `parse_mission()` on the **mission** | the real loader in `f1tenth_behavior` | `TranslatorOutputError` = *our* bug |

`translate()` is called from two places, which is why it looks like two gates:

- **the node** (`_plan_v2`) — retries up to `MAX_INTENT_RETRIES` (2) extra
  attempts, feeding the validator's error text back to the model;
- **`llm_analytics --airlock`** — the same call, no retries, so a sweep without a
  node still gets a verdict.

`EmptyPlanError` is **never** retried: an empty plan is the correct answer to an
ambiguous or impossible command.

## 3. What translate() does, in order

1. `_default_wall_thresh()` — fills `thresh` for `guard=wall` only (0.5, or 3.0
   when the next phase is a turn). **Only wall.**
2. `jsonschema.validate(intent, intent_v1.json)` -> `IntentSchemaError`
3. `_check_ranges(plan)` -> `IntentRangeError`
4. `if not plan` -> `EmptyPlanError`
5. build moves, recording provenance for every field
6. `_validate_output()` -> calls `parse_mission()` -> `TranslatorOutputError`

## 4. The vocabulary

| Name | Meaning | Whose fault |
|---|---|---|
| `accepted: N moves` | schema + ranges ok, mission built | — |
| `IntentSchemaError` | wrong shape (e.g. `straight` with no `guard`) | usually the model |
| `IntentRangeError` | a `thresh` outside its per-guard range | usually the model |
| `EmptyPlanError` -> **`refused`** | no executable phase | **nobody — correct** |
| `JSONDecodeError` | no JSON value in the output | the model |
| `TranslatorOutputError` -> `translator_error` | mission rejected by the loader | **us** |
| `llm_error` | generation or transport failed | server |

The same event has three spellings: the node's `status`, the airlock's string,
and the `benchmarks.md` columns (`Acc / Refused / SchemaErr`). They are one
thing, named at three layers.

The node's `RESULT {json}` is one stdout line per command, with
`status ∈ ok | llm_error | translator_error | refused | node_error`. `refused` is
`EmptyPlanError` — the *correct* answer to an ambiguous or impossible command, and
never retried; `translator_error` is ours, never the operator's.

## 5. The three questions

1. **Is it JSON?** — `raw_decode`. Today: 100%.
2. **Did the contract pass?** — the airlock. Today: 43/50.
3. **Is it the right plan?** — **nothing measures this.** That is what
   `answer_key/` exists for.

Passing 2 does not imply passing 3: 3 of 12 accepted plans were silently wrong.
Failing 2 does not imply the model was wrong: that is BUG-02.

Question 3 is answered offline by `scripts/score_capture.py <capture>`, which grades a
capture against `analytics_runs/answer_key/` and writes `eval.json` / `eval.md` beside it
(no server, no ROS). The key sha256 recorded in `eval.json` is the comparability key: the
same capture can be re-graded by a later key, and the eval names which one did it.

## 6. Where each rule lives

| Rule | File |
|---|---|
| Behavioural: phases, guards, named objects, refusals, ambiguity | `prompts/planner_system_prompt.v2.it.txt` (+ `.no_go_to`) |
| Structural: legal shapes, required keys, class enum | `schemas/intent_v1.json` |
| Numeric: per-guard ranges | `plan_translate.py` -> `GUARD_THRESH_RANGE` |
| Defaults: wall 0.5 / 3.0, timeouts, gaps | `f1tenth_params/config/stack_params.yaml` |
| Worked examples: command -> intent -> mission | `test/golden/` (inherited, read only) |

## 7. Reading a report

| Intent | Mission |
|---|---|
| `guard "wall"` | `front_clearance`, reads `/perception/front_distance` (object-blind) |
| `guard "front_object"` | `obstacle_distance_below`, `forward_only: true` |
| `guard "distance"` | `distance_reached` |
| `go_to` | `go_to_object`, mission schema 5.0 |

A `wall` guard is **not** the same topic as `/perception/front_clearance` — it
reads `front_distance`. Confusing the two misreads every report.

## 8. Known contradictions and limits (ruling: the rules beat the examples)

| Contradiction | Consequence |
|---|---|
| The general rule says omit `thresh` on a `wall` guard when no distance is said; the example *"vai avanti, arrivato al muro fai la reto"* emits `thresh: 2.0` with no distance said | the example teaches the opposite of the rule |
| The prompt promises `front_object` a default of 1.0; no defaulter exists | **BUG-02** — a correct answer is rejected |
| The prompt says omit `thresh` for `wall`; the schema requires it | works only via the wall-only repair; the same "omit it" instruction is the documented trigger for **BUG-01** (a `straight` with no `guard` at all) |
| `reverse` has no stated range; the schema caps it at 5.0 | an undocumented limit |

**Overspecification (ruling R6, `answer_key/README.md`).** A clause can carry
two stop conditions — *"avanza 2 metri e fermati alla parete"* — and the intent
vocabulary has no way to say "whichever comes first": a phase carries exactly
one guard. The key therefore reads it as two phases, in order. When the two
conditions coincide (the wall is already 2 m away) the second phase is
redundant, but the behaviour is the same — the operator overspecified, the
system did not fail. This is not a bug, but it is a limit of the vocabulary
worth stating in the thesis: the translator cannot distinguish *"and"* from
*"or"* between two stopping conditions.

The answer key is built from the **rules**, not from the examples.

## 9. Not measured

Retries (needs a node, not `--exec-file`); KV occupancy (`/metrics` returns
501); GPU load; the `--no-go-to` arm; and question 3 above.
