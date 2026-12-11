# 03 — Decisions & Rulings (pointer index)

One line per decision. **The text lives elsewhere** — this file only routes, so it
cannot drift the way a copy does. If a pointer and its target ever disagree, the
target wins.

Canonical homes:

- **`D-*`** — process and methodology, about the instrument → `llm_analytics/planner.md` §2
- **`R-*`** — what counts as a *correct answer* → `llm_analytics/planner.md` §3, rulings register
- architecture, stable → `02-architecture.md`
- the LLM pipeline itself → `llm_analytics/pipeline.md`
- the capability ledger (what the tool can and cannot do) → `llm_analytics/instrument.md` §3

## Decisions

| ID | Decision | Where |
|---|---|---|
| D-A | one sweep file, not one per go_to mode | `llm_analytics/planner.md` §2 |
| D-B | captures are tracked; only `analytics_runs/_server/` is ignored | `llm_analytics/planner.md` §2 |
| D-C | `--exec` for the benchmark, `--exec-file` for prompt iteration | `llm_analytics/planner.md` §2 |
| D-D | memory-bank and changelog are tracked | `llm_analytics/planner.md` §2 |
| D-E | GPU sampling via `nvidia-smi` CSV behind a flag | `llm_analytics/planner.md` §2 |
| D-F | a run folder writes its own `commands.txt` | `llm_analytics/planner.md` §2 |
| D-G | `scripts/analytics.sh` owns the ritual; the tool is untouched | `llm_analytics/planner.md` §2 |
| D-H | the answer key belongs to the corpus (`commands_sha256`), not to a run | `llm_analytics/planner.md` §2 |
| D-I | two verdicts, `exact` and `manoeuvre`; `manoeuvre` is the headline | `llm_analytics/planner.md` §2 |
| D-J | blame axis: `model` vs `system` | `llm_analytics/planner.md` §2 |
| D-K | rulings are canonical in `llm_analytics/planner.md` §3 and mirrored in the key; append-only | `llm_analytics/planner.md` §2 |

## Rulings — what "correct" means

| ID | Ruling | Where |
|---|---|---|
| R1 | where an example contradicts a rule, the rule wins | `llm_analytics/planner.md` §3 |
| R2 | `front_object` 1.0 is the promised default; omitting it blames the system (BUG-02) | `llm_analytics/planner.md` §3 |
| R3 | a key belongs to the corpus | `llm_analytics/planner.md` §3 |
| R4 | two verdicts, exact and manoeuvre | `llm_analytics/planner.md` §3 |
| R5 | inherited fixtures under `test/` are read-only and never imported | `llm_analytics/planner.md` §3 |
| R6 | an overspecified clause is two phases; #14 is `interpretive` | `llm_analytics/planner.md` §3 |
| R7 | the corpus's tier headings are expectations, not rules | `llm_analytics/planner.md` §3 |
| R8 | non-class destination → whole command refused; non-class later clause → keep the executable part | `llm_analytics/planner.md` §3 |
