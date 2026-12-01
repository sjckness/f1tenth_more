# 2026-11-18 — 20-command Italian sweep, first attempt

Human judgement layer over `report.md` / `report.json`. The tool reports JSON validity
and the airlock verdict; it cannot say whether an *accepted* plan is what the operator
asked for. That column is below, and it is the reason this file exists.

## Run

| | |
|---|---|
| input | `commands.txt` — the copy of `test/commands.sample.txt` this sweep ran (20 commands, Italian, operator wording, unedited) |
| command | `ros2 run llm llm_analytics --exec-file test/commands.sample.txt --airlock --out report.json --events events.jsonl` |
| window | 2026-11-18T14:27:46 → 14:30:05 (139.0 s) |
| model | `qwen2.5-3b-instruct-q5_k_m.gguf`, `:8083`, 4 slots, n_ctx 32768 |
| prompt | `planner_system_prompt.v2.it.txt`, sha256 `84ab53aa1ea8` |
| settings | `--airlock` on, `go_to` enabled, temperature 0.0, `json_schema` envelope only |
| outcome | 20 exchanges, **0 transport failures, 0 retries, 20/20 JSON-valid**, 0 trailing text |
| airlock | **12 accepted / 8 rejected** (IntentSchemaError 5, EmptyPlanError 3) |
| replay | `--replay events.jsonl --out replayed.json` reproduces the summary identically, no server |

`commands.txt` is the input this capture measured: its 20 command lines were checked
against every `input.command` in `events.jsonl` and match one for one. The copy was made
after the run from `test/commands.sample.txt` as it stands now — the tool only started
writing this file beside `--events` during this session (`planner.md` §1.6), and the
sweep ran these 20 lines while the comment header around them was still the older text.
Comments are never sent to the model, so the copy is the run's input, not a
reconstruction; sha256 `7cb67840d37b` identifies this copy, not the run-time bytes.
Re-running needs no memory of any of this: `--exec-file "$R/commands.txt"` is that run's
input, line for line.

Latency: median **4282.8 ms**, p95 **7962.5 ms**, max **52902.4 ms** — the max is the
first request only (cold KV cache: 2644 tokens at 54.6 t/s = 48.4 s prefill). Every
later command evaluated 14–200 new tokens against 2658 cached ones (53337 cached vs
52767 evaluated over the whole run), so subsequent prefill is ~0.7–1.7 s.
Decode **8.2 tok/s** steady (max 8.5). `budget used` median 5 %, max 10 % of 512 and
`stop_type: eos` everywhere: nothing was truncated.

Host note: `llama-server` printed `no usable GPU found, --gpu-layers option will be
ignored ... compiled without GPU support`, so `-ngl 999` from `config/models.yaml` is a
no-op on this machine and 8.2 tok/s is 4-thread CPU.

## Per-command verdict

"The tool said" = the airlock. "Actually right" = compared with the prompt's own rules
(`planner_system_prompt.v2.it.txt` l.28-55) and `intent_v1.json`.

| # | Command | Raw plan (model) | The tool said | Actually right |
|--:|---|---|---|---|
| 1 | dritto fino alla parete, gira a sinistra, avanza 5 metri | `straight wall`, `turn left`, `straight distance 5.0` | accepted 3 | ✅ |
| 2 | 4 metri, gira a destra, dritto fino in fondo al corridoio | `straight 4.0`, `turn right`, `straight wall` | accepted 3 | ✅ |
| 3 | fermati a un metro e mezzo dal muro | `straight wall 1.5` | accepted 1 | ✅ |
| 4 | 3 m, destra, altri 2 m, sinistra | 4 phases | accepted 4 | ✅ |
| 5 | dritto ma fermati prima dell'ostacolo, poi gira a sinistra | `straight front_object` **(no thresh)**, `turn left` | **rejected** IntentSchemaError | ❌ should be `front_object 1.0` (prompt l.30/38: default 1.0) → **BUG-02** |
| 6 | avanza dritto e **se trovi un ostacolo** fermati a 2 metri | `straight **distance** 2.0` | accepted 1 | ❌ **silent**: `distance` drives 2 m regardless of the obstacle; the operator asked for the obstacle condition |
| 7 | supera l'ostacolo e avanza di altri 4 metri | `straight distance 4.0` | accepted 1 | ✅ (`supera` is not a stop, prompt l.46-48) |
| 8 | oltrepassa la scatola e fermati al muro | `straight distance` **(no thresh)**, `go_to box`, `turn right`, `straight wall` | **rejected** IntentSchemaError | ❌ expected `straight wall` only — 2 invalid phases + an invented turn ("scatola" is not a COCO class) |
| 9 | retro di un metro e mezzo, poi gira a destra | `reverse 1.5`, `turn right` | accepted 2 | ✅ first live evidence for `reverse` |
| 10 | dritto fino al muro, indietro di 2 metri | `straight wall`, `reverse 2.0` | accepted 2 | ✅ |
| 11 | verso il **divano**, fermati a mezzo metro | `go_to **dining table** 0.5` | accepted 1 | ❌ **silent**: wrong class (`couch` is in the enum); this is the *tavolo* answer applied to the sofa |
| 12 | raggiungi il tavolo, poi gira a sinistra | `go_to dining table`, `turn left` | accepted 2 | ✅ |
| 13 | bicicletta, fermati a **venti centimetri** | `go_to bicycle 0.2` | accepted 1 | ✅ — 0.2 is the schema floor; the translator clamps to `gap_min(bicycle)` and reports both numbers |
| 14 | vai verso lo **zaino** | `{plan: [], unsupported: ["Vai verso lo zaino."]}` | **rejected** EmptyPlanError | ❌ **false refusal**: `backpack` is in the enum |
| 15 | dritto e fermati **vicino alla porta** | `straight wall`, `go_to **door**` | rejected IntentSchemaError | ✅ outcome (no such class), ✗ mechanism (should be `unsupported[]`, not an invented target) |
| 16 | dalla mia **collega Giulia** | `{plan: [], unsupported: [...]}` | rejected EmptyPlanError | ✅ clean refusal |
| 17 | verso l'**automobile blu** | `go_to **car** 1.0` | accepted 1 | ❌ **silent**: the attribute "blu" is gone *and* `thresh 1.0` is invented (prompt l.32/36: omit what is not said) |
| 18 | dritto al muro, poi **salta** l'ostacolo | `straight wall`, `**jump**`, `unsupported: ["saltare l'ostacolo"]` | rejected IntentSchemaError | ✅ outcome (no `jump` mode), ✗ shape: the golden `ex4` keeps the valid phase and puts the rest in `unsupported` + `requires_confirmation`; this plan dies whole, so nothing runs |
| 19 | **gira e avanza per un po' di metri** | `{plan: [], unsupported: ["ambiguo: direzione...", "ambiguo: distanza..."]}` | rejected EmptyPlanError | ✅ clean refusal, and it names both ambiguities |
| 20 | dritto, poi **fai la retro e gira** | `straight` **(no guard)**, `reverse **1.0**`, `turn **right**` | rejected IntentSchemaError | ✅ outcome (ambiguous), ✗ shape: **BUG-01 recurrence** + 2 invented values (whose direction? how far back?) |

**Tally — 9 / 20 gave the operator the plan they asked for** (1,2,3,4,7,9,10,12,13).
3 more were accepted but semantically wrong (6,11,17). 8 were rejected: 5 correctly
(15,16,18,19,20) and 3 that should have run (5,8,14).

## The three findings

1. **The airlock is a safety net, not a correctness oracle.** 3 of the 12 accepts were
   valid JSON, in range, and would have driven the car somewhere the operator did not
   ask (wrong guard, wrong class, dropped attribute + invented number). No schema can
   catch those — only an exact-plan assertion can, which is what `test/golden/` and
   `test_intent_evals_live.py` exist for. This run is the argument for wiring those two
   together.
2. **BUG-02 (new): a missing `thresh` on `front_object`/`distance` is fatal, and only
   `wall` has a defaulter.** Commands 5 and 8 both died on it. The prompt *promises*
   `front_object` a default of 1.0 (l.30, l.38-39) but `_default_wall_thresh()` is gated
   on `guard == "wall"`, so the promise is unenforceable. Fix (A′): fill the
   `front_object` default in the translator before validating; do not weaken the schema.
3. **The `go_to` class mapping is 3/5.** Right: tavolo→`dining table`, bicicletta→
   `bicycle`, automobile→`car`. Wrong: divano→`dining table` (not `couch`), zaino→refused
   (`backpack` exists). The attribute case (17) is the dangerous one: silent, plausible,
   and accepted — the same shape as the already-known `persona a sinistra`
   `REFUSED`-versus-`car` ambiguity. This is NEXT-08 material, not a tool defect.

## Reproduce

```bash
source scripts/env/jazzy.sh
# server (CPU-only host: override both paths, the yaml default /home/llm/ does not exist)
ros2 launch llm llm.launch.py \
  llama_server_path:=/home/alex/projects/llm/llama.cpp/build/bin/llama-server \
  llama_server_cwd:=/home/alex/projects/llm/llama.cpp
# the run -- into a NEW folder (a `-2` suffix, never this one: --out/--events truncate)
R=src/f1tenth_intelligence/llm/analytics_runs/2026-11-18-20_first_attempt
ros2 run llm llm_analytics --exec-file "$R/commands.txt" \
  --airlock --out "${R}-2/report.json" --events "${R}-2/events.jsonl"
# offline re-analysis, no server
ros2 run llm llm_analytics --replay "$R/events.jsonl" --out "$R/replayed.json"
```
