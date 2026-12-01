# Sequential comparison: qwen25_3b_instruct vs llama32_3b_instruct

One command file, two models, one llama-server at a time: the second
starts only after the first is down and its RAM is released. Both
captures come from `llm_analytics`; this page only reduces them.

## Metadata

- generated: 2026-11-25T14:07:29Z
- comparison: `2026-11-25-smoke-two-model-3` (this folder holds both captures and this file)
- model A: `qwen25_3b_instruct` - 2 exchanges, 2 completions, tool exit 0
  - capture `qwen25_3b_instruct`: report.json, report.md, events.jsonl, commands.txt, llama-server.log
- model B: `llama32_3b_instruct` - 2 exchanges, 2 completions, tool exit 0
  - capture `llama32_3b_instruct`: report.json, report.md, events.jsonl, commands.txt, llama-server.log
- settings: airlock on, go_to enabled

## Checks

Same command file, same prompt and byte-identical request bodies are what
make a latency or tok/s difference the model's rather than the harness's.

| Check | Result |
|---|---|
| command file `commands.txt` sha256 `6c185c307322` | A `6c185c307322` match · B `6c185c307322` match -> match |
| system prompt `planner_system_prompt.v2.it.txt` sha256 `84ab53aa1ea8` | A `84ab53aa1ea8` · B `84ab53aa1ea8` -> match |
| request bodies (position by position) | 2/2 identical -> match |
| command text (position by position) | 2/2 identical -> match |

## Aggregate

| Metric | qwen25_3b_instruct | llama32_3b_instruct | B - A |
|---|---|---|---|
| Exchanges / failures | 2 / 0 | 2 / 0 | +0 / +0 |
| Completions | 2 | 2 | +0 |
| JSON valid | 2/2 (100%) | 2/2 (100%) | +0 |
| Airlock accepted / rejected | 1 accepted / 1 rejected | 2 accepted / 0 rejected | - |
| Airlock errors | IntentSchemaError 1 | - | - |
| Median wall latency (ms) | 36519 | 38948 | +2429 |
| Mean wall latency (ms) | 36519 | 38948 | +2429 |
| Decode speed (tok/s, mean) | 6.1 | 4.5 | -1.6 |
| Peak server RSS (MiB) | 3657 | 4175 | +518 |

## Per command (2 positions)

| # | Command | qwen25_3b_instruct | llama32_3b_instruct | Diff | A ms | B ms |
|---|---|---|---|---|---|---|
| 1 | vai dritto e gira a sinistra alla parete | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} i... | Accepted: 2 moves | **≠ airlock** | 65369 | 66154 |
| 2 | vai dritto, al muro gira a destra e avanza 2 metri | Accepted: 3 moves | Accepted: 3 moves | - | 7669 | 11742 |

**Diff legend** - `≠ airlock`: the verdict itself differs (accept vs
reject); `≠ json`: only one produced parseable JSON; `≠ json+airlock`:
both; `missing`: that model has no exchange at this position, so the row is
padded with `-` rather than dropped.

## How to read this

- The median is the comparison. The first command pays the cold prefill for
  whichever model ran first, which drags its mean; the median barely moves.
- Identical `body_sha256` above means both models were asked byte-identical
  questions, so latency and tok/s are theirs to explain, not the harness's.
- Peak RSS is the server's high-water mark: it is the number that decides
  whether two models could ever coexist, which is why this run does not.
