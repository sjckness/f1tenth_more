# Sequential comparison: qwen25_3b_instruct vs llama32_3b_instruct

One command file, two models, one llama-server at a time: the second
starts only after the first is down and its RAM is released. Both
captures come from `llm_analytics`; this page only reduces them.

## Metadata

- generated: 2026-11-28T15:02:34Z
- comparison: `2026-11-28-50prompts` (this folder holds both captures and this file)
- model A: `qwen25_3b_instruct` - 50 exchanges, 50 completions, tool exit 0
  - capture `qwen25_3b_instruct`: report.json, report.md, events.jsonl, commands.txt, llama-server.log
- model B: `llama32_3b_instruct` - 50 exchanges, 50 completions, tool exit 0
  - capture `llama32_3b_instruct`: report.json, report.md, events.jsonl, commands.txt, llama-server.log
- settings: airlock on, go_to enabled

## Checks

Same command file, same prompt and byte-identical request bodies are what
make a latency or tok/s difference the model's rather than the harness's.

| Check | Result |
|---|---|
| command file `commands.txt` sha256 `3d6989555a72` | A `3d6989555a72` match · B `3d6989555a72` match -> match |
| system prompt `planner_system_prompt.v2.it.txt` sha256 `84ab53aa1ea8` | A `84ab53aa1ea8` · B `84ab53aa1ea8` -> match |
| request bodies (position by position) | 50/50 identical -> match |
| command text (position by position) | 50/50 identical -> match |

## Aggregate

| Metric | qwen25_3b_instruct | llama32_3b_instruct | B - A |
|---|---|---|---|
| Exchanges / failures | 50 / 0 | 50 / 0 | +0 / +0 |
| Completions | 50 | 50 | +0 |
| JSON valid | 50/50 (100%) | 50/50 (100%) | +0 |
| Airlock accepted / rejected | 43 accepted / 7 rejected | 41 accepted / 9 rejected | - |
| Airlock errors | EmptyPlanError 2, IntentSchemaError 5 | EmptyPlanError 5, IntentRangeError 2, IntentSchemaError 2 | - |
| Median wall latency (ms) | 4238 | 6276 | +2038 |
| Mean wall latency (ms) | 5618 | 7620 | +2002 |
| Decode speed (tok/s, mean) | 8.4 | 6.4 | -2.0 |
| Peak server RSS (MiB) | 3659 | 4178 | +518 |

## Per command (50 positions)

| # | Command | qwen25_3b_instruct | llama32_3b_instruct | Diff | A ms | B ms |
|---|---|---|---|---|---|---|
| 1 | Avanza dritto per 2 metri e fermati. | Accepted: 1 moves | Accepted: 1 moves | - | 49845 | 53020 |
| 2 | Vai avanti fino al muro. | Accepted: 1 moves | Accepted: 1 moves, 1 unsupported, requires_confirmation | - | 2724 | 5864 |
| 3 | Percorri 5 metri in linea retta, poi fermati. | Accepted: 1 moves | Rejected: IntentRangeError: guard 'wall': thresh 5.0 outside the permitted ra... | **≠ airlock** | 3778 | 5419 |
| 4 | Vai dritto e fermati a 1 metro dalla parete. | Accepted: 1 moves | Accepted: 1 moves | - | 3686 | 5186 |
| 5 | Gira a destra e avanza di 3 metri. | Accepted: 2 moves | Accepted: 2 moves | - | 4682 | 6263 |
| 6 | Svolta a sinistra, poi vai dritto fino in fondo. | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', '... | Accepted: 2 moves | **≠ airlock** | 4168 | 5440 |
| 7 | Vai avanti di mezzo metro e gira a destra. | Accepted: 2 moves | Accepted: 3 moves | - | 4714 | 7552 |
| 8 | Avanza fino alla parete e fermati a ottanta centimetri. | Accepted: 1 moves | Accepted: 1 moves | - | 3812 | 5140 |
| 9 | Gira a sinistra e percorri 4 metri. | Accepted: 2 moves | Accepted: 2 moves | - | 4619 | 6288 |
| 10 | Prosegui dritto per 6 metri, poi svolta a sinistra. | Accepted: 2 moves | Rejected: IntentRangeError: guard 'wall': thresh 6.0 outside the permitted ra... | **≠ airlock** | 4749 | 6977 |
| 11 | Vai dritto e gira a destra alla parete. | Accepted: 2 moves | Accepted: 2 moves | - | 3994 | 5385 |
| 12 | Prosegui avanti, svolta a sinistra al muro e avanza di 3 metri. | Accepted: 3 moves | Accepted: 3 moves | - | 5730 | 8122 |
| 13 | Avanza di 2 metri, gira a destra, percorri altri 4 metri e gira a sinistra. | Accepted: 4 moves | Accepted: 4 moves | - | 7846 | 9663 |
| 14 | Vai dritto fino al muro, gira a sinistra, avanza 2 metri e fermati alla parete. | Accepted: 3 moves | Accepted: 5 moves | - | 5888 | 10859 |
| 15 | Svolta a destra, vai dritto per 3 metri, poi gira a destra e avanza di 1 metro. | Accepted: 4 moves | Accepted: 4 moves | - | 7888 | 10974 |
| 16 | Vai avanti per un metro e mezzo, gira a sinistra e prosegui fino al muro. | Accepted: 3 moves | Accepted: 3 moves | - | 5764 | 7254 |
| 17 | Percorri 4 metri dritto, poi svolta a sinistra e fermati a un metro dalla parete. | Accepted: 3 moves | Accepted: 3 moves | - | 6554 | 9313 |
| 18 | Gira a sinistra, vai avanti fino al muro, poi gira a destra e avanza 5 metri. | Accepted: 4 moves | Accepted: 4 moves | - | 6762 | 9635 |
| 19 | Avanza dritto, alla parete gira a sinistra, poi fai altri 2 metri e gira a destra. | Accepted: 4 moves | Accepted: 4 moves | - | 7010 | 9884 |
| 20 | Vai dritto per 2 metri, gira a sinistra, avanza di 2 metri, gira a sinistra e fermati. | Accepted: 5 moves | Accepted: 6 moves | - | 9541 | 12686 |
| 21 | Vai avanti e fermati prima dell'ostacolo. | Accepted: 1 moves | Accepted: 1 moves | - | 3487 | 4865 |
| 22 | Avanza dritto e fermati a un metro e mezzo dall'ostacolo. | Accepted: 1 moves | Accepted: 1 moves | - | 3889 | 5561 |
| 23 | Prosegui dritto e se c'e' un ostacolo fermati a 2 metri. | Accepted: 1 moves | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'tar... | **≠ airlock** | 3957 | 7132 |
| 24 | Vai dritto, fermati a cinquanta centimetri dall'ostacolo, poi gira a destra. | Accepted: 2 moves | Accepted: 2 moves | - | 5054 | 7259 |
| 25 | Avanza dritto, supera l'ostacolo e prosegui fino al muro. | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', '... | Accepted: 3 moves | **≠ airlock** | 4287 | 7182 |
| 26 | Vai dritto, aggira l'ostacolo e avanza di altri 5 metri. | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', '... | Accepted: 3 moves | **≠ airlock** | 4878 | 8122 |
| 27 | Oltrepassa l'ostacolo, vai dritto per 3 metri e gira a sinistra. | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'gua... | Accepted: 2 moves | **≠ airlock** | 6098 | 6959 |
| 28 | Vai avanti, supera la scatola e fermati a un metro dalla parete. | Accepted: 1 moves | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'tar... | **≠ airlock** | 3941 | 7167 |
| 29 | Fai retromarcia per 2 metri. | Accepted: 1 moves | Accepted: 1 moves | - | 3438 | 4728 |
| 30 | Vai indietro di un metro e poi gira a sinistra. | Accepted: 2 moves | Accepted: 2 moves | - | 4602 | 6379 |
| 31 | Fai la retro di 80 centimetri e fermati. | Accepted: 1 moves | Accepted: 1 moves | - | 3652 | 5026 |
| 32 | Avanza fino al muro, poi fai retromarcia di 1 metro e mezzo. | Accepted: 2 moves | Accepted: 2 moves | - | 4944 | 7140 |
| 33 | Vai dritto per 3 metri, fermati, poi vai indietro di 2 metri e gira a destra. | Accepted: 3 moves | Accepted: 3 moves | - | 6824 | 9694 |
| 34 | Fai la retro di 3 metri, gira a sinistra e avanza di 2 metri. | Accepted: 3 moves | Accepted: 3 moves | - | 6432 | 9047 |
| 35 | Avvicinati alla sedia. | Accepted: 1 moves | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | **≠ airlock** | 3364 | 3174 |
| 36 | Vai verso la bottiglia e fermati a trenta centimetri. | Accepted: 1 moves | Accepted: 1 moves | - | 4138 | 5514 |
| 37 | Raggiungi la persona e fermati a un metro. | Accepted: 1 moves | Accepted: 1 moves | - | 3482 | 5215 |
| 38 | Vai verso il tavolo e poi gira a destra. | Accepted: 2 moves | Accepted: 2 moves | - | 4190 | 5802 |
| 39 | Avvicinati al divano e fermati a 40 centimetri. | Accepted: 1 moves | Accepted: 1 moves | - | 4055 | 5438 |
| 40 | Raggiungi lo zaino e poi gira a sinistra. | Accepted: 2 moves | Accepted: 2 moves | - | 4111 | 5687 |
| 41 | Vai verso la bicicletta e fermati a mezzo metro. | Accepted: 1 moves | Accepted: 1 moves | - | 3912 | 5464 |
| 42 | Avvicinati all'automobile e fermati a 2 metri. | Accepted: 1 moves | Accepted: 1 moves | - | 3789 | 5297 |
| 43 | Vai dritto fino alla finestra e fermati. | Accepted: 1 moves | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | **≠ airlock** | 2824 | 3536 |
| 44 | Raggiungi il semaforo. | Accepted: 1 moves | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | **≠ airlock** | 2832 | 3938 |
| 45 | Vai dal mio amico Luca. | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | - | 2559 | 3566 |
| 46 | Avvicinati alla sedia rossa e fermati a un metro. | Accepted: 1 moves | Accepted: 1 moves | - | 3767 | 5229 |
| 47 | Vai verso lo zaino nero. | Accepted: 1 moves | Accepted: 1 moves | - | 2853 | 4955 |
| 48 | Vai dritto fino al muro, poi suona il clacson e gira a sinistra. | Accepted: 2 moves, 2 unsupported, requires_confirmation | Accepted: 2 moves, 1 unsupported, requires_confirmation | - | 6382 | 6932 |
| 49 | Gira e avanza un po'. | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | Rejected: EmptyPlanError: intent carries no executable phase; nothing to tran... | - | 4328 | 6090 |
| 50 | Vai dritto, poi fai la retro e svolta. | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} i... | Accepted: 3 moves | **≠ airlock** | 5060 | 7952 |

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
