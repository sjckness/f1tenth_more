# llm_analytics report

- replayed from: `src/f1tenth_intelligence/llm/analytics_runs/NEXT-02-first-capture/events.jsonl`
- finished: 2026-11-13T12:04:36.808+01:00
- system prompt sha256: `84ab53aa1ea8`
- exchanges: 5

## Summary

```
exchanges         5  (warmup 0, completion 5, other 0)
failures          0
retries           0
prompt parsed     5
json valid        5  (trailing text in 0)
budget limited    0
wall ms           mean 4718.2  median 4496.6  p95 7088.9  max 7088.9  (n=5)
prompt eval       mean 13.2 t/s  median 14.6 t/s  p95 17.3 t/s  max 17.3 t/s  (n=5)
generation        mean 6.8 t/s  median 7.1 t/s  p95 7.1 t/s  max 7.1 t/s  (n=5)
prefill ms        mean 890.8  median 1230.6  p95 1327.6  max 1327.6  (n=5)
decode ms         mean 3820.1  median 3932.7  p95 5842.2  max 5842.2  (n=5)
overhead ms       mean 7.4  median 7.4  p95 8.4  max 8.4  (n=5)
prefill share     mean 19%  median 19%  p95 27%  max 27%  (n=5)
budget used       mean 5%  median 6%  p95 8%  max 8%  (n=5)
tokens total      evaluated 13177  predicted 135  cached 13307
airlock           accepted 2  rejected 3  (IntentSchemaError 2, EmptyPlanError 1)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 4129.4 | 2664 | 7.1 |
| vai dritto, al muro gira a destra e avanza 2 metri | 0.0 | Pass | Accepted: 3 moves | 7088.9 | 2681 | 6.5 |
| gira a sinistra, vai dritto, poi gira di nuovo a sinistra | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 5446.3 | 2670 | 7.1 |
| vai dritto e fermati prima dell'ostacolo | 0.0 | Pass | Accepted: 1 moves | 4496.6 | 2659 | 7.1 |
| vai dalla porta | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['vai dalla porta'] | 2429.9 | 2638 | 6.1 |
