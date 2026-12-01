# llm_analytics report

- mode: live recording
- started: 2026-11-25T15:04:49.089+01:00
- finished: 2026-11-25T15:06:02.536+01:00
- duration: 73.4 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/sequential/2026-11-25-smoke-two-model-3/commands.txt
- input: `commands.txt`  (2 commands, sha256 `6c185c307322`)
- system prompt sha256: `84ab53aa1ea8`
- exchanges: 2
- warning: /metrics returned HTTP 501; metrics polling disabled

## Summary

```
exchanges         2  (warmup 0, completion 2, other 0)
failures          0
retries           0
prompt parsed     2
json valid        2  (trailing text in 0)
budget limited    0
wall ms           mean 36518.9  median 36518.9  p95 65369.0  max 65369.0  (n=2)
prompt eval       mean 28.9 t/s  median 28.9 t/s  p95 43.3 t/s  max 43.3 t/s  (n=2)
generation        mean 6.1 t/s  median 6.1 t/s  p95 6.2 t/s  max 6.2 t/s  (n=2)
prefill ms        mean 31092.4  median 31092.4  p95 60810.8  max 60810.8  (n=2)
decode ms         mean 5418.1  median 5418.1  p95 6286.2  max 6286.2  (n=2)
overhead ms       mean 8.3  median 8.3  p95 8.7  max 8.7  (n=2)
prefill share     mean 55%  median 55%  p95 93%  max 93%  (n=2)
budget used       mean 7%  median 7%  p95 8%  max 8%  (n=2)
tokens total      evaluated 5277  predicted 68  cached 5343
airlock           accepted 1  rejected 1  (IntentSchemaError 1)
server            pid 204398  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3545  peak 3657  last 3657  delta +112
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 65369.0 | 2664 | 6.2 |
| vai dritto, al muro gira a destra e avanza 2 metri | 0.0 | Pass | Accepted: 3 moves | 7668.9 | 2681 | 6.0 |
