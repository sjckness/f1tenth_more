# llm_analytics report

- mode: live recording
- started: 2026-11-25T14:56:07.956+01:00
- finished: 2026-11-25T14:57:20.627+01:00
- duration: 72.7 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/sequential/2026-11-25-smoke-two-model-2/commands.txt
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
wall ms           mean 36226.9  median 36226.9  p95 63592.9  max 63592.9  (n=2)
prompt eval       mean 29.6 t/s  median 29.6 t/s  p95 44.2 t/s  max 44.2 t/s  (n=2)
generation        mean 6.0 t/s  median 6.0 t/s  p95 7.0 t/s  max 7.0 t/s  (n=2)
prefill ms        mean 30445.0  median 30445.0  p95 59558.4  max 59558.4  (n=2)
decode ms         mean 5771.4  median 5771.4  p95 7522.9  max 7522.9  (n=2)
overhead ms       mean 10.4  median 10.4  p95 14.4  max 14.4  (n=2)
prefill share     mean 54%  median 54%  p95 94%  max 94%  (n=2)
budget used       mean 7%  median 7%  p95 8%  max 8%  (n=2)
tokens total      evaluated 5277  predicted 68  cached 5343
airlock           accepted 1  rejected 1  (IntentSchemaError 1)
server            pid 199836  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3545  peak 3657  last 3657  delta +112
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 63592.9 | 2664 | 7.0 |
| vai dritto, al muro gira a destra e avanza 2 metri | 0.0 | Pass | Accepted: 3 moves | 8860.9 | 2681 | 5.1 |
