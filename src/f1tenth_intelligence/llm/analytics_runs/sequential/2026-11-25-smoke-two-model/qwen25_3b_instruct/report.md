# llm_analytics report

- mode: live recording
- started: 2026-11-25T14:50:45.136+01:00
- finished: 2026-11-25T14:52:02.610+01:00
- duration: 77.5 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/sequential/2026-11-25-smoke-two-model/commands.txt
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
wall ms           mean 38527.1  median 38527.1  p95 68399.4  max 68399.4  (n=2)
prompt eval       mean 26.8 t/s  median 26.8 t/s  p95 41.5 t/s  max 41.5 t/s  (n=2)
generation        mean 5.5 t/s  median 5.5 t/s  p95 5.6 t/s  max 5.6 t/s  (n=2)
prefill ms        mean 32549.5  median 32549.5  p95 63425.7  max 63425.7  (n=2)
decode ms         mean 5969.6  median 5969.6  p95 6975.4  max 6975.4  (n=2)
overhead ms       mean 8.0  median 8.0  p95 10.0  max 10.0  (n=2)
prefill share     mean 56%  median 56%  p95 93%  max 93%  (n=2)
budget used       mean 7%  median 7%  p95 8%  max 8%  (n=2)
tokens total      evaluated 5277  predicted 68  cached 5343
airlock           accepted 1  rejected 1  (IntentSchemaError 1)
server            pid 195189  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3546  peak 3657  last 3657  delta +111
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 68399.4 | 2664 | 5.6 |
| vai dritto, al muro gira a destra e avanza 2 metri | 0.0 | Pass | Accepted: 3 moves | 8654.7 | 2681 | 5.4 |
