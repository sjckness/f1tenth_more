# llm_analytics report

- mode: live recording
- started: 2026-11-19T15:58:20.650+01:00
- finished: 2026-11-19T15:59:11.763+01:00
- duration: 51.1 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/2026-11-19-test/commands.txt
- input: `commands.txt`  (1 commands, sha256 `28d827990549`)
- system prompt sha256: `84ab53aa1ea8`
- exchanges: 1
- warning: /metrics returned HTTP 501; metrics polling disabled

## Summary

```
exchanges         1  (warmup 0, completion 1, other 0)
failures          0
retries           0
prompt parsed     1
json valid        1  (trailing text in 0)
budget limited    0
wall ms           mean 51000.4  median 51000.4  p95 51000.4  max 51000.4  (n=1)
prompt eval       mean 55.3 t/s  median 55.3 t/s  p95 55.3 t/s  max 55.3 t/s  (n=1)
generation        mean 8.4 t/s  median 8.4 t/s  p95 8.4 t/s  max 8.4 t/s  (n=1)
prefill ms        mean 47679.7  median 47679.7  p95 47679.7  max 47679.7  (n=1)
decode ms         mean 3314.2  median 3314.2  p95 3314.2  max 3314.2  (n=1)
overhead ms       mean 6.5  median 6.5  p95 6.5  max 6.5  (n=1)
prefill share     mean 94%  median 94%  p95 94%  max 94%  (n=1)
budget used       mean 6%  median 6%  p95 6%  max 6%  (n=1)
tokens total      evaluated 2635  predicted 29  cached 2663
airlock           accepted 0  rejected 1  (IntentSchemaError 1)
server            pid 18336  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3547  peak 3658  last 3658  delta +111
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 51000.4 | 2664 | 8.4 |
