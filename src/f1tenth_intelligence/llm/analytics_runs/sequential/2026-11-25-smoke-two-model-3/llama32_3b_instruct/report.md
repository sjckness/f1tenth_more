# llm_analytics report

- mode: live recording
- started: 2026-11-25T15:06:09.571+01:00
- finished: 2026-11-25T15:07:27.817+01:00
- duration: 78.2 s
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
wall ms           mean 38948.4  median 38948.4  p95 66154.5  max 66154.5  (n=2)
prompt eval       mean 25.2 t/s  median 25.2 t/s  p95 43.4 t/s  max 43.4 t/s  (n=2)
generation        mean 4.5 t/s  median 4.5 t/s  p95 4.5 t/s  max 4.5 t/s  (n=2)
prefill ms        mean 31694.5  median 31694.5  p95 60582.5  max 60582.5  (n=2)
decode ms         mean 7248.4  median 7248.4  p95 8930.9  max 8930.9  (n=2)
overhead ms       mean 5.4  median 5.4  p95 6.0  max 6.0  (n=2)
prefill share     mean 58%  median 58%  p95 92%  max 92%  (n=2)
budget used       mean 6%  median 6%  p95 8%  max 8%  (n=2)
tokens total      evaluated 5271  predicted 66  cached 5335
airlock           accepted 2  rejected 0
server            pid 205350  n_ctx 16384  slots 4  Llama-3.2-3B-Instruct-Q5_K_M.gguf
rss MiB           baseline 4085  peak 4175  last 4175  delta +90
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e gira a sinistra alla parete | 0.0 | Pass | Accepted: 2 moves | 66154.5 | 2658 | 4.5 |
| vai dritto, al muro gira a destra e avanza 2 metri | 0.0 | Pass | Accepted: 3 moves | 11742.3 | 2679 | 4.4 |
