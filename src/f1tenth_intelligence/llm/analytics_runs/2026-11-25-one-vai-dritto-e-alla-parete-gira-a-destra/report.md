# llm_analytics report

- mode: live recording
- started: 2026-11-25T11:33:58.652+01:00
- finished: 2026-11-25T11:35:00.289+01:00
- duration: 61.6 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/2026-11-25-one-vai-dritto-e-alla-parete-gira-a-destra/commands.txt
- input: `commands.txt`  (1 commands, sha256 `69b8025a9a70`)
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
wall ms           mean 61325.0  median 61325.0  p95 61325.0  max 61325.0  (n=1)
prompt eval       mean 45.8 t/s  median 45.8 t/s  p95 45.8 t/s  max 45.8 t/s  (n=1)
generation        mean 6.7 t/s  median 6.7 t/s  p95 6.7 t/s  max 6.7 t/s  (n=1)
prefill ms        mean 57567.6  median 57567.6  p95 57567.6  max 57567.6  (n=1)
decode ms         mean 3747.2  median 3747.2  p95 3747.2  max 3747.2  (n=1)
overhead ms       mean 10.1  median 10.1  p95 10.1  max 10.1  (n=1)
prefill share     mean 94%  median 94%  p95 94%  max 94%  (n=1)
budget used       mean 5%  median 5%  p95 5%  max 5%  (n=1)
tokens total      evaluated 2635  predicted 26  cached 2660
airlock           accepted 1  rejected 0
server            pid 90246  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3539  peak 3654  last 3654  delta +115
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| vai dritto e alla parete gira a destra | 0.0 | Pass | Accepted: 2 moves | 61325.0 | 2661 | 6.7 |
