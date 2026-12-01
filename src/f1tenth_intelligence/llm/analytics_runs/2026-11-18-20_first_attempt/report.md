# llm_analytics report

- mode: live recording
- started: 2026-11-18T14:27:46.131+01:00
- finished: 2026-11-18T14:30:05.151+01:00
- duration: 139.0 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: src/f1tenth_intelligence/llm/test/commands.sample.txt
- system prompt sha256: `84ab53aa1ea8`
- exchanges: 20
- warning: /metrics returned HTTP 501; metrics polling disabled

## Summary

```
exchanges         20  (warmup 0, completion 20, other 0)
failures          0
retries           0
prompt parsed     20
json valid        20  (trailing text in 0)
budget limited    0
wall ms           mean 6918.0  median 4282.8  p95 7962.5  max 52902.4  (n=20)
prompt eval       mean 20.2 t/s  median 18.6 t/s  p95 21.9 t/s  max 54.6 t/s  (n=20)
generation        mean 8.2 t/s  median 8.2 t/s  p95 8.5 t/s  max 8.5 t/s  (n=20)
prefill ms        mean 3431.7  median 1124.0  p95 1650.1  max 48439.5  (n=20)
decode ms         mean 3480.3  median 3330.9  p95 5115.7  max 6306.4  (n=20)
overhead ms       mean 6.0  median 6.0  p95 6.6  max 6.8  (n=20)
prefill share     mean 27%  median 24%  p95 33%  max 92%  (n=20)
budget used       mean 6%  median 5%  p95 8%  max 10%  (n=20)
tokens total      evaluated 52767  predicted 590  cached 53337
airlock           accepted 12  rejected 8  (IntentSchemaError 5, EmptyPlanError 3)
server            pid 16140  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3547  peak 3660  last 3660  delta +113
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| Vai dritto fino alla parete, poi gira a sinistra e avanza 5 metri. | 0.0 | Pass | Accepted: 3 moves | 52902.4 | 2683 | 8.5 |
| Avanza di 4 metri, poi gira a destra e vai dritto fino in fondo al corridoio. | 0.0 | Pass | Accepted: 3 moves | 5838.1 | 2686 | 8.5 |
| Vai avanti e fermati a un metro e mezzo dal muro. | 0.0 | Pass | Accepted: 1 moves | 3732.0 | 2660 | 8.4 |
| Vai dritto per 3 metri, gira a destra, poi avanza altri 2 metri e gira a sinistra. | 0.0 | Pass | Accepted: 4 moves | 7962.5 | 2705 | 8.2 |
| Vai dritto ma fermati prima dell'ostacolo, poi gira a sinistra. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas | 4191.0 | 2668 | 8.4 |
| Avanza dritto e se trovi un ostacolo fermati a 2 metri di distanza. | 0.0 | Pass | Accepted: 1 moves | 3998.9 | 2667 | 8.3 |
| Vai dritto, supera l'ostacolo e avanza di altri 4 metri. | 0.0 | Pass | Accepted: 1 moves | 4043.6 | 2666 | 7.9 |
| Vai dritto, oltrepassa la scatola e fermati al muro. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'distance'} is not valid under any of the given schemas | 6155.7 | 2683 | 8.2 |
| Fai la retro di un metro e mezzo, poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 4830.5 | 2669 | 8.1 |
| Vai dritto fino al muro, poi vai indietro di 2 metri e fermati. | 0.0 | Pass | Accepted: 2 moves | 5003.6 | 2675 | 8.1 |
| Vai verso il divano e fermati a mezzo metro. | 0.0 | Pass | Accepted: 1 moves | 4173.1 | 2660 | 7.4 |
| Raggiungi il tavolo e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4374.5 | 2662 | 8.1 |
| Avvicinati alla bicicletta e fermati a venti centimetri. | 0.0 | Pass | Accepted: 1 moves | 3985.4 | 2663 | 8.4 |
| Vai verso lo zaino. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['Vai verso lo zaino.'] | 2697.7 | 2645 | 8.1 |
| Vai dritto e fermati vicino alla porta. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'target': 'door'} is not valid under any of the given schemas | 3858.3 | 2659 | 8.0 |
| Vai dalla mia collega Giulia. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['vai dalla mia collega Giulia.'] | 2678.9 | 2647 | 8.4 |
| Vai verso l'automobile blu. | 0.0 | Pass | Accepted: 1 moves | 3558.0 | 2654 | 8.0 |
| Vai dritto fino al muro, poi salta l'ostacolo e fermati. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'jump'} is not valid under any of the given schemas | 4526.2 | 2670 | 8.1 |
| Gira e avanza per un po' di metri. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['ambiguo: direzione della svolta non specificata', 'ambiguo: distanza non specificata'] | 4627.8 | 2665 | 8.1 |
| Vai dritto, poi fai la retro e gira. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 5222.2 | 2670 | 8.2 |
