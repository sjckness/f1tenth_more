# llm_analytics report

- mode: live recording
- started: 2026-11-28T15:51:23.153+01:00
- finished: 2026-11-28T15:56:05.022+01:00
- duration: 281.9 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/sequential/2026-11-28-50prompts/commands.txt
- input: `commands.txt`  (50 commands, sha256 `3d6989555a72`)
- system prompt sha256: `84ab53aa1ea8`
- exchanges: 50
- warning: /metrics returned HTTP 501; metrics polling disabled

## Summary

```
exchanges         50  (warmup 0, completion 50, other 0)
failures          0
retries           0
prompt parsed     50
json valid        50  (trailing text in 0)
budget limited    0
wall ms           mean 5617.6  median 4238.1  p95 7888.1  max 49844.6  (n=50)
prompt eval       mean 19.9 t/s  median 19.2 t/s  p95 22.8 t/s  max 55.7 t/s  (n=50)
generation        mean 8.4 t/s  median 8.5 t/s  p95 8.6 t/s  max 8.6 t/s  (n=50)
prefill ms        mean 2044.3  median 1098.0  p95 1657.3  max 47264.4  (n=50)
decode ms         mean 3567.2  median 3076.2  p95 6224.8  max 7811.9  (n=50)
overhead ms       mean 6.1  median 6.1  p95 6.5  max 7.0  (n=50)
prefill share     mean 26%  median 25%  p95 31%  max 95%  (n=50)
budget used       mean 6%  median 5%  p95 10%  max 13%  (n=50)
tokens total      evaluated 131940  predicted 1555  cached 133445
airlock           accepted 43  rejected 7  (IntentSchemaError 5, EmptyPlanError 2)
server            pid 15504  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3546  peak 3659  last 3659  delta +113
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| Avanza dritto per 2 metri e fermati. | 0.0 | Pass | Accepted: 1 moves | 49844.6 | 2657 | 8.5 |
| Vai avanti fino al muro. | 0.0 | Pass | Accepted: 1 moves | 2723.8 | 2646 | 7.9 |
| Percorri 5 metri in linea retta, poi fermati. | 0.0 | Pass | Accepted: 1 moves | 3778.1 | 2660 | 8.2 |
| Vai dritto e fermati a 1 metro dalla parete. | 0.0 | Pass | Accepted: 1 moves | 3685.8 | 2659 | 8.5 |
| Gira a destra e avanza di 3 metri. | 0.0 | Pass | Accepted: 2 moves | 4682.4 | 2665 | 8.3 |
| Svolta a sinistra, poi vai dritto fino in fondo. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'distance'} is not valid under any of the given schemas | 4167.5 | 2662 | 8.1 |
| Vai avanti di mezzo metro e gira a destra. | 0.0 | Pass | Accepted: 2 moves | 4714.2 | 2666 | 8.2 |
| Avanza fino alla parete e fermati a ottanta centimetri. | 0.0 | Pass | Accepted: 1 moves | 3811.5 | 2659 | 8.0 |
| Gira a sinistra e percorri 4 metri. | 0.0 | Pass | Accepted: 2 moves | 4618.6 | 2665 | 8.3 |
| Prosegui dritto per 6 metri, poi svolta a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4749.1 | 2671 | 8.5 |
| Vai dritto e gira a destra alla parete. | 0.0 | Pass | Accepted: 2 moves | 3993.6 | 2661 | 8.5 |
| Prosegui avanti, svolta a sinistra al muro e avanza di 3 metri. | 0.0 | Pass | Accepted: 3 moves | 5730.1 | 2683 | 8.6 |
| Avanza di 2 metri, gira a destra, percorri altri 4 metri e gira a sinistra. | 0.0 | Pass | Accepted: 4 moves | 7845.6 | 2702 | 8.2 |
| Vai dritto fino al muro, gira a sinistra, avanza 2 metri e fermati alla parete. | 0.0 | Pass | Accepted: 3 moves | 5888.4 | 2688 | 8.5 |
| Svolta a destra, vai dritto per 3 metri, poi gira a destra e avanza di 1 metro. | 0.0 | Pass | Accepted: 4 moves | 7888.1 | 2705 | 8.5 |
| Vai avanti per un metro e mezzo, gira a sinistra e prosegui fino al muro. | 0.0 | Pass | Accepted: 3 moves | 5764.3 | 2684 | 8.5 |
| Percorri 4 metri dritto, poi svolta a sinistra e fermati a un metro dalla parete. | 0.0 | Pass | Accepted: 3 moves | 6553.9 | 2694 | 8.5 |
| Gira a sinistra, vai avanti fino al muro, poi gira a destra e avanza 5 metri. | 0.0 | Pass | Accepted: 4 moves | 6761.6 | 2695 | 8.5 |
| Avanza dritto, alla parete gira a sinistra, poi fai altri 2 metri e gira a destra. | 0.0 | Pass | Accepted: 4 moves | 7010.0 | 2697 | 8.6 |
| Vai dritto per 2 metri, gira a sinistra, avanza di 2 metri, gira a sinistra e fermati. | 0.0 | Pass | Accepted: 5 moves | 9540.6 | 2722 | 8.6 |
| Vai avanti e fermati prima dell'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 3487.1 | 2658 | 8.4 |
| Avanza dritto e fermati a un metro e mezzo dall'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 3889.1 | 2664 | 8.5 |
| Prosegui dritto e se c'e' un ostacolo fermati a 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3957.0 | 2667 | 8.5 |
| Vai dritto, fermati a cinquanta centimetri dall'ostacolo, poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 5053.5 | 2680 | 8.5 |
| Avanza dritto, supera l'ostacolo e prosegui fino al muro. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas | 4286.7 | 2669 | 8.5 |
| Vai dritto, aggira l'ostacolo e avanza di altri 5 metri. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas | 4878.3 | 2675 | 8.6 |
| Oltrepassa l'ostacolo, vai dritto per 3 metri e gira a sinistra. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'guard': 'front_object'} is not valid under any of the given schemas | 6097.7 | 2687 | 8.4 |
| Vai avanti, supera la scatola e fermati a un metro dalla parete. | 0.0 | Pass | Accepted: 1 moves | 3940.8 | 2665 | 8.5 |
| Fai retromarcia per 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3437.7 | 2655 | 8.3 |
| Vai indietro di un metro e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4602.2 | 2667 | 8.5 |
| Fai la retro di 80 centimetri e fermati. | 0.0 | Pass | Accepted: 1 moves | 3651.9 | 2658 | 8.4 |
| Avanza fino al muro, poi fai retromarcia di 1 metro e mezzo. | 0.0 | Pass | Accepted: 2 moves | 4944.0 | 2673 | 8.1 |
| Vai dritto per 3 metri, fermati, poi vai indietro di 2 metri e gira a destra. | 0.0 | Pass | Accepted: 3 moves | 6824.5 | 2696 | 8.5 |
| Fai la retro di 3 metri, gira a sinistra e avanza di 2 metri. | 0.0 | Pass | Accepted: 3 moves | 6432.1 | 2689 | 8.5 |
| Avvicinati alla sedia. | 0.0 | Pass | Accepted: 1 moves | 3364.2 | 2651 | 8.5 |
| Vai verso la bottiglia e fermati a trenta centimetri. | 0.0 | Pass | Accepted: 1 moves | 4138.1 | 2663 | 8.3 |
| Raggiungi la persona e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 3482.0 | 2656 | 8.5 |
| Vai verso il tavolo e poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 4189.6 | 2662 | 8.6 |
| Avvicinati al divano e fermati a 40 centimetri. | 0.0 | Pass | Accepted: 1 moves | 4055.2 | 2663 | 8.5 |
| Raggiungi lo zaino e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4111.2 | 2662 | 8.5 |
| Vai verso la bicicletta e fermati a mezzo metro. | 0.0 | Pass | Accepted: 1 moves | 3912.4 | 2661 | 8.5 |
| Avvicinati all'automobile e fermati a 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3788.8 | 2660 | 8.5 |
| Vai dritto fino alla finestra e fermati. | 0.0 | Pass | Accepted: 1 moves | 2823.9 | 2651 | 8.4 |
| Raggiungi il semaforo. | 0.0 | Pass | Accepted: 1 moves | 2832.1 | 2648 | 8.4 |
| Vai dal mio amico Luca. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['vai dal mio amico Luca.'] | 2558.6 | 2645 | 8.5 |
| Avvicinati alla sedia rossa e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 3767.1 | 2659 | 8.5 |
| Vai verso lo zaino nero. | 0.0 | Pass | Accepted: 1 moves | 2853.2 | 2649 | 8.4 |
| Vai dritto fino al muro, poi suona il clacson e gira a sinistra. | 0.0 | Pass | Accepted: 2 moves, 2 unsupported, requires_confirmation | 6382.5 | 2689 | 8.5 |
| Gira e avanza un po'. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['ambiguo: direzione della svolta non specificata', 'ambiguo: distanza non specificata'] | 4328.4 | 2661 | 8.5 |
| Vai dritto, poi fai la retro e svolta. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 5059.8 | 2671 | 8.5 |
