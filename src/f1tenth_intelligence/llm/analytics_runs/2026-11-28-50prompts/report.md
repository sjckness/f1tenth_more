# llm_analytics report

- mode: live recording
- started: 2026-11-28T15:40:41.383+01:00
- finished: 2026-11-28T15:45:24.367+01:00
- duration: 283.0 s
- upstream: http://127.0.0.1:8083
- proxy: 127.0.0.1:8084
- airlock: on
- go_to: enabled
- exec file: /home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/test/commands.sample.txt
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
wall ms           mean 5639.9  median 4273.1  p95 7886.8  max 50291.5  (n=50)
prompt eval       mean 19.7 t/s  median 19.4 t/s  p95 22.8 t/s  max 55.2 t/s  (n=50)
generation        mean 8.4 t/s  median 8.5 t/s  p95 8.5 t/s  max 8.6 t/s  (n=50)
prefill ms        mean 2063.7  median 1113.2  p95 1715.2  max 47680.2  (n=50)
decode ms         mean 3570.0  median 3091.8  p95 6091.7  max 7856.0  (n=50)
overhead ms       mean 6.3  median 6.1  p95 6.5  max 13.9  (n=50)
prefill share     mean 26%  median 25%  p95 31%  max 95%  (n=50)
budget used       mean 6%  median 5%  p95 10%  max 13%  (n=50)
tokens total      evaluated 131940  predicted 1555  cached 133445
airlock           accepted 43  rejected 7  (IntentSchemaError 5, EmptyPlanError 2)
server            pid 12621  n_ctx 32768  slots 4  qwen2.5-3b-instruct-q5_k_m.gguf
rss MiB           baseline 3545  peak 3659  last 3659  delta +114
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| Avanza dritto per 2 metri e fermati. | 0.0 | Pass | Accepted: 1 moves | 50291.5 | 2657 | 8.5 |
| Vai avanti fino al muro. | 0.0 | Pass | Accepted: 1 moves | 2751.4 | 2646 | 7.8 |
| Percorri 5 metri in linea retta, poi fermati. | 0.0 | Pass | Accepted: 1 moves | 3834.1 | 2660 | 8.1 |
| Vai dritto e fermati a 1 metro dalla parete. | 0.0 | Pass | Accepted: 1 moves | 3739.4 | 2659 | 8.4 |
| Gira a destra e avanza di 3 metri. | 0.0 | Pass | Accepted: 2 moves | 4734.3 | 2665 | 8.2 |
| Svolta a sinistra, poi vai dritto fino in fondo. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'distance'} is not valid under any of the given schemas | 4229.3 | 2662 | 8.0 |
| Vai avanti di mezzo metro e gira a destra. | 0.0 | Pass | Accepted: 2 moves | 4775.3 | 2666 | 8.1 |
| Avanza fino alla parete e fermati a ottanta centimetri. | 0.0 | Pass | Accepted: 1 moves | 3848.6 | 2659 | 8.0 |
| Gira a sinistra e percorri 4 metri. | 0.0 | Pass | Accepted: 2 moves | 4791.0 | 2665 | 8.0 |
| Prosegui dritto per 6 metri, poi svolta a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4906.6 | 2671 | 8.1 |
| Vai dritto e gira a destra alla parete. | 0.0 | Pass | Accepted: 2 moves | 4115.1 | 2661 | 8.3 |
| Prosegui avanti, svolta a sinistra al muro e avanza di 3 metri. | 0.0 | Pass | Accepted: 3 moves | 5909.7 | 2683 | 8.4 |
| Avanza di 2 metri, gira a destra, percorri altri 4 metri e gira a sinistra. | 0.0 | Pass | Accepted: 4 moves | 7496.0 | 2702 | 8.5 |
| Vai dritto fino al muro, gira a sinistra, avanza 2 metri e fermati alla parete. | 0.0 | Pass | Accepted: 3 moves | 5830.5 | 2688 | 8.6 |
| Svolta a destra, vai dritto per 3 metri, poi gira a destra e avanza di 1 metro. | 0.0 | Pass | Accepted: 4 moves | 7886.8 | 2705 | 8.5 |
| Vai avanti per un metro e mezzo, gira a sinistra e prosegui fino al muro. | 0.0 | Pass | Accepted: 3 moves | 5771.4 | 2684 | 8.5 |
| Percorri 4 metri dritto, poi svolta a sinistra e fermati a un metro dalla parete. | 0.0 | Pass | Accepted: 3 moves | 6583.8 | 2694 | 8.5 |
| Gira a sinistra, vai avanti fino al muro, poi gira a destra e avanza 5 metri. | 0.0 | Pass | Accepted: 4 moves | 6790.9 | 2695 | 8.5 |
| Avanza dritto, alla parete gira a sinistra, poi fai altri 2 metri e gira a destra. | 0.0 | Pass | Accepted: 4 moves | 7037.0 | 2697 | 8.5 |
| Vai dritto per 2 metri, gira a sinistra, avanza di 2 metri, gira a sinistra e fermati. | 0.0 | Pass | Accepted: 5 moves | 9606.6 | 2722 | 8.5 |
| Vai avanti e fermati prima dell'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 3492.2 | 2658 | 8.5 |
| Avanza dritto e fermati a un metro e mezzo dall'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 3910.7 | 2664 | 8.5 |
| Prosegui dritto e se c'e' un ostacolo fermati a 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3976.4 | 2667 | 8.5 |
| Vai dritto, fermati a cinquanta centimetri dall'ostacolo, poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 5032.7 | 2680 | 8.5 |
| Avanza dritto, supera l'ostacolo e prosegui fino al muro. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas | 4301.5 | 2669 | 8.5 |
| Vai dritto, aggira l'ostacolo e avanza di altri 5 metri. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight', 'guard': 'front_object'} is not valid under any of the given schemas | 4899.4 | 2675 | 8.6 |
| Oltrepassa l'ostacolo, vai dritto per 3 metri e gira a sinistra. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'guard': 'front_object'} is not valid under any of the given schemas | 6034.2 | 2687 | 8.5 |
| Vai avanti, supera la scatola e fermati a un metro dalla parete. | 0.0 | Pass | Accepted: 1 moves | 3924.5 | 2665 | 8.5 |
| Fai retromarcia per 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3369.7 | 2655 | 8.5 |
| Vai indietro di un metro e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4612.6 | 2667 | 8.5 |
| Fai la retro di 80 centimetri e fermati. | 0.0 | Pass | Accepted: 1 moves | 3653.3 | 2658 | 8.5 |
| Avanza fino al muro, poi fai retromarcia di 1 metro e mezzo. | 0.0 | Pass | Accepted: 2 moves | 4746.7 | 2673 | 8.5 |
| Vai dritto per 3 metri, fermati, poi vai indietro di 2 metri e gira a destra. | 0.0 | Pass | Accepted: 3 moves | 6877.0 | 2696 | 8.5 |
| Fai la retro di 3 metri, gira a sinistra e avanza di 2 metri. | 0.0 | Pass | Accepted: 3 moves | 6432.6 | 2689 | 8.5 |
| Avvicinati alla sedia. | 0.0 | Pass | Accepted: 1 moves | 3361.4 | 2651 | 8.5 |
| Vai verso la bottiglia e fermati a trenta centimetri. | 0.0 | Pass | Accepted: 1 moves | 4083.0 | 2663 | 8.4 |
| Raggiungi la persona e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 3491.0 | 2656 | 8.5 |
| Vai verso il tavolo e poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 4244.6 | 2662 | 8.4 |
| Avvicinati al divano e fermati a 40 centimetri. | 0.0 | Pass | Accepted: 1 moves | 4053.0 | 2663 | 8.5 |
| Raggiungi lo zaino e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 4128.8 | 2662 | 8.5 |
| Vai verso la bicicletta e fermati a mezzo metro. | 0.0 | Pass | Accepted: 1 moves | 3942.7 | 2661 | 8.4 |
| Avvicinati all'automobile e fermati a 2 metri. | 0.0 | Pass | Accepted: 1 moves | 3808.3 | 2660 | 8.5 |
| Vai dritto fino alla finestra e fermati. | 0.0 | Pass | Accepted: 1 moves | 2832.7 | 2651 | 8.4 |
| Raggiungi il semaforo. | 0.0 | Pass | Accepted: 1 moves | 2836.7 | 2648 | 8.4 |
| Vai dal mio amico Luca. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['vai dal mio amico Luca.'] | 2563.7 | 2645 | 8.5 |
| Avvicinati alla sedia rossa e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 3780.2 | 2659 | 8.5 |
| Vai verso lo zaino nero. | 0.0 | Pass | Accepted: 1 moves | 2872.2 | 2649 | 8.4 |
| Vai dritto fino al muro, poi suona il clacson e gira a sinistra. | 0.0 | Pass | Accepted: 2 moves, 2 unsupported, requires_confirmation | 6402.0 | 2689 | 8.5 |
| Gira e avanza un po'. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['ambiguo: direzione della svolta non specificata', 'ambiguo: distanza non specificata'] | 4329.3 | 2661 | 8.5 |
| Vai dritto, poi fai la retro e svolta. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'straight'} is not valid under any of the given schemas | 5075.0 | 2671 | 8.5 |
