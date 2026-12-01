# llm_analytics report

- mode: live recording
- started: 2026-11-28T15:56:11.592+01:00
- finished: 2026-11-28T16:02:33.178+01:00
- duration: 381.6 s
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
wall ms           mean 7619.6  median 6275.9  p95 10974.5  max 53019.8  (n=50)
prompt eval       mean 12.4 t/s  median 11.6 t/s  p95 12.9 t/s  max 53.0 t/s  (n=50)
generation        mean 6.4 t/s  median 6.4 t/s  p95 6.5 t/s  max 6.5 t/s  (n=50)
prefill ms        mean 2808.8  median 1729.9  p95 2841.3  max 49599.7  (n=50)
decode ms         mean 4806.2  median 4677.6  p95 8132.8  max 9653.1  (n=50)
overhead ms       mean 4.5  median 4.5  p95 4.9  max 5.0  (n=50)
prefill share     mean 30%  median 28%  p95 36%  max 94%  (n=50)
budget used       mean 6%  median 6%  p95 10%  max 12%  (n=50)
tokens total      evaluated 131788  predicted 1588  cached 133326
airlock           accepted 41  rejected 9  (EmptyPlanError 5, IntentRangeError 2, IntentSchemaError 2)
server            pid 17255  n_ctx 16384  slots 4  Llama-3.2-3B-Instruct-Q5_K_M.gguf
rss MiB           baseline 4086  peak 4178  last 4178  delta +92
metrics           not served (llama-server without --metrics)
```

## Exchanges

| Command Prompt | Temp | JSON Valid | Airlock Verdict | Latency | Tokens | Tok/s |
|---|---|---:|---|---:|---:|---:|
| Avanza dritto per 2 metri e fermati. | 0.0 | Pass | Accepted: 1 moves | 53019.8 | 2654 | 6.4 |
| Vai avanti fino al muro. | 0.0 | Pass | Accepted: 1 moves, 1 unsupported, requires_confirmation | 5863.7 | 2657 | 6.3 |
| Percorri 5 metri in linea retta, poi fermati. | 0.0 | Pass | Rejected: IntentRangeError: guard 'wall': thresh 5.0 outside the permitted range 0.5 - 4.0 (intent_v1.json carries only the blanket range; the per-guard one is enforced here) | 5419.4 | 2657 | 6.1 |
| Vai dritto e fermati a 1 metro dalla parete. | 0.0 | Pass | Accepted: 1 moves | 5186.5 | 2656 | 6.4 |
| Gira a destra e avanza di 3 metri. | 0.0 | Pass | Accepted: 2 moves | 6263.4 | 2662 | 6.4 |
| Svolta a sinistra, poi vai dritto fino in fondo. | 0.0 | Pass | Accepted: 2 moves | 5439.9 | 2658 | 6.4 |
| Vai avanti di mezzo metro e gira a destra. | 0.0 | Pass | Accepted: 3 moves | 7552.4 | 2671 | 6.4 |
| Avanza fino alla parete e fermati a ottanta centimetri. | 0.0 | Pass | Accepted: 1 moves | 5139.9 | 2656 | 6.4 |
| Gira a sinistra e percorri 4 metri. | 0.0 | Pass | Accepted: 2 moves | 6288.3 | 2662 | 6.4 |
| Prosegui dritto per 6 metri, poi svolta a sinistra. | 0.0 | Pass | Rejected: IntentRangeError: guard 'wall': thresh 6.0 outside the permitted range 0.5 - 4.0 (intent_v1.json carries only the blanket range; the per-guard one is enforced here) | 6977.3 | 2670 | 6.4 |
| Vai dritto e gira a destra alla parete. | 0.0 | Pass | Accepted: 2 moves | 5384.9 | 2657 | 6.4 |
| Prosegui avanti, svolta a sinistra al muro e avanza di 3 metri. | 0.0 | Pass | Accepted: 3 moves | 8122.5 | 2680 | 6.4 |
| Avanza di 2 metri, gira a destra, percorri altri 4 metri e gira a sinistra. | 0.0 | Pass | Accepted: 4 moves | 9663.0 | 2693 | 6.4 |
| Vai dritto fino al muro, gira a sinistra, avanza 2 metri e fermati alla parete. | 0.0 | Pass | Accepted: 5 moves | 10858.7 | 2701 | 6.5 |
| Svolta a destra, vai dritto per 3 metri, poi gira a destra e avanza di 1 metro. | 0.0 | Pass | Accepted: 4 moves | 10974.5 | 2701 | 6.4 |
| Vai avanti per un metro e mezzo, gira a sinistra e prosegui fino al muro. | 0.0 | Pass | Accepted: 3 moves | 7254.2 | 2675 | 6.4 |
| Percorri 4 metri dritto, poi svolta a sinistra e fermati a un metro dalla parete. | 0.0 | Pass | Accepted: 3 moves | 9313.2 | 2691 | 6.4 |
| Gira a sinistra, vai avanti fino al muro, poi gira a destra e avanza 5 metri. | 0.0 | Pass | Accepted: 4 moves | 9635.1 | 2692 | 6.4 |
| Avanza dritto, alla parete gira a sinistra, poi fai altri 2 metri e gira a destra. | 0.0 | Pass | Accepted: 4 moves | 9884.3 | 2694 | 6.5 |
| Vai dritto per 2 metri, gira a sinistra, avanza di 2 metri, gira a sinistra e fermati. | 0.0 | Pass | Accepted: 6 moves | 12685.7 | 2714 | 6.4 |
| Vai avanti e fermati prima dell'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 4865.4 | 2655 | 6.4 |
| Avanza dritto e fermati a un metro e mezzo dall'ostacolo. | 0.0 | Pass | Accepted: 1 moves | 5560.7 | 2661 | 6.4 |
| Prosegui dritto e se c'e' un ostacolo fermati a 2 metri. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'target': 'front_object', 'thresh': 2.0} is not valid under any of the given schemas | 7131.5 | 2673 | 6.4 |
| Vai dritto, fermati a cinquanta centimetri dall'ostacolo, poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 7259.3 | 2677 | 6.4 |
| Avanza dritto, supera l'ostacolo e prosegui fino al muro. | 0.0 | Pass | Accepted: 3 moves | 7182.4 | 2673 | 6.5 |
| Vai dritto, aggira l'ostacolo e avanza di altri 5 metri. | 0.0 | Pass | Accepted: 3 moves | 8122.4 | 2679 | 6.4 |
| Oltrepassa l'ostacolo, vai dritto per 3 metri e gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 6958.9 | 2674 | 6.4 |
| Vai avanti, supera la scatola e fermati a un metro dalla parete. | 0.0 | Pass | Rejected: IntentSchemaError: intent does not validate: {'mode': 'go_to', 'target': 'scatola', 'thresh': 1.0} is not valid under any of the given schemas | 7167.4 | 2672 | 6.4 |
| Fai retromarcia per 2 metri. | 0.0 | Pass | Accepted: 1 moves | 4728.5 | 2652 | 6.4 |
| Vai indietro di un metro e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 6379.4 | 2664 | 6.4 |
| Fai la retro di 80 centimetri e fermati. | 0.0 | Pass | Accepted: 1 moves | 5026.5 | 2654 | 6.4 |
| Avanza fino al muro, poi fai retromarcia di 1 metro e mezzo. | 0.0 | Pass | Accepted: 2 moves | 7140.3 | 2672 | 6.3 |
| Vai dritto per 3 metri, fermati, poi vai indietro di 2 metri e gira a destra. | 0.0 | Pass | Accepted: 3 moves | 9694.1 | 2693 | 6.4 |
| Fai la retro di 3 metri, gira a sinistra e avanza di 2 metri. | 0.0 | Pass | Accepted: 3 moves | 9047.4 | 2686 | 6.4 |
| Avvicinati alla sedia. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['avvicinati alla sedia.'] | 3173.9 | 2639 | 6.4 |
| Vai verso la bottiglia e fermati a trenta centimetri. | 0.0 | Pass | Accepted: 1 moves | 5513.8 | 2659 | 6.4 |
| Raggiungi la persona e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 5215.2 | 2655 | 6.3 |
| Vai verso il tavolo e poi gira a destra. | 0.0 | Pass | Accepted: 2 moves | 5801.7 | 2659 | 6.4 |
| Avvicinati al divano e fermati a 40 centimetri. | 0.0 | Pass | Accepted: 1 moves | 5437.7 | 2658 | 6.4 |
| Raggiungi lo zaino e poi gira a sinistra. | 0.0 | Pass | Accepted: 2 moves | 5686.7 | 2659 | 6.5 |
| Vai verso la bicicletta e fermati a mezzo metro. | 0.0 | Pass | Accepted: 1 moves | 5464.0 | 2658 | 6.4 |
| Avvicinati all'automobile e fermati a 2 metri. | 0.0 | Pass | Accepted: 1 moves | 5296.8 | 2657 | 6.4 |
| Vai dritto fino alla finestra e fermati. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['fino alla finestra'] | 3536.4 | 2645 | 6.4 |
| Raggiungi il semaforo. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['oggetto nominato: semaforo'] | 3937.7 | 2645 | 6.4 |
| Vai dal mio amico Luca. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['vai dal mio amico Luca'] | 3565.9 | 2642 | 6.3 |
| Avvicinati alla sedia rossa e fermati a un metro. | 0.0 | Pass | Accepted: 1 moves | 5229.1 | 2656 | 6.4 |
| Vai verso lo zaino nero. | 0.0 | Pass | Accepted: 1 moves | 4955.1 | 2652 | 6.3 |
| Vai dritto fino al muro, poi suona il clacson e gira a sinistra. | 0.0 | Pass | Accepted: 2 moves, 1 unsupported, requires_confirmation | 6932.4 | 2673 | 6.4 |
| Gira e avanza un po'. | 0.0 | Pass | Rejected: EmptyPlanError: intent carries no executable phase; nothing to translate. unsupported=['ambiguo: direzione della svolta non specificata', 'ambiguo: distanza non specificata'] | 6090.4 | 2659 | 6.4 |
| Vai dritto, poi fai la retro e svolta. | 0.0 | Pass | Accepted: 3 moves | 7951.8 | 2674 | 6.4 |
