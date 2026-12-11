# eval — correctness against the answer key

- capture: `/home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/sequential/2026-11-28-50prompts/llama32_3b_instruct`
- key: `/home/alex/f1tenth_ws/src/f1tenth_intelligence/llm/analytics_runs/answer_key/key_3d6989555a72.json`
- commands sha256: `3d6989555a72`
- key sha256: `33d4ebfeaae4` (rulings: ['R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'R7', 'R8'])
- judged: **50** · unjudged: 0 · not in key: 0

| Metric | Value |
|---|---|
| **manoeuvre correct** | **27/50** |
| exact correct | 26/50 |
| failures | {'accepted_wrong': 3, 'refused_wrong': 2, 'wrong_plan': 18} |
| of which interpretive (R6) | 1 |
| blame | {'model': 23} |

| # | Command | Verdict | Failure | Blame | Actual |
|--:|---|---|---|---|---|
| 1 | Avanza dritto per 2 metri e fermati. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall", "thresh": 2.0}]` |
| 2 | Vai avanti fino al muro. | correct | — | model | `[{"mode": "straight", "guard": "wall"}]` |
| 3 | Percorri 5 metri in linea retta, poi fermati. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall", "thresh": 5.0}]` |
| 4 | Vai dritto e fermati a 1 metro dalla parete. | correct | — | model | `[{"mode": "straight", "guard": "wall", "thresh": 1.0}]` |
| 5 | Gira a destra e avanza di 3 metri. | correct | — | model | `[{"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 3.0}]` |
| 6 | Svolta a sinistra, poi vai dritto fino in fondo. | correct | — | model | `[{"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall"}]` |
| 7 | Vai avanti di mezzo metro e gira a destra. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 0.5}]` |
| 8 | Avanza fino alla parete e fermati a ottanta centimetri. | correct | — | model | `[{"mode": "straight", "guard": "wall", "thresh": 0.8}]` |
| 9 | Gira a sinistra e percorri 4 metri. | **wrong** | wrong_plan | model | `[{"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall", "thresh": 4.0}]` |
| 10 | Prosegui dritto per 6 metri, poi svolta a sinistra. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall", "thresh": 6.0}, {"mode": "turn", "dir": "left"}]` |
| 11 | Vai dritto e gira a destra alla parete. | correct | — | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}]` |
| 12 | Prosegui avanti, svolta a sinistra al muro e avanza di 3 metri. | correct | — | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "distance", "thresh": 3.0}]` |
| 13 | Avanza di 2 metri, gira a destra, percorri altri 4 metri e gira a sinistra. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 4.0}, {"mode": "turn", "dir": "left"}]` |
| 14 | Vai dritto fino al muro, gira a sinistra, avanza 2 metri e fermati alla parete. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 2.0}]` |
| 15 | Svolta a destra, vai dritto per 3 metri, poi gira a destra e avanza di 1 metro. | **wrong** | wrong_plan | model | `[{"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "wall", "thresh": 3.0}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 1.0}]` |
| 16 | Vai avanti per un metro e mezzo, gira a sinistra e prosegui fino al muro. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall"}]` |
| 17 | Percorri 4 metri dritto, poi svolta a sinistra e fermati a un metro dalla parete. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall", "thresh": 4.0}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall", "thresh": 1.0}]` |
| 18 | Gira a sinistra, vai avanti fino al muro, poi gira a destra e avanza 5 metri. | correct | — | model | `[{"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 5.0}]` |
| 19 | Avanza dritto, alla parete gira a sinistra, poi fai altri 2 metri e gira a destra. | correct | — | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "distance", "thresh": 2.0}, {"mode": "turn", "dir": "right"}]` |
| 20 | Vai dritto per 2 metri, gira a sinistra, avanza di 2 metri, gira a sinistra e fermati. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "distance", "thresh": 2.0}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}]` |
| 21 | Vai avanti e fermati prima dell'ostacolo. | correct | — | model | `[{"mode": "straight", "guard": "front_object", "thresh": 1.0}]` |
| 22 | Avanza dritto e fermati a un metro e mezzo dall'ostacolo. | correct | — | model | `[{"mode": "straight", "guard": "front_object", "thresh": 1.5}]` |
| 23 | Prosegui dritto e se c'e' un ostacolo fermati a 2 metri. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "go_to", "target": "front_object", "thresh": 2.0}]` |
| 24 | Vai dritto, fermati a cinquanta centimetri dall'ostacolo, poi gira a destra. | correct | — | model | `[{"mode": "straight", "guard": "front_object", "thresh": 0.5}, {"mode": "turn", "dir": "right"}]` |
| 25 | Avanza dritto, supera l'ostacolo e prosegui fino al muro. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "go_to", "target": "person"}, {"mode": "straight", "guard": "wall"}]` |
| 26 | Vai dritto, aggira l'ostacolo e avanza di altri 5 metri. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "right"}, {"mode": "straight", "guard": "distance", "thresh": 5.0}]` |
| 27 | Oltrepassa l'ostacolo, vai dritto per 3 metri e gira a sinistra. | correct | — | model | `[{"mode": "straight", "guard": "distance", "thresh": 3.0}, {"mode": "turn", "dir": "left"}]` |
| 28 | Vai avanti, supera la scatola e fermati a un metro dalla parete. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "go_to", "target": "scatola", "thresh": 1.0}]` |
| 29 | Fai retromarcia per 2 metri. | correct | — | model | `[{"mode": "reverse", "guard": "distance", "thresh": 2.0}]` |
| 30 | Vai indietro di un metro e poi gira a sinistra. | correct | — | model | `[{"mode": "reverse", "guard": "distance", "thresh": 1.0}, {"mode": "turn", "dir": "left"}]` |
| 31 | Fai la retro di 80 centimetri e fermati. | correct | — | model | `[{"mode": "reverse", "guard": "distance", "thresh": 0.8}]` |
| 32 | Avanza fino al muro, poi fai retromarcia di 1 metro e mezzo. | correct | — | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "reverse", "guard": "distance", "thresh": 1.5}]` |
| 33 | Vai dritto per 3 metri, fermati, poi vai indietro di 2 metri e gira a destra. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall", "thresh": 3.0}, {"mode": "reverse", "guard": "distance", "thresh": 2.0}, {"mode": "turn", "dir": "right"}]` |
| 34 | Fai la retro di 3 metri, gira a sinistra e avanza di 2 metri. | **wrong** | wrong_plan | model | `[{"mode": "reverse", "guard": "distance", "thresh": 3.0}, {"mode": "turn", "dir": "left"}, {"mode": "straight", "guard": "wall", "thresh": 2.0}]` |
| 35 | Avvicinati alla sedia. | **wrong** | refused_wrong | model | `[]` |
| 36 | Vai verso la bottiglia e fermati a trenta centimetri. | correct | — | model | `[{"mode": "go_to", "target": "bottle", "thresh": 0.3}]` |
| 37 | Raggiungi la persona e fermati a un metro. | correct | — | model | `[{"mode": "go_to", "target": "person", "thresh": 1.0}]` |
| 38 | Vai verso il tavolo e poi gira a destra. | correct | — | model | `[{"mode": "go_to", "target": "dining table"}, {"mode": "turn", "dir": "right"}]` |
| 39 | Avvicinati al divano e fermati a 40 centimetri. | correct | — | model | `[{"mode": "go_to", "target": "couch", "thresh": 0.4}]` |
| 40 | Raggiungi lo zaino e poi gira a sinistra. | correct | — | model | `[{"mode": "go_to", "target": "backpack"}, {"mode": "turn", "dir": "left"}]` |
| 41 | Vai verso la bicicletta e fermati a mezzo metro. | correct | — | model | `[{"mode": "go_to", "target": "bicycle", "thresh": 0.5}]` |
| 42 | Avvicinati all'automobile e fermati a 2 metri. | correct | — | model | `[{"mode": "go_to", "target": "car", "thresh": 2.0}]` |
| 43 | Vai dritto fino alla finestra e fermati. | correct | — | model | `[]` |
| 44 | Raggiungi il semaforo. | **wrong** | refused_wrong | model | `[]` |
| 45 | Vai dal mio amico Luca. | correct | — | model | `[]` |
| 46 | Avvicinati alla sedia rossa e fermati a un metro. | **wrong** | accepted_wrong | model | `[{"mode": "go_to", "target": "chair", "thresh": 1.0}]` |
| 47 | Vai verso lo zaino nero. | **wrong** | accepted_wrong | model | `[{"mode": "go_to", "target": "backpack", "thresh": 0.0}]` |
| 48 | Vai dritto fino al muro, poi suona il clacson e gira a sinistra. | **wrong** | wrong_plan | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "turn", "dir": "left"}]` |
| 49 | Gira e avanza un po'. | correct | — | model | `[]` |
| 50 | Vai dritto, poi fai la retro e svolta. | **wrong** | accepted_wrong | model | `[{"mode": "straight", "guard": "wall"}, {"mode": "reverse", "guard": "distance", "thresh": 0.5}, {"mode": "turn", "dir": "left"}]` |
