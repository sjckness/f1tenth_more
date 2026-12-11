---
id: 2026-12-11_office-v2-feasibility
title: "Office v2 in Isaac: fattibilità del mondo e delle missioni lunghe (5, 7, 10 mosse)"
area: simulation
date: 2026-12-11
tags: [isaac, office-world, missions, llm, doors, layout, feasibility]
modules: {llm: "0.1.0", f1tenth_behavior: "0.1.0", mpc_controller: "0.1.0", f1tenth_planners: "0.1.0", f1tenth_costmap: "0.1.0", f1tenth_perception: "0.1.0", f1tenth_params: "0.2.0", f1tenth_sim: "0.1.0"}
branch: "office-v2-plan"
commit: "5388fe89"
status: open
hypothesis: "Con la percezione di oggi e un mondo disegnato apposta, lo stack può fare missioni LLM di 5, 7 e 10 mosse da circa un minuto"
result: "Geometria: 15 missioni su 15 fattibili nel layout proposto (6 L5, 5 L7, 4 L10), 8 senza porte. Con lo stack di oggi ne restano esprimibili 4 L5, 3 L7 e 0 L10 (main non traduce le porte e ammette 8 fasi). Tradotte bene dal LLM: 0 su 15; 18 traduzioni su 45 sono accettate ma sbagliate nelle mosse. Frasi semplici sicure fino a 3 mosse."
decision: "Costruire office v2 generandolo da layout.yaml (opzione c), circa 16 ore; prima, o in parallelo, rendere affidabile la traduzione (comando spezzato in frasi), altrimenti il mondo non ha missioni da misurare. Partire con le missioni senza porte."
raw_data: "Nessun dato grezzo: niente Isaac, niente bag. Tutto il calcolato è in data/. Le risposte grezze del LLM sono in data/translation.json."
---
# Office v2 in Isaac: fattibilità e piano

Solo studio. Lo stack non è cambiato e la scena non è stata costruita.
La pianta interattiva è [office_v2_plan.html](office_v2_plan.html): si apre nel browser.

![Pianta di office v2 con la missione L10-2](figures/pianta.png)

## In breve

- **Mondo: generarlo da una spec** (opzione c), circa 16 ore. È l'unico modo di avere le misure che servono all'auto: corridoi da almeno 2,9 m, porte con lo spazio per girare, un muro dove si svolta.
- **La geometria regge**: 15 missioni su 15, durata 35-73 s.
- **Con lo stack di oggi restano 4 L5, 3 L7 e nessuna L10**: su main le porte non si possono dire e un comando ha al massimo 8 mosse.
- **Il blocco vero è la traduzione**: su main nessuna delle 15 frasi arriva giusta. Peggio, 18 volte su 45 il piano viene accettato con mosse sbagliate.
- **Consiglio**: sistemare la traduzione prima del mondo, o insieme. E partire dalle missioni senza porte (nell'ultimo batch le porte sono riuscite 5 volte su 235).

## Setup

- Stack letto: `origin/main` a `5388fe89`. Le righe citate sotto sono di quel commit, salvo indicazione.
- Simulatore letto: tag `archive/work-planner-modes-hil-20261119` (sotto: **tag hil**). `main` non contiene `sim/`.
- Traduzione: linus, lo stesso modello dell'auto (Qwen2.5-3B q5_k_m, sha256 `2c63dde5…`, quello di `llm/config/models.yaml`) e lo stesso commit di llama-server (42532af). GPU RTX 3080 via Vulkan; sull'Orin è CUDA.

Quattro premesse del prompt non tornano con il codice:

| il prompt dice | il codice dice |
|---|---|
| tre report su `origin/main` | `office-feasible-tests` non è su main: sta solo in `origin/work/office-feasible-tests` |
| il planner traduce le porte | **su main no**: `porta` va in `unsupported` (`planner_system_prompt.v2.it.txt:83`). Il prompt con le porte è solo nel tag hil e in `origin/jazzy-doors-llm` |
| missioni da 10 mosse | l'intento ne ammette **al massimo 8** (`schemas/intent_v1.json:16`, prompt riga 32), su entrambe le linee |
| `gap_min` 0,5 m (report 13/11) | oggi **0,6 m** e **1,1 m** per la persona: si è aggiunto il muso del solver oltre il paraurti (`object_geometry.py:156-199`) |

## Metodo

```bash
D=docs/analysis/simulation/2026-12-11_office-v2-feasibility
python3 sim/isaac/tools/office_missions.py --spec $D/layout.yaml --missions $D/missions.yaml --json $D/data > $D/data/report.txt
python3 sim/isaac/tools/office_spec_html.py $D/data $D/office_v2_plan.html
```

`office_missions.py` è quello del 13/11, ripreso dal tag hil. Ora accetta anche una spec di layout (`--spec`, modulo `office_spec.py`).
Sull'SDF del vecchio office dà gli stessi cinque verdetti del 13/11 (M-C no, gli altri sì).

Cosa è cambiato rispetto al 13/11:

- **Numeri aggiornati** a main di oggi.
- **`turn` come funziona davvero**: parte solo davanti a un muro, quindi «gira a destra» davanti a un'apertura prosegue dritto.
- **Dubins dello stack**: `enter_door` usa `behaviours/dubins.py` importato, non una copia.
- **Quattro scenari per missione**: nominale, svolta che parte 0,45 m tardi, odometria corta, odometria lunga. Un verdetto 3/4 vuol dire fragile.
- **Un difetto corretto**: la linea di vista ignorava l'ultimo 15 % della distanza. A 7 m sono 1,05 m, e un muro lì in mezzo non si vedeva.

Cosa il metodo **non** dice: se YOLO vede davvero il landmark nella scena resa, e se la porta riesce. La geometria è ottimista sulle porte (sezione 2).

## 1. Vocabolario di oggi

Mosse che il LLM può emettere su main: `straight`, `turn`, `go_to` (`intent_v1.json`). In più `enter_door` sul tag hil.

| riferimento | punto di svolta | arrivo intermedio | arrivo finale | perché |
|---|---|---|---|---|
| muro davanti | **sì, l'unico** | sì | sì | la svolta parte a 3,28 m (sinistra) o 3,35 m (destra) dal muro: `k_safety` 1,5 × R_min × π/2 + margine 0,7 + anticipo 0,4 (`stack_params.yaml:1438-1439, 1471-1478`) |
| distanza in metri | no | sì | sì | letta da `/odom` (`check_stop_condition.py:4-14`) |
| angolo | no | no | no | il LLM emette solo svolte di 90° (`plan_translate.py:563`) |
| oggetto (`go_to`) | no | **solo con una distanza detta** | sì | si ferma a 0,6 m (1,1 m da una persona) e davanti ha l'oggetto: un «dritto» dopo fallisce. Con «stop two meters from it» e un muro dietro, la svolta parte |
| porta sinistra/destra | no | sì | sì | l'auto finisce 0,6-0,8 m oltre la soglia (`enter_door.py:170, 184`). Non traducibile su main |

L'esempio da verificare del prompt è confermato. `go_to` come arrivo intermedio funziona solo nel disegno «landmark contro il muro di fondo, fermati a 2 metri». Office v2 è costruito così.

**Oggetti che YOLO riconosce.** Prova su 41 miniature di asset NVIDIA rimpicciolite come le vedrebbe la camera (640×360, fx 262,4; tag hil `sensors.yaml:20-24`). Modello `yolo26s-seg`, confidenza ≥ 0,3, dati in [yolo_thumb.json](data/yolo_thumb.json). È indicativa: le miniature non hanno contesto.

| classe | asset da usare | portata | da evitare |
|---|---|---|---|
| persona | qualunque di `People/Characters` | 10 m (0,52-0,90) | – |
| sedia | `sedie_chair`, `dellwood_diningchair` (SimReady), `Danny` | 7 m (0,63-0,80) | `Caprice_A` mai vista; `Cooper`, `Rave`, `Reginald` ≤ 3 m |
| divano | `Dellwood_Sofa` | 4 m (0,71) | `crestwood_sofa` SimReady → «suitcase» |
| frigorifero | – | 2 m | – |
| pianta | – | ≤ 4 m, debole | **`Plant_02` a 7-10 m diventa «person»**: `go_to person` andrebbe dalla pianta |
| tavolo, scrivania | – | – | letti come «bench» |

**Non riconosce**: corridoi, stanze, aperture, ordinali («la seconda porta»), «passa accanto a X», «gira a X», vetro, porte chiuse.

## 2. Vincoli in numeri

| vincolo | valore | fonte |
|---|---|---|
| velocità reale | 0,40-0,43 m/s con comando 0,4-0,5 | report `2026-10-21_speed-gap`; limiti in `stack_params.yaml:1589, 1598` |
| un minuto | 19-22 m con 3-4 svolte (7,4 s l'una) | calcolo in `verdicts.json` |
| raggio minimo | 0,923 m sx, 0,955 m dx; Dubins porte × 1,1 ≈ 1,05 m | `stack_params.yaml:1438-1439`, `enter_door.py:164` |
| arco di una svolta | 2,2 m; l'auto chiude circa 2,4 m dal muro di fronte | 1,5 × R_min × π/2 |
| **larghezza minima di un corridoio in cui svoltare** | **circa 2,9 m con `corridor_mpc`** (default, riga 120); 1,3-2,4 m con `corridor_rrt` di `campaign3-rrt`, che svolta a 1,65 m | calcolo; CHANGELOG `f1tenth_planners` 0.2.0 su `campaign3-rrt` |
| spazio per passare una persona | 1,18 m da un lato | `stack_params.yaml:481, 2592, 2597`, report `2026-11-13_office-missions` |
| corridoio per passare una persona al centro | 2,9 m | 2 × (1,18 + 0,25) |
| porte rilevabili | 0,7-1,4 m nominali, 0,6-1,5 m al limite | `stack_params.yaml:4173-4177, 4251-4255` |
| porta confermata | 3 avvistamenti da punti distanti ≥ 1 m | `stack_params.yaml:4230-4237` |
| spazio laterale per prendere una porta di fianco | ≥ 1,55 m dal piano della porta (raggio 1,05 + pre-punto 0,5), e ≥ 1,05 m prima | `enter_door.py:164-165` |
| luce | landmark entro 5 m da una luce | report `2026-11-13_office-missions` |

**Porte: la geometria non basta.** Nel batch del 23/11 sono riusciti 5 run su 235 volati, e 18 dei 23 «porta presa» erano falsi. Le pose avevano una rincorsa valida sulla carta. Il primo errore (`door_needs_steered_reverse`, 96 run) non si spiega con la sola rincorsa, lo dice lo stesso report. Quindi «fattibile» per una missione con porte è una condizione necessaria, non una previsione.

**Svolte: su main c'è un difetto già risolto altrove.** Con `corridor_mpc` una svolta di 90° si assesta a 88-89° e la mossa prosegue dritta per metri. È corretto in `f1tenth_behavior` 0.3.0, che sta su `campaign3-rrt` e non su main. La suite va girata su quella linea.

**Deriva.** L'odometria sbaglia il 2,9 % (0,28 m su 9,70 m, report `2026-10-04_gazebo-harmonic-port`); ad anello aperto 0,44 m su 10 m (report `2026-11-12_office-hydra-run`). Su 30 m sarebbero 0,9-1,3 m. Ma pesa poco sulle missioni: ogni svolta si riaggancia al muro, ogni `go_to` all'oggetto, e i metri contano da inizio mossa. Il tratto cieco più lungo è di 4 m, cioè 0,12-0,18 m di errore.

## 3. Scelta del mondo

Asset verificati elencando il bucket pubblico NVIDIA (`omniverse-content-production`, pacchetto Isaac 5.1). Tutti esistono; i pesi sono misurati.

| | (a) estendere l'office Husarion | (b) office NVIDIA pronto | **(c) generato da spec** |
|---|---|---|---|
| asset | SDF attuale, 573 m² | `Isaac/Environments/Office/office.usd` (740 MB), `Hospital/hospital.usd` (1,1 GB) | muri generati + arredi NVIDIA e SimReady (1032 oggetti in `simready_content/common_assets/props/`) |
| realismo | basso | **alto** | medio-alto: materiali e luci RTX sì, dettaglio minore |
| controllo sulla geometria | basso: 23 varchi reali, 11 nella banda del rilevatore (`office-feasible-tests`) | nessuno: porte chiuse, telaio ≈ 0,9 m netti | **totale** |
| etichette e ground truth | solo muro/pavimento/vetro/porta; mobili muti | nessuna, da scrivere per nome dei prim | **automatiche dalla spec** |
| verdetti con `office_missions.py` | sì | no: servirebbe un lettore USD | **sì, già fatto qui** |
| peso | 210 mila triangoli, 99 modelli; RTF 1,00 sulla work (report `2026-11-13_hil-windows-wsl`) | 5,6 GB di VRAM su linus, RTF 0,72-0,77 con lo stack collegato (report `2026-10-16_sim-next-isaac`, causa le immagini non il mondo) | meno: 243 m², una ventina di arredi; non misurato |
| allineato a Gazebo | sì | no | sì: lo stesso YAML può generare l'SDF |
| ore | 8-10, e i limiti restano | 6-8, più il rischio porte | **circa 16** |

**Raccomandazione: (c).** Le missioni lunghe vivono di centimetri: corridoi ≥ 2,9 m, 1,55 m a lato delle porte, muri a fine corridoio. Né (a) né (b) lasciano scegliere queste misure. Il realismo si recupera usando i pezzi dell'office NVIDIA come arredo.

La banda dell'HIL non cambia: dipende dalla camera, non dal mondo.

**Due modi, scelti da config** (`modes:` in `layout.yaml`):

- `base`: muri opachi, luce piena (dome 400 + sfere 30000, come `office.yaml` nel tag hil).
- `real`: vetro su tre pareti (lounge, cucina, divisorio A/B), pavimento lucido, luce ridotta. Misura quanto perde la percezione. In Isaac il LiDAR PhysX vede il vetro come un muro, il LiDAR vero no: per misurare anche quello va tolto il collider ai vetri.

## 4. Layout

La spec è [layout.yaml](layout.yaml). 243 m² liberi, 5 stanze chiuse, 2 zone aperte, un anello di corridoi.

- **Anello** 14 × 10,3 m, corridoi da 2,98 m netti. Intorno al blocco centrale con gli uffici A e B.
- **Secondo anello** attraverso la lounge: si cambia stanza senza porte.
- **7 porte** da 1,0-1,1 m. Tre sono sullo stesso muro (N1, N2, N3): servono agli ordinali futuri. A e B hanno due porte allineate, quindi si attraversano dritti.
- **Passaggi larghi** ≥ 2,6 m verso lounge e cucina: sopra 1,5 m il rilevatore non li scambia per porte.
- **Landmark ai punti di svolta**: sedia a fine corridoio S, sedia a fine N, divano a fine E, divano in lounge. Un solo esemplare per zona.
- **Duplicati voluti**: due sedie in N2, due in lounge.
- **19 luci**: nessun punto del pavimento oltre 5 m.
- **17 pose** di partenza, tutte con almeno 0,6 m liberi. Il controllo è geometrico: le 6 pose che il 23/11 hanno rotto PhysX vanno capite in Isaac.
- **Persone**: per missione, in `missions.yaml`.

Lo strumento controlla anche i falsi varchi: spazi tra mobili che il LiDAR leggerebbe come porta. La prima versione ne aveva due, questa zero.

## 5. Missioni

Le frasi e le catene sono in [missions.yaml](missions.yaml), i passi in [report.txt](data/report.txt), il JSON atteso per ognuna in [verdicts.json](data/verdicts.json) e nella pianta.

Quindici missioni: 6 L5, 5 L7, 4 L10. La geometria le promuove **tutte**. Otto sono senza porte.

| id | m | s | geometria | porte | LLM, main | LLM, con porte | mossa più a rischio |
|---|---|---|---|---|---|---|---|
| L5-1 | 14,4 | 46 | sì (4/4) | – | sbagliata (3/5) | sbagliata (3/5) | 2ª svolta, dopo 4,5 m |
| L5-2 | 11,2 | 35 | sì (4/4) | – | rifiutata (4/5) | sbagliata (4/5) | svolta in lounge |
| L5-3 | 12,3 | 41 | sì (4/4) | – | soglia sbagliata (5/5) | soglia sbagliata (5/5) | sedia cercata fino a 7 m, al limite |
| L5-4 | 14,0 | 41 | sì (4/4) | 1 | sbagliata (1/5) | sbagliata (3/5) | porta, poi uscita dritta da A |
| L5-5 | 12,8 | 38 | sì (3/4) | 1 | rifiutata (2/5) | sbagliata (4/5) | porta N2, raggio al limite |
| L5-6 | 13,6 | 41 | sì (4/4) | – | rifiutata (4/5) | giusta (5/5) | passare la persona ferma |
| L7-1 | 17,7 | 52 | sì (4/4) | – | sbagliata (6/7) | sbagliata (6/7) | svolta nel passaggio della lounge |
| L7-2 | 15,8 | 51 | sì (4/4) | – | sbagliata (5/7) | sbagliata (4/7) | svolta nel passaggio della cucina |
| L7-3 | 19,3 | 55 | sì (3/4) | 2 | sbagliata (3/7) | sbagliata (5/7) | due porte |
| L7-4 | 17,6 | 54 | sì (3/4) | 1 | sbagliata (3/7) | sbagliata (5/7) | porta N2; due sedie uguali |
| L7-5 | 18,7 | 55 | sì (4/4) | – | rifiutata (5/7) | rifiutata (3/7) | divano visto solo a 4 m; persona che cammina |
| L10-1 | 22,6 | 69 | sì (4/4) | – | rifiutata (6/10) | rifiutata (4/10) | cinque svolte |
| L10-2 | 25,3 | 73 | sì (4/4) | 2 | chiede conferma (1/10) | rifiutata (10/10) | due porte, due uscite dritte |
| L10-3 | 24,5 | 71 | sì (4/4) | 2 | rifiutata (8/10) | rifiutata (10/10) | due porte, due uscite dritte |
| L10-4 | 21,5 | 67 | sì (3/4) | 2 | rifiutata (8/10) | rifiutata (7/10) | svolta subito dopo una porta; persona ferma |

«3/4» vuol dire che uno dei quattro scenari la boccia. Le colonne LLM sono spiegate nella sezione 6.

Varianti chieste: persona ferma non nominata (L5-6, L10-4), persona in cammino (L7-5), landmark duplicato (L5-5, L7-4, L10-4). Stanze attraversate: A e B in L10-2 e L10-3, B e N2 in L10-4. L10-1 attraversa solo la lounge: è la L10 senza porte.

Le durate sono stime: metri / 0,43 m/s, 7,4 s per svolta, 1,5 s per fermata. Superano l'obiettivo (30/45/60 s) di 5-16 s per le L5, 6-10 s per le L7, 7-13 s per le L10: ogni svolta ne costa 7.

Sette candidate scartate, naturali da dire ma fuori portata:

| id | cosa chiede | dove si rompe |
|---|---|---|
| X1 | porta a destra dopo averne superata una | `side_of` guarda solo destra/sinistra (`enter_door.py:327-334`): sceglie la porta già passata, a −135° |
| X2 | «go to the chair, turn left» senza distanza | `go_to` si ferma a 0,6 m, il muro è a 1,25 m: la svolta non ci sta |
| X3 | «go to the person, then walk past them» | la persona è sulla traiettoria; sull'auto il 23/11 0 su 4 |
| X4 | «the second door on the left» | prende la prima |
| X5 | «turn right at the first corridor» | nessun muro davanti: tira dritto fino in lounge |
| X6 | «turn left at the couch» | un oggetto non è un punto di svolta |
| X7 | «leave the room» | nessuna inversione di marcia |

**Con `corridor_rrt`** (la linea dell'auto) solo 3 missioni su 15 restano fattibili con questo layout. La svolta parte a 1,65 m dal muro, e i divani e le sedie contro quel muro sporgono 0,6-0,8 m: l'arco li tocca. Se la suite gira in RRT, i landmark di fine corridoio vanno arretrati in una nicchia.

## 6. Traduzione

Prova: `llm_planner_node --dry-run` su 22 frasi (15 missioni + 7 scartate), 3 ripetizioni, due configurazioni. Totale 132 traduzioni. Le tre ripetizioni sono sempre identiche (temperatura 0), quindi conta la frase, non la fortuna.

- **main**: il planner di oggi, senza porte.
- **con porte**: il planner del tag hil, che ha già il prompt delle porte. Codice esistente, niente di nuovo.

| | main: `plan_ok` | main: giuste | main: mosse giuste | con porte: `plan_ok` | con porte: giuste | con porte: mosse giuste |
|---|---|---|---|---|---|---|
| L5 (18 prove) | 9 | **0** | 57/90 | 18 | **3** | 72/90 |
| L7 (15) | 12 | **0** | 66/105 | 12 | **0** | 69/105 |
| L10 (12) | 3 | **0** | 69/120 | 0 | **0** | 93/120 |

«Giusta» = stesse mosse, stesso ordine, stesse soglie, niente in più.

Gli script della prova sono in `data/scripts/`, come sono stati usati: i percorsi sono quelli della sessione e vanno cambiati per rifarla.

**`plan_ok` non vuol dire tradotta bene.** È il dato più importante. Su main 24 traduzioni su 45 sono accettate e nessuna è giusta: 18 sono sbagliate nelle mosse, 3 nelle soglie, 3 chiedono conferma. Le 18 partirebbero senza un avviso. Esempio, L5-4: «enter the door on your left» sparisce e restano «dritto al muro, vai dalla sedia».

**Dove crolla.** Dipende dalla lunghezza **e** da come è detta la frase. Ho provato catene semplici («go straight to the wall, turn left, …»), 3 per lunghezza e per lingua, su main; contano le mosse, non le soglie:

| mosse | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 10 |
|---|---|---|---|---|---|---|---|---|
| inglese, mosse giuste | 3/3 | 3/3 | 2/3 | 2/3 | 2/3 | 1/3 | 2/3 | 0/3 |
| italiano, mosse giuste | 3/3 | 3/3 | 3/3 | 3/3 | 2/3 | 2/3 | 1/3 | 0/3 |

- Frasi semplici: sicure **fino a 3 mosse**, incerte da 4 a 8, zero a 10.
- Frasi naturali come quelle della suite: già a 5 mosse 0 missioni su 6 su main, 1 su 6 con le porte.
- A 10 mosse interviene anche lo schema. **L10-2 e L10-3, con le porte, vengono tradotte perfette (10/10) e scartate solo perché superano le 8 fasi.**

Errori tipici: `go_to wall` al posto di «dritto al muro» (lo schema la rifiuta), porta che diventa svolta, «two meters from the chair» letto come due metri dal muro, muro a 1,0 o 2,0 m prima di una svolta invece di 3,0.

**Tempo e contesto.** Non sono il problema. Mediana 0,4 s (main) e 3,2 s (con porte) su linus; sull'Orin non misurato. Nessun prompt troncato. Ma il margine è poco: il prompt di main è 2538 token (il commento in `models.yaml` dice 2430) e il massimo visto è 4032 su 4096. Due risposte a 10 mosse sono andate in loop fino al tetto di generazione (1184 token).

**Rimedi, misurati senza toccare il codice:**

| rimedio | esito |
|---|---|
| spezzare il comando in pezzi da 2-4 mosse (9 missioni L7 e L10, 22 pezzi, con porte) | mosse giuste 72/75; pezzi giusti 14/22, 18/22 a meno delle soglie. Missioni intere giuste: 2/9, **5/9 a meno delle soglie** |
| stesso comando in italiano, con porte | L5 2/6 giuste (4/6 a meno delle soglie), L7 2/5, L10 0/4. Meglio dell'inglese: il prompt è in italiano |

Rimedi proposti, in ordine:

1. **Spezzare il comando** prima del LLM, una frase alla volta, e concatenare.
2. **Regola nel traduttore**: muro prima di una svolta almeno a 3,0 m. Oggi lo fa solo se la soglia manca (`plan_translate.py:438-442`). Da sola corregge le 4 soglie sbagliate su 22 pezzi (3 erano a 1,0 m: lì l'auto tocca il muro).
3. **`maxItems` da 8 a 12**: recupera subito L10-2 e L10-3.
4. **Accettare `go_to wall`** come «dritto al muro»: causa 3 dei 4 rifiuti di main su L5 e L7.
5. Modello più grande: solo se 1-4 non bastano. Non provato.

## 7. Cosa manca allo stack

In ordine di impatto. Le ore sono stime.

| # | estensione | ore | cosa sblocca |
|---|---|---|---|
| 1 | **Traduzione affidabile**: spezzare il comando in frasi, tradurle una alla volta, concatenare; `maxItems` da 8 a 12; una risposta che perde mosse va rifiutata, non eseguita | 6-8 | tutte le 15: oggi nessuna arriva intera |
| 2 | **Porte**: portare su main prompt, schema e settore 15-135° (il codice è nel tag hil), scartare la porta già passata, verdetto di `enter_door` sulla traiettoria che taglia la soglia | 8-10 | 7 delle 15, più X1. Senza il verdetto non si può misurare niente |
| 3 | **`go_to` come arrivo intermedio**: distanza di 2 m di default se segue una svolta; aggirare l'oggetto se segue un «dritto» | 4-6 | X2, X3; e le frasi diventano naturali |
| 4 | Portare su main la svolta che finisce a 88-89° (`f1tenth_behavior` 0.3.0) | 0,5 | tutte le missioni con svolte, su main |
| 5 | Eventi LiDAR `opening_left/right` e `corridor_end` | 12-16 | X5; svolte senza muro davanti |
| 6 | «Turn at <object>» | 6-8 | X6 (insieme a 5) |
| 7 | Porta ordinale | 3-4 | X4 (dopo 2) |
| 8 | Inversione di marcia in stanza | 8-12 | X7 |
| 9 | Riaggancio contro la deriva | 8 | nessuna: pesa 0,2 m (sezione 2) |

## 8. Piano

| fase | dove | ore | esito |
|---|---|---|---|
| 1. Generatore `layout.yaml` → USD, `map_geo`, etichette, ground truth | linus (usd-core) | 8 | stage che si apre |
| 2. Arredi, materiali, luci, due modi; pose provate una per una (PhysX) | work | 6 | mondo pronto |
| 3. Misura: RTF, VRAM, portata YOLO per landmark in `base` e `real` | work | 2 | tabella al posto delle miniature |
| **Mondo** | | **16** | |
| 4. Traduzione affidabile (estensione 1) | linus | 6-8 | ≥ 80 % delle missioni tradotte bene, stesso test della sezione 6 |
| 5. Runner della suite: persone, pose, verdetto da ground truth per mossa | linus + work | 6 | un comando per la campagna |
| 6. Pilota: L5 e L7 senza porte, 5 ripetizioni | work + Orin | 3 + 1 di macchina | primo numero vero |
| 7. Porte (estensione 2), poi L10 | linus + work | 8-10 | |

L'SDF per Gazebo dalla stessa spec costa altre 3 ore: solo se serve.

**Dove decide Andreas**

1. Mondo (c) generato, oppure (b) NVIDIA se il realismo conta più delle porte.
2. Su quale linea gira la suite: main, o `campaign3-rrt` (ha la svolta corretta, ma in RRT il layout va ritoccato).
3. Se la traduzione viene prima del mondo. Consiglio di sì: senza, il mondo non ha missioni da misurare.
4. Se le L10 si accettano come due comandi consecutivi.

## Conclusioni

- Il mondo non è il collo di bottiglia. Lo è la catena frase → piano, che oggi regge 3 mosse semplici.
- Una traduzione sbagliata non si vede: `plan_ok` va sostituito con un controllo che confronti mosse chieste e mosse prodotte.
- Il vincolo più forte sul mondo non è la percezione ma la svolta: parte solo davanti a un muro, quindi ogni punto di svolta deve averne uno.
- Anche con la traduzione a posto, aspettarsi poco sulle lunghe: sull'auto una missione da 3 mosse riesce 7 volte su 10 (`f1tenth_behavior` 0.4.0, `campaign3-rrt`). Se le mosse fossero indipendenti sarebbero circa 55 % a 5, 43 % a 7, 30 % a 10, senza contare le porte.

## Prossimi passi

- Decisioni 1-4 qui sopra.
- Fase 1 (generatore) e fase 4 (traduzione): sono indipendenti, si possono fare in parallelo.
