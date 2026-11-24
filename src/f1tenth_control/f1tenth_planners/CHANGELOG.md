# Changelog: `f1tenth_planners`

Tutte le modifiche rilevanti di questo modulo (`src/f1tenth_control/f1tenth_planners`).

Formato [Keep a Changelog 1.1.0](https://keepachangelog.com/it-IT/1.1.0/), versioni
[SemVer](https://semver.org/lang/it/): MAJOR rompe un'interfaccia usata da altri (topic, servizio,
messaggio, parametro), MINOR aggiunge una funzione o cambia un comportamento, PATCH corregge.
Ogni bump di `<version>` in `package.xml` ha la sua voce qui, nello stesso commit. Una voce può citare
l'analisi che la sostiene: `Evidence: docs/analysis/<area>/<id>/report.md`.

## [Unreleased]

## [0.2.0] - 2026-11-24

### Fixed
- `corridor_rrt` + `wall_turn`: l'auto si fermava a ~2.45 m dal muro e non girava mai. Il target
  rolling di un move drive sta `rrt_corridor_length_drive_m` (3 m) avanti: con il muro più vicino di
  così è dentro o dietro il muro, RRT* non trova percorso e l'auto resta ferma prima del trigger della
  svolta (`R_min + corr_wall_turn_safety_margin_m` = 1.65 m dal paraurti). Campagna 3, 2026-11-24:
  4 tentativi su 4 (3 la missione di corridor_rrt, 1 `turn_90_left`), oltre 250 "no path" di fila per
  tentativo; dal secondo l'auto, già sotto i 3 m, non si muoveva più.
  Ora un target **non terminale** (rolling) arretra sempre, qualunque sia `rrt_target_retreat`, che
  resta per i target terminali (default `false`).
- `retreat_goal()` cammina la centerline **dall'auto in avanti** e si ferma al primo campione
  bloccato. Prima camminava dall'estremo lontano all'indietro e prendeva il primo punto libero: un
  target passato oltre un muro è di nuovo libero dietro di esso (un wall track è un segmento con una
  clearance, non un solido), e veniva restituito quello, irraggiungibile anche per il retry. Con il
  flag acceso l'auto partita a 2.0 m dal muro restava ferma lo stesso.
- Il punto arretrato è tirato indietro di `base_front_x` lungo la centerline: la clearance si
  controlla in `base_link`, e senza questo un drive dritto verso un muro portava il paraurti a
  contatto.

### Changed
- `wall_turn` (`DriveMove`), anche in `p2p_geometric`: dopo il commit il move segue la retta che
  esce dalla fine di un arco a `R_min` dalla posa del commit, lungo la nuova direzione (il cerchio di
  `TurnMove`), invece della nuova direzione da dove si trova l'auto. Al commit quel punto stava 3 m
  di fianco all'auto, dietro il muro laterale del corridoio finché l'apertura è ancora davanti: con
  un corridoio laterale largo 1.6 m l'auto si fermava al punto di commit.

Il trigger resta `R_min + corr_wall_turn_safety_margin_m` e **non** quello di `mpc_corr`
(`margin + k_safety·R_min·|dpsi| + commit_lead`, 3.35 m per 90°): `mpc_corr` distribuisce la svolta su
~2.2 m di corridoio a smoothstep, l'RRT con pure pursuit gira a `R_min` subito. Nel simulatore
cinematico dei test, con il trigger a 3.35 m l'auto tocca o attraversa il muro laterale (clearance
0.00-0.02 m) con aperture da 2.4 m in giù ogni volta che parte oltre i 3 m; a 1.65 m entra in un corridoio laterale largo 2.4/2.0/1.6/1.3 m con clearance minima della
sagoma 0.78/0.78/0.47/0.20 m, partendo da 5.0, 3.0 e 2.0 m dal muro.

Test: `test_wall_turn_turns_at_the_wall` ora passa il muro anche come wall track (prima solo come
`front_distance`, per cui il planner non lo vedeva e il test non poteva fallire così) ed è
parametrizzato sulla distanza di partenza (5.0, 3.67, 2.45, 2.0 m dal paraurti); con il codice
0.1.0 `corridor_rrt` fallisce a 5.0, 2.45 e 2.0 m. Nuovi test su `retreat_goal` (muro tra auto e
target, lead del paraurti) e sulla retta dopo il commit. **Non ancora provato su macchina né in HIL.**

## [0.1.0] - 2026-11-19

### Added
- `corridor_rrt`: `rrt_target_retreat`. Quando RRT* non trova un percorso verso il target, un solo
  retry verso il punto libero più lontano sulla centerline del corridoio (`retreat_goal()` cammina
  dall'estremo lontano indietro, almeno `rrt_corridor_length_min_m`/2 dall'auto), invece di fermarsi.
  Mai ricorsivo. Il corridoio continua a essere costruito fino al target con il modulo di geometria
  condiviso con `mpc_corr`: si muove solo il punto da raggiungere dentro di esso, e `plan_in_corridor`
  accetta un goal opzionale.

  **OFF per default**, perché cambia cosa fa il modo. Per un target terminale rifiutare di pianificare
  dentro un muro è giusto; per un move DRIVE no, perché quel target è un punto che rotola
  `rrt_corridor_length_drive_m` davanti all'auto e quindi entra in qualunque muro più vicino di così.
  Misurato in `base_room` (muro a 4.61 m per il lidar): senza il flag il planner riesce per 4.1 s, poi
  188 fallimenti consecutivi che bruciano ogni volta tutto `rrt_time_budget_s`, auto parcheggiata a
  2.04 m e missione ABORTED per timeout — riproducibile al millimetro su due run (2.037, 2.038 m). Con
  il flag: un solo fallimento, "target retreated to 2.64 m", COMPLETE a 3.105 m in 6.5 s. Nella scena
  `corridor` non scatta mai (7 piani, 7 risolti): il percorso di default è invariato.

  Costo: un piano fallito fa girare RRT* due volte, quindi il caso peggiore per tick è
  `2 * rrt_time_budget_s`. Si vede nel plan time, da 1.09 ms medi a 12.68 (p95 57.8, max 81.97).

  Provenienza: macchina **work** (`DESKTOP-Q3F81S6`), branch `planner-modes-hil`, commit `3af7d70c`
  del 2026-11-13, portato su `main` con cherry-pick il 2026-11-19 (`archive/work-rrt-p2p-20261119`).
  `Evidence: docs/analysis/mpc-control/2026-11-13_planner-modes-compare/report.md`

### Changed
- Prima versione numerata del modulo (era 0.0.1, mai incrementata): da qui ogni modifica porta un
  bump di versione e una voce in questo file. Nessun'altra modifica al codice rispetto a 0.0.1.
