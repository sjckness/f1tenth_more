# Screenshot e output da fare (per Andreas)

Il README di root cita queste immagini e questi blocchi di output, ma non si
possono produrre senza Isaac a schermo, senza la macchina o senza sudo. Ogni
voce dice il nome del file, cosa inquadrare, quale comando lanciare prima e cosa
deve essere visibile. Formato: PNG sotto 300 KB in `docs/readme/img/` (ridurre
a 1280 px di larghezza; il README li mostra a quella dimensione o meno).

Quando una voce è fatta: salvare il file, togliere la riga
`TODO(andreas)` corrispondente dal README, spuntare qui.

## Immagini

- [ ] **`img/isaac_base_room.png`** (README, Percorso B, passo 1)
  - Prima: `scripts/sim/sim_isaac.sh all --scene base_room --gui`, attendere che
    Isaac pubblichi `/clock` (20-70 s) e che lo stack sia su.
  - Inquadrare: la finestra di Isaac Sim con la scena `base_room` intera e l'auto
    visibile al punto di partenza (layout `campaign`).
  - Visibile: l'auto, i muri della stanza, gli ostacoli del layout.

- [ ] **`img/foxglove_sim.png`** (README, Percorso B, passo 3, e sezione Foxglove)
  - Prima: lo stack in sim come sopra, Foxglove su `ws://localhost:8765`, layout
    `docs/readme/foxglove_layout.json` importato; poi la missione
    `drive_test_straight_2m.json` caricata e avviata (README, "Your first mission").
  - Inquadrare: tutta la finestra di Foxglove a missione in corso.
  - Pannelli visibili: 3D con `/viz/scan` colorato, `/slam/map`,
    `/viz/mpc/corridor_markers` (le due pareti del corridoio e la centerline);
    immagine `/viz/camera/image_annotated/compressed`; immagine
    `/viz/costmap/visualization/compressed`; `/mission/status` con
    `state: RUNNING`; il plot di `/viz/drive` che sale a circa 0.4 m/s.

- [ ] **`img/foxglove_car.png`** (README, Percorso C, passo 4)
  - Prima: `scripts/orin/container_up.sh`, `scripts/orin/stack_live.sh`, Foxglove
    dal portatile sull'URL che `stack_live.sh` stampa, stesso layout.
  - Inquadrare: Foxglove con l'auto ferma sui cavalletti o a terra, stack idle.
  - Visibile: scan reale nel 3D, immagine della ZED annotata da YOLO (meglio con
    una persona in campo), `/mission/status` con `state: IDLE`, batteria
    `/viz/sensors/core.state.voltage_input` sopra 11 V.

- [ ] **`img/car_photo.png`** (README, "What this is" e Percorso C)
  - Foto dell'auto vista di tre quarti, con didascalie (anche sovrapposte) per:
    Hokuyo, ZED 2, Orin, VESC, batteria, interruttore fisico / ricevente RC.

- [ ] **`img/safety_rc_switch.png`** (README, Percorso C, "Safety first")
  - Foto del trasmettitore RC (o dell'interruttore fisico) in mano, con il
    comando che ferma l'auto indicato. Il README dice "tieni questo in mano":
    lo studente deve riconoscere l'oggetto.

## Layout Foxglove

- [ ] **Verificare `docs/readme/foxglove_layout.json`.** È scritto a mano dai topic
  reali (whitelist `foxglove_topic_whitelist` in `stack_params.yaml`, relay in
  `f1tenth_bringup/config/viz_relays.yaml`), non esportato da Foxglove: importarlo
  (Layouts -> Import from file) con lo stack in sim e controllare che ogni
  pannello si popoli. Se un pannello resta vuoto o Foxglove rifiuta il file:
  esportare il proprio layout e sostituire il file.
- [ ] **Predizione MPC.** L'orizzonte predetto di `mpc_corr` non passa dal bridge
  come path: sta in `/mpc/solver_status` (`MpcSolverStatus`, fuori whitelist) e in
  `/mpc/status` (JSON). Il layout mostra quindi solo il corridoio
  (`/viz/mpc/corridor_markers`). Se serve vederla in 3D: un relay `/viz/...` che
  la pubblichi come `nav_msgs/Path` o `MarkerArray` (modifica al codice, fuori da
  questo lavoro).
- [ ] **Planner RRT e p2p.** `/planner/path`, `/planner/markers` e
  `/planner/status` (`f1tenth_planners`) non sono nella whitelist del bridge:
  con `planner_controller_mode:=corridor_rrt` o `p2p_geometric` non si vedono in
  Foxglove. `foxglove_raw_debug:=true` li aprirebbe, ma è un argomento del solo
  `foxglove_bridge.launch.py`: `supervisor_bringup.launch.py` non lo dichiara e
  il supervisor inoltra ai componenti solo gli argomenti di `components.yaml`.
  Decidere se aggiungerli alla whitelist.

## Output nel README da incollare

Blocchi `TODO(andreas): incollare output` nel README (non simulati: servono la
macchina, Isaac o sudo):

- [ ] Percorso A, `rosdep install`: output reale su una macchina pulita (su linus
  servono sudo e la password; `rosdep check` del 2026-12-10 elenca 6 pacchetti
  apt mancanti, vedi `docs/setup/lab_machines.md`).
- [ ] Percorso B, `scripts/sim/sim_isaac.sh all --scene base_room`: le ultime righe
  quando lo stack è pronto. Su linus `~/isaac_ws` non esiste (2026-12-10), quindi
  Isaac non parte senza interventi e `tools/e2e_test.sh` non è stato eseguito.
- [ ] Percorso B, `tools/e2e_test.sh`: il riepilogo finale (atteso: 9/9 PASS).
- [ ] Percorso C, `scripts/orin/preflight.sh`, `container_up.sh`, `stack_live.sh`,
  `stack_stop.sh`, `container_down.sh`: l'output di un giro reale sull'auto.
- [ ] "Your first mission": `ros2 service call ... load_mission` / `start_mission`
  e `/mission/status` durante e dopo la missione (in sim va bene).
