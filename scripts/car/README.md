# scripts/car: build, deploy e avvio dello stack sull'Orin

Tre comandi da linus, due sull'Orin. Ogni script ha `-h`.

```
linus                                        Orin (shell dell'host, non nel container)
-----                                        -----------------------------------------
scripts/car/build.sh   [COMMIT]              car-container start | stop | status
scripts/car/deploy.sh  [COMMIT]              car-stack start [PROFILO] | stop | restart [PROFILO]
scripts/car/ready.sh   [--profile P]                   | status | profiles
scripts/car/profiles.sh push | diff | list
```

## Flusso

1. **`build.sh`** prepara l'immagine per COMMIT (default HEAD) senza toccare l'auto. Se sull'Orin c'è
   già un'immagine con lo stesso contenuto, la riusa; altrimenti `tools/f1t build` la costruisce
   sull'Orin, con i test e la label `tested`. Facoltativo: `deploy.sh` lo fa da sé.
2. **`deploy.sh`** porta COMMIT sull'Orin, in quest'ordine:
   1. l'immagine, fissata con `tools/f1t deploy` (health check e rollback automatico)
   2. `car-stack`, `car-container` e `car-preflight` in `~/.local/bin`, dallo stesso commit
   3. i profili

   Alla fine verifica che l'Orin coincida con linus. Lo stack non parte.
3. **`ready.sh [--profile P]`** risponde READY o NOT READY: READY se e solo se nessun controllo è
   FAIL. Controlla:
   - il container: sano, con l'immagine giusta
   - gli script dell'Orin, uguali a quelli di COMMIT
   - che non ci sia uno stack già acceso
   - i sensori (ZED su USB3, lidar, VESC)
   - `stack_args` e il profilo: uguale a linus e valido nel container
   - disco e temperatura

   Fa solo letture. Quello che si misura solo con lo stack acceso (frequenze, TF, e-stop, batteria)
   lo verifica `car-stack start`.
4. **Sull'Orin:** `car-stack start test_orin_rrt` avvia lo stack con il profilo e aspetta il READY
   di f1tenth_ctl. `car-stack stop` lo ferma. Il container resta su.

## Profili

Un profilo è `src/f1tenth_bringup/config/profiles/<nome>.yaml`. Sul comando si scrive il nome senza
`.yaml`.

```yaml
launch_arguments:          # argomenti di supervisor_bringup.launch.py (default: stack_params.yaml)
  planner_controller_mode: corridor_rrt
  enable_mission_logger: 'true'
component_args:            # {componente di components.yaml: {argomento del suo launch file: valore}}
  perception: {yolo_backend: engine}
```

- **Regole:** `src/f1tenth_bringup/f1tenth_bringup/launch_profile.py`.
  - Ogni nome che il profilo usa deve esistere, altrimenti lo stack non parte. Prima veniva
    ignorato in silenzio.
  - Gli argomenti che il supervisor imposta da sé (`calibration`, `enable_mission_logger`,
    `planner_controller_mode`, gli `*_impl`) vanno in `launch_arguments`.
  - I valori sono stringhe, mai `on`/`off`/`yes`/`no`.
- **Dove li legge l'Orin:** da `~/.config/f1tenth_car/profiles/`, non dall'immagine. Quella
  cartella è montata in sola lettura nel container e viene riletta a ogni avvio dello stack. Per
  cambiare un profilo:
  1. modificalo su linus e committalo
  2. `scripts/car/profiles.sh push`
  3. sull'Orin, `car-stack restart <nome>`

  Non servono rebuild né riavvio del container. Un commit che cambia solo profili non chiede una
  nuova immagine.
- **Tracciabilità:** lo stack.log registra nome, percorso e sha256 del profilo usato.
  `car-stack status` lo mostra.
- **Come arriva allo stack:** `car-stack start P` scrive in `~/.config/f1tenth_car/stack_args` i
  token `profile:=P profiles_dir:=...` e lascia com'erano gli altri token. Un token in
  `stack_args` vince sul profilo, e `ready.sh` lo segnala come WARN.

## Guida da tastiera e registrazione per Hydra (`teleop_hydra`)

Il profilo `teleop_hydra` serve a guidare a mano e intanto registrare i dati grezzi per Hydra. Il
componente `raw_recorder` (`f1tenth_logger`) registra dall'avvio allo stop dello stack:

- un rosbag2 (mcap) con:
  - l'odometria a tutti i livelli (`/odom`, `/odometry/filtered`, `/ekf_global/odometry/filtered`) e
    i loro ingressi;
  - `/tf`, `/tf_static`;
  - RGB, depth registrata e i due `camera_info` della ZED;
- l'SVO2 della ZED: la coppia stereo grezza HD720 con l'IMU della camera.

Restano spenti mission logger, test_campaign_logger e llama-server. Preset e topic:
`src/f1tenth_logger/config/raw_recorder_presets.yaml`.

```
linus:  scripts/car/deploy.sh                 # serve un'immagine con f1tenth_logger >= 0.2.0
        scripts/car/profiles.sh push
Orin:   car-stack start teleop_hydra
linus:  scripts/car/drive.py                  # tastiera; Invio prende la guida, q esce
Orin:   car-stack stop                        # chiude bag e SVO
```

- **Guida** (`drive.py`): passa dalla Guida del gateway (lane `/teleop`), con le sue regole.
  - Watchdog 250 ms: se la rete si ferma l'auto si ferma, e riparte solo dopo SPAZIO.
  - Velocità 0, oppure da 0.4 a 1.0 m/s; retromarcia fino a 0.4 m/s; sterzo fino a 0.30 rad.
  - Velocità e sterzo restano impostati: non serve tenere premuto.
  - Il tunnel ssh e il token li prepara lo script. `drive.py -h` dà i tasti.
  - L'hard stop LiDAR e la lane di sicurezza del BT vincono sulla tastiera.
  - Non è l'arresto di emergenza: tieni in mano il radiocomando.
- **Dove finiscono i dati**: `raw/<data>_hydra/` dentro l'archivio del container, cioè
  `/scratch/fabiocar/f1tenth_container/archive/raw/` (`--archive separate`) oppure
  `~/f1tenth_archive/raw/` (`--archive shared`). Ogni sessione contiene:
  - `bag/`, il rosbag2, diviso ogni 4 GB;
  - `<sessione>.svo2`;
  - `manifest.json`: stato, dimensioni, modo SVO, immagine, `stack_args`; aggiornato ogni 30 s.

  Fuori da `complete/`, quindi `f1tenth-archive.service` non lo sincronizza: si copia a mano.
- **Disco**: circa 1,5 GB/min di bag più fino a 1,7 GB/min di SVO. Sotto 20 GB liberi il
  recorder non parte, o chiude la sessione in corso.
- **Nuova sessione senza riavviare lo stack** (comando non ancora provato sull'auto):
  `docker exec -e ROS_SUPER_CLIENT=TRUE f1tenth_car /opt/f1tenth_ws/entrypoint.sh ros2 service call /restart_component f1tenth_messages/srv/RestartComponent "{component_name: raw_recorder}"`.
- **Hydra offline**: `ros2 bag play <sessione>/bag` con `pose_source:=stack_tf`. Hydra legge
  `/camera/image_raw`, `/zed2/zed_node/depth/depth_registered`, i `camera_info` e la posa da TF
  `odom -> base_link -> zed2_*`. Contratto in `docs/analysis/_unsorted/2026-11-10_hydra-hil`.

## Test

`scripts/car/tests/car_scripts_test.sh`: niente rete e niente ssh. Copre:

- shellcheck
- contenuto dell'immagine
- riscrittura di `stack_args`
- controlli di ready su fatti finti
- argomenti

I profili sono testati da `colcon test --packages-select f1tenth_bringup`
(`test_launch_profile.py`).

Gli script sostituiti stanno in `scripts/old/`.
