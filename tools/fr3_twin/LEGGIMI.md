# Gemello digitale FR3 (1/12/2026)

> **Nel repo `franka_ros2` (branch `tesi_federico_urbini`, 1/12):** il codice del gemello sta nel repo stesso: `grasp_sim/` e
> `gemello/` nella radice, i nodi in `franka_experiments/`, gli script qui in `tools/fr3_twin/`. Il repo è la `ws` del container
> (`/ros2_ws/src`). Fuori da git restano solo immagine, librerie e torch (~15 GB): in `~/Desktop/fr3_twin/docker` (`FR3_DOCKER`).
> Gli script di confronto (`franka_replay_prep.py`, `franka_replay_post.py`, `motion_csv.py`) sono in `gemello/strumenti/`: il repo KUKA
> serve solo per leggere le run del lab (`/kuka/experiment_logs`).
> **Fedeltà aggiunta il 1/12** (`grasp_sim/mujoco_world.py`, `GRASP_SIM_FR3_IO=1` di default): il limite di variazione della coppia
> del driver vero (`franka_hardware/src/robot.cpp`, `franka::limitRate(kMaxTorqueRate = 1000 Nm/s)` sulla coppia comandata, gravità
> esclusa) e il ritardo di un ciclo di libfranka (la coppia calcolata sullo stato del ciclo k è applicata al ciclo k+1, 1 ms).

Il Franka FR3 simulato in MuJoCo, comandato dalla sua catena vera: percezione della presa, cervello, pianificatore e controllore in coppia a 1 kHz. Serve a far vedere al FR3 **gli stessi ingressi veri del KUKA**, cioè la tua mano e l'oggetto di una run del lab, e a confrontare i due moti con le stesse metriche.

Prima stava solo sul laptop, in `franka_ros2/.hand_tmp/codex_grasp_20261104`. Il nome "codex" veniva dallo strumento che aveva creato quella cartella il 4/11 (l'agente Codex), non da cosa fa. Qui è stato rinominato e ripulito. Restano solo i file che servono, senza i ~3200 file di prove vecchie.

## Cosa c'è dentro

| Percorso | Cosa |
|---|---|
| `installa.sh` | carica l'immagine Docker e crea il container `fr3_twin` (una volta sola) |
| `simula.py` | una simulazione: `./simula.py <etichetta> <prove per oggetto> [seme]` |
| `fr3_replay.sh` | il FR3 su una run vera del KUKA, più il confronto del moto in `report.md` |
| `docker/immagine_fr3.tar.gz` | immagine `franka_ros2` (ROS 2 Humble, pinocchio 3.9, libfranka), 2 GB |
| `docker/python_locale.tar.gz` | librerie Python del container (mujoco 3.4 e altre), 360 MB |
| `docker/ros2_install.tar.gz`, `ros2_build_fe.tar.gz` | pacchetti ROS già compilati (franka_msgs, franka_description, franka_experiments) |
| `ws/` | il codice, montato nel container come `/ros2_ws/src` |
| `ws/franka_experiments/` | nodi FR3 veri: presa RL (`scripts/handover_grasp_rl.py`), esecutore (`scripts/handover_grasp_wait.py`), comandante (`franka_experiments/nodes/pentagon_qddot_commander.py`), modello `models/rl_grasp/gq5n2` |
| `ws/grasp_sim/` | il mondo simulato (`mujoco_world.py`), la persona e le telecamere simulate (`grasp_sim.py`), gli oggetti (`scene.py`) |
| `ws/franka_sim/assets/franka_fr3/` | modello MuJoCo del FR3 (masse e inerzie del costruttore) |
| `ws/gemello/` | launch (`sim.launch.py`), parametri dell'esecutore, registratore dei giunti, URDF per le metriche, calibrazione D455 del KUKA, `strumenti/` (preparazione della mano vera) |
| `ws/risultati/`, `ws/replay/` | output delle simulazioni, ingressi preparati per ogni run |

## Cosa rende questo un gemello del FR3

- **7 giunti** più le 2 dita. Masse, inerzie e limiti sono quelli del costruttore.
- **Fisica e controllo a 1 kHz** (passo di 1 ms), come il ciclo libfranka (`controllers.yaml`, `update_rate: 1000`). I joint state escono a 1 kHz. Il comandante q̈ gira a 100 Hz, come sul robot vero.
- **Stessa catena del robot vero:**
  1. il comandante produce un'accelerazione dei giunti q̈;
  2. q̈ diventa coppia: τ_ff = M(q)·q̈ + c(q, q̇);
  3. il controllore in coppia la applica con i guadagni di `rt_torque_controller.cpp`: Kp 120…20, Kd 30…5, coppie massime 87/12 N·m.
- **Limiti del firmware FR3:** inviluppo di velocità dipendente dalla posizione, e riflesso che ferma il robot se un giunto lo supera, come sul robot vero (`GRASP_SIM_FR3_LIMITS=1`, acceso).
- **Rumore dei giunti** misurato su un bag vero del FR3 a 1 kHz.
- **Telecamere D455 e D405** renderizzate a 30 Hz, con le rilevazioni della rete YOLO simulate con i suoi tempi (30 Hz, 20 ms di ritardo).
- **La persona:** la mano vera di una run del lab, oppure una mano sintetica che oscilla di 1,5 mm.

### Limiti da sapere

- **Velocità di simulazione:** a 1 kHz il laptop va a circa 0,4–0,45× il tempo reale. Non è un problema, perché tutti i nodi usano il tempo della simulazione; costa solo minuti. Sul PC del lab dovrebbe andare più veloce. Il fattore è scritto in `risultati/<etichetta>.json` (`real_time_factor`). `DT=0.002` riporta al vecchio 500 Hz.
- **La percezione è simulata,** non è YOLO vero sulle immagini: la mano e le maschere vengono dal simulatore, con ritardi e rumore realistici. La rete di presa (politica RL + valutatore gq5n2) invece è quella vera, sulla GPU.
- **Prese misurate sul laptop** (fino all'11/11):
  - oggetti del banco: ~90%;
  - oggetti di validazione: 84%;
  - oggetti mai visti (test finale): 56–59%;
  - mani vere dei bag: 46–77%, a seconda del metodo.

  Con la mano in movimento si perde soprattutto per i limiti dei giunti 2 e 4 del FR3.
- **Il cervello del FR3 non è quello del KUKA:** esecutore e comandante sono diversi. Il confronto con il KUKA è quindi "sistema FR3 contro sistema KUKA", non "solo robot contro robot".

## Installazione sul PC del lab (una volta)

Servono Docker con la GPU (`--gpus all`, come per `kuka-thales`) e ~8 GB liberi.

1. **Copia ed estrai lo zip,** per esempio in `~/Desktop/fr3_twin`.
2. **Percezione (torch):** il gemello usa torch, TensorRT e mediapipe della percezione del KUKA, cioè gli stessi file del laptop. `installa.sh` li cerca in `~/Desktop/kuka-thales-tesi/.perception_env/site-packages`. Se sul PC del lab sono altrove, passali a mano:
   ```bash
   PERCEZIONE=/percorso/site-packages ./installa.sh
   ```
   Se torch non c'è da nessuna parte, `installa.sh` si ferma e lo dice.
3. **Installa:**
   ```bash
   cd ~/Desktop/franka_ros2/tools/fr3_twin && ./installa.sh
   ```
   Carica l'immagine (qualche minuto), estrae le librerie in `docker/estratto/` e crea il container `fr3_twin`. Alla fine stampa le versioni di mujoco, pinocchio e torch, e dice se la GPU c'è.
   - Il repo KUKA viene montato come `/kuka`. Se non sta in `~/Desktop/kuka-thales-tesi`, usa `KUKA_REPO=/percorso ./installa.sh`.
   - Il container è **senza rete** (`--network none`): **non può parlare con il robot vero**, anche se sono accesi insieme.
4. **Prova:**
   ```bash
   OGGETTI=ball ./simula.py prova 1
   ```
   Sul laptop dura ~2 minuti e deve stampare `"held": 1`.

## Uso

**Il FR3 con la tua mano vera di una run del lab:**

```bash
./fr3_replay.sh lab_voice_20261201_101500
```

- Prende `experiment_logs/<run>/person.npz` e `person.json`, che scrive `run_report.py` a fine run, più le dump D405 della run per misurare l'oggetto.
- **Cella FR3 (default):** la mano vera viene ripulita (salti del tracker tolti, filtro a 3 Hz, 65 ms di anticipo). Si tengono solo i tratti in cui porgi l'oggetto, e la mano viene spostata dove il FR3 ci arriva.
- `CELLA=kuka`: il FR3 messo al posto del KUKA, con la mano grezza. Non è consigliato: già il 12-13/11 dava 0 prese su 32, perché il FR3 non parte (la mano è già arrivata, o è fuori dalla sua portata).
- **Risultati** in `experiment_logs/<run>/franka/`:
  - `trials.jsonl`: presa sì o no, e perché;
  - `motion_fr3.csv` e `segments_fr3.csv`: stesse colonne di `motion_kuka.csv`;
  - in fondo a `report.md`, la tabella con KUKA e FR3 uno sotto l'altro: durata, velocità massima, accelerazione rms, jerk p95, picchi di velocità, LDJ, rettilineità, inclinazione, ritardo sul palmo.
- Usa questo script **al posto di** `scripts/franka_replay.sh` del repo KUKA: quello cerca ancora il vecchio percorso del laptop.

**Una simulazione libera** (oggetti del banco, mano sintetica):

```bash
./simula.py banco 5 0                  # 11 oggetti x 5 prove, seme 0 (~1 ora sul laptop)
OGGETTI=cup,mouse ./simula.py tazza 3
GIUNTI=1 ./simula.py moto 2            # anche i giunti a 1 kHz in risultati/joints_moto.npz
VIEWER=true OGGETTI=ball ./simula.py vista 1   # con la finestra MuJoCo
```

Il rumore tra semi diversi è di ±3–4 prese su 55: un miglioramento va visto su almeno 3 semi.

**Attenzione:** non far girare il gemello mentre usi il robot vero. Usa CPU e GPU che servono alla percezione del KUKA. Per lo stesso motivo il 17/11 un banco aveva rovinato una run.

## Struttura che deve avere (come il KUKA)

Obiettivo: lo stesso schema del repo KUKA, cioè **5 nodi di percezione e presa, 1 per la voce, poi cervello, pianificatore e controllo**. Oggi il FR3 è organizzato diversamente. Questa è la corrispondenza, con quello che manca:

| Ruolo | KUKA (`kuka-thales-tesi`) | FR3 oggi | Nel gemello |
|---|---|---|---|
| 1. Mano | `hand_tracker` (con distanza e osservatore dentro) | tracker + `kalman_hand` + `hand_state_estimator` + `distance_handover_estimator`: **4 nodi**, da unire in 1 | tracker simulato da `grasp_sim.py`; gli altri 3 veri |
| 2. Oggetto in mano | `object_in_hand` (una YOLO) | rilevamento mano-oggetto YOLO11s-seg | simulato da `grasp_sim.py` (30 Hz, 20 ms) |
| 3. Stato della pinza | `gripper_state` | nessun nodo: l'esecutore legge la larghezza delle dita | dita simulate in `mujoco_world.py` |
| 4. Posa di presa | `grasp_pose_passive` | `handover_grasp_rl.py` (politica RL + valutatore gq5n2) | vero |
| 5. Distanza dagli ostacoli | `obstacle_distance` | barriere (CBF) dentro il comandante: **da separare** in un nodo | dentro il comandante |
| Voce | `voice_commands` | `interaction_manager` + `microphone` + `speech`: esistono ma **non sono mai stati committati** | assente |
| Cervello | `handover_manager` (fasi, presa, puntino con la molla) | `handover_grasp_wait.py` (esecutore a stati) | vero |
| Pianificatore | `ruckig_follower` (IK DLS + Ruckig, 250 Hz) | `pentagon_qddot_commander` (q̈, 100 Hz) | vero |
| Controllo | driver KUKA (comando in velocità) | `rt_torque_controller` in coppia a 1 kHz | emulato in `mujoco_world.py` a 1 kHz |

Cosa serve per arrivare allo stesso schema (lavoro a parte, non fatto qui):
1. un solo nodo mano;
2. un nodo `gripper_state` per il FR3;
3. un nodo distanza separato dal comandante;
4. i 3 file della voce nel repo;
5. gli stessi nomi di nodi e topic del KUKA, così i due robot si possono scambiare.

Il codice nuovo (`grasp_sim/`, i nodi RL) **non è su GitHub**: l'ultimo commit di `franka_ros2` è del 24/10. Va committato su un branch prima di ristrutturare.

## Archivio: `risultati_fr3_reale_ott-nov/`

Queste sono le run del **FR3 vero** (e qualche simulazione) dall'1/10 al 5/11/2026: 134 cartelle `AAAAMMGG_HHMMSS`, prima in `franka_ros2/franka_experiments/results`. Le ha scritte il nodo `hand_logger.py`, una cartella per run:

| File | Contenuto |
|---|---|
| `hand_tracking_raw.csv` / `hand_tracking_filtered.csv` | il tracker della mano, grezzo e filtrato |
| `hand_state.csv` | stato della mano, con il palmo previsto a velocità costante (W75) a 0,1 / 0,2 / 0,3 s |
| `handover_distance.csv` | distanza mano–robot e osservatore (si avvicina / si allontana / fermo) |
| `hand_object.csv` | oggetto in mano e ultima posa di presa |
| `end_effector_state.csv` | giunti del robot e punta della pinza a 100 Hz, con la fase dell'esecutore |
| `abort.md` | gli abbandoni della presa: tempo, fase, motivo |

Più `sim_run.log` e `install_gsnet.log`, log di prove di allora.

**Attenzione:** sono dati di **prima** dei miglioramenti di novembre, ed è probabile che oggi la percezione vada meglio. In mezzo sono arrivati:
- la rete YOLO11s-seg mano-oggetto, che ha sostituito Hands23;
- le rilevazioni a 30 Hz;
- il tracker con meno salti;
- la presa RL con il valutatore gq5n2;
- l'aggancio a punteggio e la rotazione con feedforward.

Servono come riferimento storico del robot vero (come si muoveva, quanto rumore aveva la mano, perché abbandonava), non come misura di com'è il sistema oggi. Non servono al gemello per girare.

## Cosa è cambiato rispetto al laptop

- **1 kHz:** `grasp_sim/mujoco_world.py` legge il passo da `GRASP_SIM_DT` (default 0,001; prima 0,002 fisso). I joint state sono a ogni passo. La rigidezza del contatto delle dita è fissata a 4 ms, uguale a prima, così il contatto non cambia con il passo.
- **Cartella dei risultati:** `grasp_sim.py` scrive in `GRASP_SIM_OUT` (`ws/risultati/sim`).
- **Script rinominati:** `run2.py`, `best.sh`, `bundle.sh` e `fr3_twin_lit.sh` sono diventati `simula.py` e `fr3_replay.sh`, con la stessa configurazione di riferimento (gq5n2 + TIGHT + ROT, aggancio a punteggio ≥ 0,9).
- **Provato sul laptop il 1/12** con un container nuovo creato da `installa.sh`:
  - `OGGETTI=ball ./simula.py prova_ball 1` → 1/1 presa, giunti a 1,000 ms;
  - `fr3_replay.sh` su `lab_voice_20261128_215302` → il FR3 si muove sulla mano vera e la tabella KUKA/FR3 compare in `report.md`. In quella prova non ha preso: "no grasp in 25 s", con un tracker di quella run rumoroso, 43 mm rms.
