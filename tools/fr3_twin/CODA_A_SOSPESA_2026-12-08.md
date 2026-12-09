# Linea A (gemello FR3) sospesa l'8/12/2026

Sospesa su richiesta dell'utente. Riparte solo quando la linea B (valutatore H2R) è finita e il valutatore giusto è scelto.

**Stato al momento della sospensione:**
- nessuno script, attesa, `simula.py` o launch del gemello in esecuzione;
- `.hand_tmp/h2r/out/TWIN_RUNNING` non esiste;
- `HEAVY_BUSY` non è stato toccato;
- la prova di avvio `fk_smoke_ball` (pipeline come-KUKA, palla e cubo) non è mai partita: aspettava che la linea B liberasse `HEAVY_BUSY`.

Tutti i parametri nuovi sono **spenti di default**: il comportamento del robot e del gemello non cambia se non vengono accesi.

## 1. File modificati e copie di sicurezza

### Pipeline vecchia (esecutore, comandante, nodo di presa), 7–8/12

| file | cosa | copie |
|---|---|---|
| `franka_experiments/scripts/handover_grasp_wait.py` | `relook_s` / `relook_score` / `relook_min_grasps` (seconda vista); `arm_guard_m` + `arm_guard_mode 2` + `arm_guard_slow_m` (protezione del braccio: rallenta, si ferma, arretra; scheletro D455 per i link 3–8, sfera dell'oggetto per i link 3–6); `lock_obj_clear_m` (nessun aggancio con i link 3–6 sull'oggetto) | `.bak_20261207`, `.bak_20261207b`, `.bak_20261208`, `.bak_20261208b` |
| `franka_experiments/franka_experiments/utils/handover_candidates.py` | `TemporalMemory` (memoria tra fotogrammi, consenso, `lockn` con punteggio × n/lockn, margine graduato) | `.bak_20261207`, `.bak_20261208b` |
| `franka_experiments/scripts/handover_grasp_rl.py` e `franka_thales_experiments/scripts/grasp_pose_rl.py` | parametri `temporal`, `temporal_tk`, `temporal_hyst`, `temporal_lockn`, `temporal_lock`, `temporal_fsafe`, `temporal_fslow` | `.bak_20261207` |
| `franka_experiments/franka_experiments/utils/yolo_hands.py` e `franka_thales_experiments/franka_thales_experiments/utils/yolo_hands.py` | `HANDOVER_OBJ_CONF` (variabile d'ambiente, default 0,5) | `.bak_20261207` |
| `franka_experiments/launch/robot_handover.launch.py` | `POSE_ARGS` / `EXEC_ARGS` dall'ambiente, per la config del laboratorio. Si lancia per percorso dal sorgente: la copia installata non è aggiornata | `.bak_20261208b` |
| `franka_thales_experiments/config/grasp_gq5d2.sh`, `grasp_h2r_7dic.sh` | config del nodo (gq5d2; gq5d2 + memoria) | nuovi |

### Gemello (realismo)

| file | cosa | copie |
|---|---|---|
| `grasp_sim/grasp_sim.py` | `GRASP_SIM_REAL_MASK` (errori misurati del rilevatore sulla maschera D405); `GRASP_SIM_OFFER_AT_TAKE` (la persona cambia mano solo dopo HOME); `GRASP_SIM_TRACKER_RTMW` + `GRASP_SIM_TRK_DROP` (tracker D455 come `trk=rtmw` del banco: profondità nel pixel, 1,5 / 4 px, + 2 mm, perdite) | `.bak_20261207`, `.bak_20261207b`, `.bak_20261208b` |

### Pipeline come-KUKA (ridondanza)

| file | cosa | copie |
|---|---|---|
| `franka_thales_experiments/franka_thales_experiments/nodes/ruckig_follower.py` | spazio nullo (Siciliano 1990; Khatib 1987): `null_limit_gain` / `null_limit_band_rad` (lontano dai limiti), `null_wrist_gain` (giunto 7 fermo), `null_person_gain` / `null_person_m` (link 3–7 lontani dallo scheletro D455, Jacobiana trasposta come Khatib 1986, distanze come Flacco et al. ICRA 2012), `null_iterations`; `firmware_envelope_margin` (velocità dentro l'inviluppo del firmware) | `.bak_20261208b` |
| `franka_thales_experiments/config/params/ruckig_follower.yaml` | **non modificato**: i parametri nuovi hanno il default nel codice | `.bak_20261208b` |

### Script del gemello (`tools/fr3_twin/`)
- `twin_run2.sh`: una prova con le regole delle risorse (`HEAVY_BUSY`, `TWIN_RUNNING` con trap, controllo del fattore di tempo reale ≥ 0,34);
- `confronta_gemello.py`: tabella delle prove;
- `gemello_7dic.sh`, `gemello_7dic_bis.sh`, `gemello_8dic.sh`, `gemello_8dic_b.sh`: le code fatte o interrotte;
- `node_config_7dic.env`.

## 2. Cosa è stato provato

**Test unitari:**
- `franka_thales_experiments`: 218 su 218, anche dopo le modifiche al follower;
- `franka_experiments`: 1157 passati e 44 falliti, tutti per una differenza nei campi di `MultiDistance`, non toccati da queste modifiche.

**Gemello, pipeline vecchia** (11 oggetti × 2 offerte, seme 0, maschera reale salvo T0; `python3 tools/fr3_twin/confronta_gemello.py <etichetta>`):

| prova | tenute | cadute | riflessi | mano: contatti > 50 N | link-oggetto > 50 N | pinza sulla mano |
|---|---|---|---|---|---|---|
| T0 gq5d2, maschera perfetta | 10/22 | 0 | 2 | — | — | 1 |
| T1b + persona solo dopo HOME | 8/22 | 1 | 1 | 6 | 0 | 2 |
| T1 + zona di offerta + limiti + protezione v1 | **16/22** | 0 | 2 | 16 | 23 | 5 |
| T2 = T1 + memoria + seconda vista (prima delle correzioni) | 13/22 | 3 | 2 | 25 | 0 | 5 |
| T3 = T1 + protezione v2 + `lock_obj_clear_m` + `joint_envelope_margin 0.6` | 12/22 | 4 | 1 | **7** | **0** | **1** |

- **T3g e T4 non sono mai stati eseguiti.** Il seme 1 nemmeno: la coda b è stata fermata prima della prima prova.
- **T2 perdeva per due errori di porting, poi corretti ma non riprovati:**
  - la seconda vista scattava prima delle prese della D405;
  - `lockn` pubblicava 0,89 e l'esecutore lo prendeva dopo il decadimento della soglia.
- **T3:** contatti e riflessi molto più bassi, ma 4 cadute. In quelle prove non è intervenuta né la protezione né il controllo di aggancio: è probabilmente variabilità della scelta della presa. Da verificare con 2 semi.
- **Non provato nel gemello:**
  - l'emulazione RTMW (verificata solo la sintassi);
  - la ridondanza del follower;
  - la pipeline come-KUKA, ferma dal 1/12 (B7: la presa nel gemello non riusciva).

## 3. Cosa resta, passo per passo, per ripartire

1. **Prova di avvio della pipeline come-KUKA:**
   `cd tools/fr3_twin && ./twin_run2.sh fk_smoke_ball 0 "<POSE di gq5d2>" "" "PIPELINE=franka OGGETTI=ball,cube GRASP_SIM_OFFER_AT_TAKE=1"`
   Controllare nel log che il ciclo HOME → CONFIRM → FOLLOW → DESCEND → chiusura → LIFT arrivi in fondo. Se no, correggere B7 (`follow/grasp_cycle.py`: "hand moved … cm", tolleranze della discesa con la Franka Hand).
2. **Accendere il realismo nelle prove:** `GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=<…active_c0.5.json> GRASP_SIM_OFFER_AT_TAKE=1`. Verificare nel log che il tracker pubblichi (nessun "no hand" continuo).
3. **Ridondanza nel follower,** a passi (`BRAIN_ARGS` non serve: sono parametri di `ruckig_follower` → aggiungerli a `sim_franka.launch.py` o allo yaml):
   - `null_limit_gain 0.2`, `null_wrist_gain 0.2`, `null_person_gain 0.5`, `null_person_m 0.25`, `null_iterations 3`, `firmware_envelope_margin 0.8`;
   - prima su 1 oggetto, poi sulle 22 offerte.
4. **Replay della run vera del KUKA:** `CELLA=franka PIPELINE=franka ./fr3_replay.sh lab_voice_20261201_180326` (mano e tracker della bag). Confronto del moto con il KUKA in `report.md`: lunghezza del percorso, durata, velocità di picco dei giunti, jerk, distanza minima link–persona, tempo dalla mano porta alla discesa (≤ 8 s).
5. **Validazione:** 11 oggetti × 2 offerte × 2 semi per la pipeline come-KUKA + ridondanza contro T1 (pipeline vecchia; manca il seme 1 di T1). Misure: tenute, cadute, riflessi, contatti oltre 50 N, tempo dalla mano porta alla discesa, metriche di moto contro il KUKA.
6. **Facoltativo (pipeline vecchia):** T3g (`arm_guard_mode 2` da solo) e T4 (T3 + memoria e seconda vista corrette) sui 2 semi, se serve ancora.
7. **Config del laboratorio** `franka_thales_experiments/config/grasp_lab_8dic.sh` e checklist in `report_handover/11_prove_in_laboratorio/`: **non ancora scritte**. Per ora erano validati solo `offer_zone_m 0.75`, `joint_limit_margin_rad 0.15` e `HANDOVER_OBJ_CONF=0.3`.
8. **Il valutatore** sarà quello scelto dalla linea B: sostituire `gq5_dir` nelle config.

**Report:**
- `report_handover/05_presa_grasping_metodi_valutatore_e_letteratura/resoconto_giornata_presa_2026-12-07.md` (sezioni dell'8/12);
- `gemello_realistico_moto_come_kuka_2026-12-08.md` (per ora solo la verifica di realismo);
- log delle prove: `risultati/gemello_7dic.log` e `risultati/gemello_8dic.log`.

---

## Aggiornamento 9/12/2026, circa 08:45: la pipeline come-KUKA nel gemello, cause trovate

Le prove di avvio (palla × 2 offerte, `PIPELINE=franka`, maschera reale, tracker RTMW) davano sempre 0/2. Ho trovato tre cause, in ordine.

1. **Il gemello non dava al cervello come-KUKA le uscite di `object_in_hand`** (`/handover/d405_hold`, `d405_object`, `d405_hand`, `d455_object`, `d455_hold`): ogni conferma finiva in "false alarm: no object".
   - **Corretto:** `GRASP_SIM_OBJECT_IN_HAND=1` in `grasp_sim/grasp_sim.py` (`emulate_oih`, con gli errori misurati della maschera). Copia: `grasp_sim.py.bak_20261208c`.
2. **Le camere MuJoCo non disegnavano niente a meno di 24,6 cm** (znear 0,01 × estensione della scena 24,6 m, per gli oggetti parcheggiati lontano). La D405 vera vede da 7 cm, e il cervello come-KUKA guarda la mano da 10–20 cm: la palla non compariva mai nella maschera (diagnosi `GRASP_SIM_DEBUG_MASK=1`: 108 maschere su 108 vuote).
   - **Corretto:** `GRASP_SIM_ZNEAR_M=0.02` in `grasp_sim/mujoco_world.py` (piano vicino in metri, non impostato = come prima). Copie: `mujoco_world.py.bak_20261208b`, `.bak_20261209`.
   - **Risultato:** con la correzione la D405 vede la palla (39 maschere su 45 non vuote) e il cervello passa CONFIRM → FOLLOW in entrambe le celle (`fk_zn_kcell`, `fk_zn_fr3`).
   - Anche `confirm_look_deg` (D405 puntata sul palmo in CONFIRM) e `confirm_above_m` (posa di CONFIRM sopra la mano, nella cella del FR3), in `follow/params.py` e `follow/targets.py`, spenti di default. Copie `.bak_20261208b`.
3. **Il nodo di presa non pubblica mai** (`fk_zn_*`: "yield" in quasi tutti i cicli, `published 0`).
   - `grasp_pose_hggd.py`/`grasp_pose_rl.py` aspettano `tracker_yield_s` = 2 s dopo **ogni** fotogramma della D455 saltato dal tracker (`tracker_min_hz` 0 = qualsiasi salto).
   - Nel gemello il tracker realistico perde il 5 % dei fotogrammi (`GRASP_SIM_TRK_DROP=0.05`), quindi il nodo cede il passo sempre.
   - Nel laboratorio il KUKA usa `tracker_yield_s:=0.0`. Il FR3 ha già il compromesso del 16/11 `tracker_min_hz` (cede solo se il tracker scende sotto max(27 Hz, 0,67 × la frequenza della camera)).
   - **Non è un errore di codice:** basta il parametro.
   - **Da mettere anche nella config del laboratorio del FR3:** `-p tracker_min_hz:=27.0`.

**Problemi ancora aperti, dai log:**
- **Offerte con la mano sinistra nella cella del KUKA** (prova 2 di `fk_zn_kcell`): "hand not held out" e "the D405 sees the hand empty". La mano a [0,58, −0,20, 0,50], lontana dalla home del FR3 messo nella cella del KUKA.
- `d405_detections` 0 in quella prova: la D405 non la inquadra.

## Prossima prova (da lanciare quando il PC è acceso, **non** collegato alla rete del laboratorio, con la linea B ferma o in addestramento)

```bash
cd ~/Desktop/franka_ros2/tools/fr3_twin
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2 -p tracker_min_hz:=27.0"
REAL="PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 OGGETTI=ball GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json"
export RTF_MIN=0.30 GRASP_SIM_ZNEAR_M=0.02
export FOLLOWER_ARGS="-p ik_orientation_weight:=0.3 -p null_limit_gain:=0.2 -p null_wrist_gain:=0.2 -p null_person_gain:=0.5 -p null_person_m:=0.25 -p null_iterations:=3 -p firmware_envelope_margin:=0.8"
BRAIN_ARGS="-p confirm_look_deg:=60.0 -p confirm_above_m:=0.25" ./twin_run2.sh fk_zn_fr3_y 0 "$P" "" "$REAL"
BRAIN_ARGS="-p confirm_look_deg:=60.0" ./twin_run2.sh fk_zn_kcell_y 0 "$P" "" "CELLA=kuka $REAL"
python3 confronta_gemello.py fk_zn_fr3_y fk_zn_kcell_y
```

- **Se la palla viene presa:** 11 oggetti × 1 offerta (`OGGETTI` di default, `simula.py ... 1 0`) come controllo.
- **Se no:** stessa analisi per fase dei log, con lo script della cronologia (fasi del cervello, contatori del nodo di presa, prove).
- **Poi**, dopo la linea B: la validazione completa e il confronto del moto con il KUKA (passi 4–5 della sezione 3 sopra).

## Aggiornamento 9/12, 08:46: tremolio del tracker del gemello

**Risultati della sessione principale (08:31–08:37):**
- `fk_zn_kcell_y`: **1/2 tenute**, la prima presa tenuta della pipeline come-KUKA;
- `fk_zn_fr3_y`: 0/2. Le prese vengono pubblicate, ma ogni discesa è interrotta da "hand moved 1–2 cm, 0,26–0,30 m/s";
- prove di taratura `fk_cal_rho0` / `fk_cal_rho93`, cella FR3: 1/2 ciascuna.

**Il tremolio del palmo, fermo, confrontato con il laboratorio** (`tools/fr3_twin/palm_jitter.py`: velocità da un fotogramma all'altro):

| fonte | tracker grezzo p50 / p90 | hand_state p50 / p90 |
|---|---|---|
| **laboratorio, bag del 1/12** | 0,123 / 0,346 m/s | 0,086 / 0,206 m/s |
| gemello, emulazione RTMW indipendente | 1,37 / 63 m/s | 0,50 / 1,29 m/s |
| gemello, RTMW correlata (rho 0,93) | 0,30 / 42 m/s | 0,24 / 0,50 m/s |

**Causa:**
- un punto della mano che cade sullo sfondo leggeva la profondità del pavimento a 2–3 m, e il palmo saltava di metri;
- il tracker vero sostituisce con la mediana della mano ogni profondità a più di 10 cm da essa;
- il tracker vero dà ai punti del palmo la profondità comune della superficie del palmo, ±3 cm (`palm_depth_region`).

**Corretto** in `grasp_sim.rtmw_points` (copia `grasp_sim.py.bak_20261209`):
- le due regole qui sopra;
- `GRASP_SIM_TRK_RHO`: errore 2D e 3D correlato tra fotogrammi, AR(1); 0 = indipendente come nel banco.

In corso `cal2_rho.sh` (`fk_cal2_rho0`, `fk_cal2_rho93`, con bag registrata). Si sceglie il rho che riproduce il laboratorio, poi si ripetono le prove di avvio.

**Analisi da riprendere:**
- **Mano sinistra nella cella del KUKA:** il cervello dice "hand no" per tutta l'offerta (`fk_zn_kcell_y`, prova 2). La mano a [0,58, −0,20, 0,50] è nell'immagine della D455 (proiezione verificata).
- **Ipotesi da controllare:** il controllo dei salti del palmo in `follow/perception.py` (`palm_spike_m`) rispetto alla mano destra della prova prima; oppure l'emulazione RTMW che restituisce None. Va guardato con la bag (`BAG=1`).
