# Gemello digitale FR3

Il Franka FR3 simulato in MuJoCo, comandato dalla stessa catena del robot vero:
- nodo della presa (`franka_thales_experiments/scripts/grasp_pose_rl.py`);
- cervello (`handover_manager`);
- pianificatore (`ruckig_follower`);
- controllore in coppia a 1 kHz con i limiti del firmware.

La persona offre gli oggetti come nelle tue offerte registrate nei bag. Tracker e maschere hanno gli errori misurati in laboratorio (dettagli in `report_handover/09_.../fedelta_gemello_FR3_e_controlli_lab_2026-12-12.md`).

## Lanciare una run

```bash
tools/fr3_twin/gemello.sh ETICHETTA [SEME=0] [DOMINIO_ROS=89] [CPU=0-15]
```

- **Cosa simula.** 22 consegne: 11 oggetti × 2, con la configurazione finale `franka_thales_experiments/config/grasp_fr3_finale.sh`, la stessa del robot vero.
- **Lockstep.** Lo stesso seme dà la stessa run su qualsiasi PC.
- **Risultati.** `risultati/ETICHETTA.{log,json,jsonl}`, `risultati/joints_ETICHETTA.npz`, `risultati/video/ETICHETTA.mp4`.
- **Una run alla volta** su un PC con 13 GB di RAM. Due run in parallelo vogliono domini ROS diversi.

## File

| Percorso | Cosa |
|---|---|
| `gemello.sh` | la run con la configurazione finale (variabili del gemello + `grasp_fr3_finale.sh`) |
| `simula.py` | lancia `gemello/sim_franka.launch.py` nel container `franka_ros2`, raccoglie i risultati |
| `installa.sh` | crea il container unico `franka_ros2` (robot vero, gemello, sviluppo) |
| `libera_pc_per_kuka.sh` | ferma i gemelli quando parte una run del KUKA in laboratorio |
| `analisi/` | strumenti sui risultati (tabella sotto) |
| `../../gemello/sim_franka.launch.py` | i processi della run: mondo, scenario, tracker, nodo della presa, cervello, pianificatore |
| `../../grasp_sim/` | `mujoco_world.py` (fisica, camere, persona), `grasp_sim.py` (scenario, percezione simulata, punteggi), `scene.py` (oggetti, camere, offerte), `human/` (corpo e prese della persona), `lockstep_site/` (lockstep e traccia delle righe eseguite) |

## Analisi (`analisi/`)

| Script | Cosa |
|---|---|
| `obiettivo.py RUN...` | tenute, tenute entro 5 s, tempi medi e p90 |
| `tabella.py NOME=RUN,RUN ...` | tenute e tenute senza spinta ≥ 30 N per gruppo |
| `esiti.py RUN` | una riga per consegna: esito, spinte, forze sulla mano |
| `perche.py RUN` | perché ogni consegna fallita è fallita |
| `movimenti.py RUN...` | oscillazioni e su/giù del braccio in FOLLOW |
| `identici.py RUN_A RUN_B` | due run dello stesso seme, prova per prova (verifica dei refactoring) |
| `taglia_obiettivo.py`, `video_unico.py`, `player.py` | clip delle consegne, video unico in fila, player nel browser |
| `misura_hz.py BAG`, `hz_vivo.py` | frequenze dei topic in un bag / nel gemello acceso |
