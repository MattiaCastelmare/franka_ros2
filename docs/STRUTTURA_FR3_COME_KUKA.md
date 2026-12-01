# FR3 e KUKA: stessa struttura (1/12/2026)

Il repo KUKA (`kuka-thales`) è organizzato in 5 nodi di percezione e presa, la voce, poi cervello, pianificatore e controllo.
Qui c'è la corrispondenza con l'FR3 di questo repo, cosa è stato aggiunto il 1/12 e cosa manca ancora.

## Corrispondenza dei ruoli

| Ruolo | KUKA | FR3 (questo repo) | Stato |
|---|---|---|---|
| Mano | `hand_tracker` (Kalman, stato della mano, distanza e osservatore come stadi) | `human_hand_tracker` + `kalman_hand` + `hand_state_estimator` + `distance_handover_estimator` | 4 nodi: da unire in 1 |
| Oggetto in mano | `object_in_hand` (una YOLO su D405 e D455) | `grasp.py` con `utils/yolo_hands.py` | c'è |
| Stato della pinza | `gripper_state` (reti sulla D405) | nessun nodo: l'esecutore legge la larghezza delle dita | da fare, più semplice: la Franka Hand dà la larghezza vera |
| Posa di presa | `grasp_pose_passive` | `scripts/handover_grasp_rl.py` (politica RL + valutatore gq5n2) | c'è |
| Distanza dagli ostacoli | `obstacle_distance` | `real_time_distance` (Mattia) + barriere nel comandante | c'è; da separare dal comandante |
| Voce | `voice_microphone`, `voice_speech`, `voice_commands` | `microphone`, `speech`, `interaction_manager` | **aggiunti il 1/12** (erano solo sul laptop) |
| Cervello | `handover_manager` | `scripts/handover_grasp_wait.py` (esecutore a stati) | c'è |
| Pianificatore | `ruckig_follower` | `pentagon_qddot_commander` (q̈, 100 Hz) | c'è |
| Controllo | driver KUKA (velocità) | `franka_rt_controllers/rt_torque_controller` (coppia, 1 kHz) | c'è |
| Gemello digitale | `sim_mujoco/` (cella e persona) | `grasp_sim/` + `gemello/` + `tools/fr3_twin/` | **aggiunti il 1/12** (erano solo sul laptop) |

## Cosa è cambiato il 1/12 (non committato)

- **Codice di novembre portato nel repo** dal pacchetto `fr3_twin` (prima solo sul laptop, in `.hand_tmp`): 8 file aggiornati in
  `franka_experiments` (`grasp.py`, `pentagon_qddot_commander.py`, `handover_grasp.py`, `handover_qddot_commander.py`, launch), i 3 nodi
  della voce, la presa RL (`rl_grasp.py`, `grasp_reachability.py`, `grasp_masks.py`, `handover_grasp_rl.py`), l'esecutore
  `handover_grasp_wait.py`, le varianti di presa (`hybrid`, `prior`, `passive`, scelte dai launch), `handover_sim.launch.py`.
  I modelli (`franka_experiments/models`, 20 MB) restano fuori da git, come nel repo KUKA.
- **Gemello:** `grasp_sim/` e `gemello/` nella radice, script in `tools/fr3_twin/` (vedi `tools/fr3_twin/LEGGIMI.md`). Con due aggiunte
  di fedeltà al robot vero: limite di variazione della coppia (1000 Nm/s, `franka::limitRate` nel driver) e ritardo di un ciclo (1 ms).
- **Integrazione col KUKA solo in lettura:** gli script di confronto stanno in `gemello/strumenti/`; il repo KUKA serve solo per
  leggere le run del lab.
- **Tolti (creati da Federico, non più usati):** `launch/robot_handover_record.launch.py` (nessun riferimento) e
  `franka_msgs/msg/ProximityState.msg` (il suo nodo `proximity_estimator` non c'è più). Niente di Franka originale né di Mattia è stato
  toccato.

## Cosa manca per avere lo stesso schema (da fare, con prove sul gemello)

1. un solo nodo mano (come `hand_tracker` del KUKA, con gli stadi nello stesso thread);
2. un nodo `gripper_state` per la Franka Hand (larghezza delle dita e corrente, invece delle reti sulla D405);
3. la distanza dagli ostacoli separata dal comandante;
4. parametri solo negli YAML (`config/params/<nodo>.yaml`, come nel KUKA);
5. gli stessi nomi di nodi e topic del KUKA, così i due robot si possono scambiare.
