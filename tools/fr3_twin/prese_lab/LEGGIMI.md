# Le offerte del laboratorio nel gemello (22/12/2026)

Le 11 offerte fatte dal vero nella run `franka_voice_20261222_165731`, rifatte nel gemello con la fisica: posizione della mano e del corpo, oggetto in mano
(misurato sulla D405), peso stimato, dita e attrito della Franka Hand.

| File | A cosa serve |
|---|---|
| `offerte_lab_165731.json` | le 11 offerte (create da `grasp_sim/human/lab_offers.py`; oggetti in `grasp_sim/lab_objects.py`) |
| `vasca.py N varianti.json` | tiene sempre N gemelli al lavoro; scarta e rifa quelli uccisi per memoria. Sul PC, non nel container |
| `giroQ.json` | esempio di varianti: argomenti in piu per cervello, inseguitore e nodo delle prese |
| `esiti.py` | tabella: prese, prese valide (mano <= 0.5 N, urto < 30 N), per offerta |
| `cause.py ID` | la causa di ogni fallimento (nel container) |
| `percepito_analisi.py ID` | dove il robot crede che sia la presa rispetto all'oggetto vero (dati di `grasp_sim/percepito.py`) |
| `esporta_fr3.py`, `confronto_kuka_fr3.py` | una run dell'FR3 nel formato dei dati KUKA, e le stesse misure sui due robot |

**Memoria:** circa 3.4 GB per gemello. Con il limite del container a 40 GB, al massimo 8-9 insieme.
**Replay dei movimenti:** `gemello/gesto_registrato.launch.py` (mode `commands`, con `human:=` la persona copia chi era in lab, `grasp_sim/human/lab_track.py`).
