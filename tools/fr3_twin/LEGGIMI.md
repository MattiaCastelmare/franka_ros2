# Gemello digitale FR3

Il Franka FR3 simulato in MuJoCo, comandato dalla stessa catena del robot vero:
- nodo della presa (`franka_thales_experiments/scripts/grasp_pose_rl.py`);
- cervello (`handover_manager`);
- pianificatore (`ruckig_follower`);
- controllore in coppia a 1 kHz con i limiti del firmware.

La persona offre gli oggetti come nelle tue offerte registrate nei bag. Tracker e maschere hanno gli errori misurati in laboratorio (dettagli in `report_handover/09_.../fedelta_gemello_FR3_e_controlli_lab_2026-12-12.md`).

## Verifica offline del FR3

Dalla radice della repo esegui `./scripts/franka_voice.sh --check`. Avvia il container se fermo, controlla i pacchetti, la versione dei messaggi, i file dei modelli e il parser, poi esce senza lanciare il driver. Con Whisper i comandi sono per esempio «Franka, follow», «Franka, grasp» e «Franka, give it to me». «Stop» funziona anche senza il nome e annulla una presa in attesa di feedback.

Il controllo offline non certifica l'uso fisico. Il profilo di laboratorio usa il controllore in coppia senza filtro CBF, con `hand_descend_force_n` e `grip_pinch_n` a zero. Prima di prove di consegna con una persona restano da verificare la D405 con AprilTag in due pose, la D455, i segnali reali della pinza e i limiti di contatto. Il driver simulato non fornisce le azioni fisiche della pinza. La prova in MuJoCo comprende invece la presa.

### Trasferimento sul PC del laboratorio

Oltre al sorgente e all'immagine Docker, copia i seguenti dati locali, esclusi da Git, mantenendo i percorsi relativi alla radice della repo.

- `.fr3_assets/` contiene `perception/`, `voice/`, `models/`, `rtmlib/` e il file `COLCON_IGNORE`. Servono circa 18 GiB. Su questo PC sono stati usati hard link per non duplicare i dati sullo stesso disco. Modificare in-place i file condivisi cambierebbe entrambe le copie. Su un altro PC basta trasferire la cartella Franka completa, incluse le directory nascoste.
- `franka_experiments/models/rl_grasp/` contiene la policy `policy_mm9.pt` e i tre valutatori `gq5d7/gq5_*.pt`.
- `.hand_tmp/h2r/out/mask_error_model_active_c0.5.json` contiene il modello degli errori della maschera per il gemello.

`tools/fr3_twin/installa.sh` ricrea il container indicato da `FR3_CONTAINER` e ricompila i cinque pacchetti della catena FR3. Un container esistente con la stessa immagine viene eliminato dallo script. Per preservarlo usa un nome diverso. La compilazione di `franka_msgs` è necessaria anche quando i file sorgente sembrano aggiornati, perché le classi ROS generate nell'immagine possono essere obsolete. Sul primo avvio della percezione la compilazione delle cache TensorRT può richiedere alcuni minuti.

Il gemello e il nodo di presa leggono `franka_thales_experiments/config/{camera,d405}_extrinsics.yaml`. Solo per una prova diagnostica del gemello si può indicare un'altra calibrazione D405 con `FR3_D405_EXTRINSICS` nel filesystem del container.

## Lanciare una run

```bash
tools/fr3_twin/gemello.sh ETICHETTA [SEME=0] [DOMINIO_ROS=89] [CPU=0-15]
```

- **Cosa simula.** 22 consegne: 11 oggetti × 2, con la configurazione finale `franka_thales_experiments/config/grasp_fr3_finale.sh`, la stessa del robot vero.
- **Lockstep.** Per confrontare due varianti usa lo stesso seme, lo stesso elenco di oggetti e lo stesso dominio ROS. Verifica le chiavi e le pose delle offerte nei due JSONL.
- **Risultati.** `risultati/ETICHETTA.{log,json,jsonl}`, `risultati/joints_ETICHETTA.npz`, `risultati/video/ETICHETTA.mp4`.
- **Una run alla volta** su un PC con 13 GB di RAM. Due run in parallelo vogliono domini ROS diversi.

## Confronto delle prese del 15 dicembre 2026

Cinque serie sullo stesso PC con seme 0 e due offerte per oggetto. Le chiavi, la mano e le pose iniziali coincidono nei cinque JSONL. La colonna del tempo conta le prese riuscite la cui chiusura è iniziata entro cinque secondi dall'arrivo della mano, includendo i tentativi precedenti. Il picco è la massima forza sulla mano simulata, distinta dall'urto sull'oggetto.

| Serie locale in `risultati/` | Variante | Tenute | Entro 5 s | Picco mano |
|---|---|---:|---:|---:|
| FR3check_base15 | Riferimento iniziale | 6/8 | 5/8 | 51,95 N |
| FR3check_consensus15 | Consenso su tre immagini, scartato | 5/8 | 5/8 | 0 N |
| FR3check_mount15 | Ingombro D405 corretto e conferma della pinza | 5/8 | 4/8 | 0 N |
| FR3check_veto15 | Filtro delle pose sotto soglia con memoria anche sulle regole | 4/8 | 3/8 | 0 N |
| FR3check_rules15 | Memoria in avvicinamento e valutazione delle regole sull'oggetto | 5/8 | 5/8 | 10,28 N |

La versione corrente mantiene i pesi mm9 e gq5d7. Le varianti intermedie sono risultati sperimentali. Gli otto casi servono a diagnosticare errori e non dimostrano un miglioramento generale. Nella serie FR3check_rules15 la scatola e la lattina della prima offerta sfuggono alla presa. Sul secondo cubo la pinza stava ancora chiudendo alla scadenza. La velocità di riferimento della chiusura del gemello (`GRIPPER_SPEED_M_S`, 0,1 m/s per dito) e il comando del controller (`grasp_speed`, 0,05 m/s) richiedono un confronto con la curva di apertura misurata sul banco prima di trasferire i tempi.

### Diagnosi della chiusura

Con il solo cubo le due prese sono fallite sia con 1,5 s di attesa (FR3check_cube15) sia con 2 s (FR3check_cube2s15). Con 3,5 s entrambe sono riuscite (FR3check_cube35s15). La pinza ha raggiunto 49,6 e 49,7 mm. Le dita continuavano a muoversi nelle prove più brevi. Il tempo di attesa non corregge una posa fuori bersaglio.

Ripetendo la prova su quattro oggetti con 3,5 s (FR3check_settle15) sono riuscite 6 prese su 8, di cui 3 entro cinque secondi. Nella seconda offerta della scatola i picchi simulati sono stati 52,23 N sulla mano e 288,4 N sull'oggetto. **Nel profilo di laboratorio il limite rimane a 1,5 s.** L'esperimento a 3,5 s si può ripetere solo sul gemello con questo comando.

```bash
BRAIN_PLUS='-p hand_grip_s:=3.5' OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh verifica_attesa 0 91
```

Tra le prime cinque serie e le ultime prove è cambiato anche il tracciamento della mano. Le pose iniziali sono identiche, ma i risultati non isolano l'effetto del solo tempo di attesa. La versione finale richiede che la presa resti stabile per tutto l'intervallo prima del sollevamento. Se le dita ripartono, il conteggio ricomincia.

Il tempo `close_s` è quello dell'ultima chiusura dalla prima offerta. Include già gli eventuali tentativi precedenti. Il gemello distingue ora la mancata conferma prima del sollevamento dalla chiusura a vuoto. Nel confronto locale `risultati/FR3check_confronto15.csv` le vecchie righe con esito «gripper closed empty» senza misura `width_mm` sono indicate come prese non confermate. I JSONL originali restano invariati.

### Verifica finale con conferma continua

Nella serie `FR3check_final15` (1,5 s) la pinza ha tenuto **4 oggetti su 8**, di cui 3 entro cinque secondi. Il picco sulla mano simulata è stato 0 N e quello sull'oggetto 31,6 N. Rispetto alle 6 prese iniziali il tasso di riuscita è peggiorato. La prova non dimostra né un miglioramento della policy né la sicurezza del sistema sul banco.

- La scatola offerta a destra è stata urtata dal dito sinistro prima di chiudere a vuoto. MuJoCo ha riportato un'apertura di −1,6 mm a fine corsa. Il CSV riporta il dato grezzo del simulatore.
- Sul cubo a destra e sul mouse a sinistra la pinza ha riaperto senza una conferma stabile entro il limite.
- Sulla lattina a sinistra la discesa è stata interrotta a circa 2 cm dal bersaglio. È scaduto il tempo di offerta senza una presa.

Il video locale `risultati/video/FR3check_esiti15.mp4` mostra tutte e otto le offerte. `risultati/FR3check_confronto15.csv` contiene le 62 prove delle dieci serie, incluse le varianti scartate. Il picco sull'oggetto misura l'urto a pinza aperta.

Per provare i parametri di laboratorio con il codice corrente, usa un'etichetta nuova.

```bash
OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh verifica_fr3 0 91
python3 tools/fr3_twin/analisi/obiettivo.py corrente=verifica_fr3
```

## Verifica del sollevamento entro 5 secondi

Il riferimento temporale è la prima offerta completa della mano (`give_t`). Il tempo include tutte le ripetizioni. Tra le prove che terminano con l'oggetto ancora trattenuto, `close_s` misura l'inizio della chiusura e `lift_s` l'inizio del sollevamento dopo la conferma della pinza. Per i vecchi log `obiettivo.py` ricostruisce il secondo tempo aggiungendo a `close_s` l'intervallo tra l'ultimo CLOSE e il primo HOLD successivo. Il termine del sollevamento può avvenire più tardi.

Il picco sulla mano è il massimo contatto diretto tra robot e persona simulata su tutte le prove, inclusi i fallimenti. L'urto sull'oggetto è il massimo contatto con l'oggetto ancora offerto mentre la pinza è aperta. **Uno zero sulla mano può coesistere con un urto forte sull'oggetto.** Il gemello non quantifica qui la forza trasmessa alla mano attraverso l'oggetto. Il video evidenzia in verde una tenuta con sollevamento entro 5 s, 0 N misurati sulla mano, distanza minima non negativa e urto inferiore a 30 N. La soglia di 30 N proviene da `tabella.py` e serve solo al confronto tra simulazioni.

La distanza `clearance_cm` stima la separazione fra i polpastrelli e lo scheletro della mano. Con i 21 punti visibili, il modello di distanza esclude l'avambraccio. Nella prova 6 di `FR3window15` la stima era ancora positiva di 1 cm quando il contatto fra il dito sinistro e l'avambraccio ha raggiunto 126,73 N. Il conteggio usa sempre anche le forze di contatto di MuJoCo.

La posa accettata ora conserva la propria larghezza e il lato libero per la D405. Quando cambia orientamento la mediana delle posizioni riparte. Queste correzioni sono condivise con il nodo di laboratorio. I parametri sperimentali si selezionano nel gemello. I pesi mm9 e gq5d7 sono gli stessi.

- `FR3_PROFILE=presa_8cm` porta la distanza di avvicinamento da 10 a 8 cm e la durata da 1,45 a 1,18 s. Usa dieci osservazioni per cambiare orientamento, preferisce una distanza dalla mano di almeno 12 mm, attende 0,6 s all'arrivo e fino a 3,5 s per la conferma. La distanza preferita non è garantita.
- `hand_window_settle` valuta l'escursione dell'apertura negli ultimi 0,2 s. Controlla anche l'escursione durante i successivi 0,4 s prima di sollevare. Il limite è 0,5 mm in ciascun intervallo. Una nuova chiusura parte senza i dati del comando precedente.
- `rules_unique` evita che due orientamenti equivalenti per GQ5 occupino due posti tra le dieci proposte. Il controllo della camera considera ancora entrambi i lati. Ricalcolando le proposte sulle 19 nuvole di punti salvate da `FR3verify815` e `FR3unseen815`, le azioni distinte per scena sommate sulle 19 scene passano da 126 a 190 sui 190 posti disponibili. Questa misura descrive la varietà delle proposte.

### Prove con due serie di offerte

Il seme 0 comprende mouse, scatola, lattina e cubo. Il seme 1 aggiunge palla e tazza. Per ciascun oggetto la mano destra e quella sinistra fanno un'offerta ciascuna. Le pose iniziali sono confrontabili all'interno di ciascuna serie. La durata delle prove precedenti può cambiare le osservazioni delle prove successive.

| Serie | Tenute | Chiusura entro 5 s | Sollevamento entro 5 s | Picco mano | Urto oggetto |
|---|---:|---:|---:|---:|---:|
| FR3check_base15 | 6/8 | 5/8 | 4/8 | 51,95 N | 106,4 N |
| FR3check_final15 | 4/8 | 3/8 | 2/8 | 0 N | 31,6 N |
| FR3moveB15, prima delle correzioni alla posa | 7/8 | 7/8 | 3/8 | 7,17 N | 30,7 N |
| FR3moveC15, avvicinamento da 10 cm | 7/8 | 5/8 | 1/8 | 0 N | 167 N |
| FR3verify815, 8 cm | 4/8 | 4/8 | 2/8 | 0 N | 32,2 N |
| FR3unseen815, 8 cm | 8/12 | 8/12 | 4/12 | 0 N | 113 N |
| FR3window15, 8 cm e finestra | 6/8 | 5/8 | 3/8 | 126,73 N | 386,6 N |
| FR3windowB15, 8 cm e finestra | 6/12 | 5/12 | 1/12 | 0 N | 85,7 N |
| FR3unique15, prese distinte e controlli di contatto | 6/8 | 2/8 | 2/8 | 0 N | 204,9 N |
| FR3uniqueB15, prese distinte e controlli di contatto | 9/12 | 6/12 | 5/12 | 0 N | 27,7 N |
| FR3guard15, ripetizione con controllo durante l'allineamento | 6/8 | 2/8 | 2/8 | 0 N | 204,9 N |

Il file locale `risultati/FR3_tempi_e_forze15.csv` contiene 107 righe, di cui 16 di riferimento e 91 nuove. Include anche i test interrotti dopo 3 offerte (`FR3moveA15`, arresti indesiderati durante la presa) e 4 offerte (`FR3moveD15`, rotazione del polso più rapida). La colonna `parziale` li distingue dalle serie complete. I file grezzi in `risultati/` sono locali e non vengono versionati.

Per ripetere la prima coppia di prove, dalla radice della repo esegui le due simulazioni in sequenza.

```bash
FR3_PROFILE=presa_8cm OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh prova_8cm_A 0 92
FR3_PROFILE=presa_8cm OGGETTI=mouse,box,can,cube,ball,cup tools/fr3_twin/gemello.sh prova_8cm_B 1 95
python3 tools/fr3_twin/analisi/obiettivo.py profilo=prova_8cm_A,prova_8cm_B
```

Per la coppia `FR3window15` e `FR3windowB15` si aggiunge `BRAIN_PLUS='-p hand_window_settle:=true'` ai due avvii. Il contatto nella prima serie rende questa variante inadatta al trasferimento sul robot.

Per la coppia `FR3unique15` e `FR3uniqueB15` si applicano insieme le seguenti modifiche nel gemello. La distanza scende a 7,5 cm con una durata programmata di 1,1 s. La correzione laterale è limitata a 3 cm e l'ultimo tratto richiede l'allineamento del TCP entro 12 mm. In discesa entra in gioco il controllo di contatto, in chiusura quello sulla forza esterna. Sono soglie del segnale stimato al polso e non limiti del picco sulla persona. Le regole usano una finestra di 0,2 s, considerano l'altezza dal palmo e propongono prese distinte. Il confronto fra queste varianti non isola l'effetto di un singolo parametro.

```bash
(
  export FR3_PROFILE=presa_8cm
  export BRAIN_PLUS='-p hand_window_settle:=true -p pregrasp_m:=0.075 -p hand_descend_time_s:=1.1 -p grasp_pad_track_max_m:=0.03 -p hand_lateral_tol_m:=0.012 -p hand_descend_force_n:=20.0 -p hand_touch_close_m:=0.003 -p grip_pinch_n:=25.0'
  export POSE_PLUS='-p rules_unique:=true -p rules_stand_from_palm:=true -p rules_settle_s:=0.2'
  OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh prova_distinte_A 0 92
  OGGETTI=mouse,box,can,cube,ball,cup tools/fr3_twin/gemello.sh prova_distinte_B 1 95
  python3 tools/fr3_twin/analisi/obiettivo.py distinte=prova_distinte_A,prova_distinte_B
)
```

Durante le prove `FR3unique15` e `FR3uniqueB15` il processo esterno che raccoglieva l'output è terminato con codice 143. I due log di console sono incompleti. Il processo di simulazione nel container scrive direttamente le singole prove in `trials.jsonl`. Le 20 righe sono state recuperate integralmente e verificate contro i due file `summary.txt` e le pose delle serie di riferimento. I metadati dei parametri sono stati recuperati dai processi attivi. Il codice di uscita del simulatore rimane sconosciuto. Le due serie differiscono anche nel testo diagnostico di un arresto per forza durante la chiusura. Il comportamento di riapertura è identico.

### Risultato delle due serie

Le serie con proposte distinte hanno trattenuto **15 oggetti su 20**. In 8 casi la chiusura riuscita è iniziata entro 5 s e in **7 casi su 20** è iniziato anche il sollevamento entro 5 s. Il video locale `risultati/video/FR3_prese_distinte15.mp4` contiene tutte e 20 le offerte. Il profilo da 8 cm aveva dato 12 tenute e 6 sollevamenti entro 5 s, con un picco di 113 N sull'oggetto. Entrambe le coppie hanno registrato 0 N di contatto diretto con la persona. Il campione è piccolo. Il picco sull'oggetto è aumentato e la frequenza di prese rapide resta insufficiente.

La lattina offerta da sinistra ha generato un urto di 204,9 N. Nella ripetizione `FR3guard15` il primo urto avviene a 75,83 s della simulazione durante FOLLOW, mentre il polso ruota verso una nuova posa. Il contatto è tra il dito sinistro e il bordo superiore della lattina. Il ritiro per forza al polso arriva dopo il picco. La correzione che interrompe un'attesa di allineamento in DESCEND se scatta il controllo di contatto non può prevenire quell'impatto in FOLLOW. Nella ripetizione, eseguita senza registrare video e giunti, i parametri della presa e del cervello coincidono con quelli di `FR3unique15`. Gli otto esiti, i tempi di sollevamento e i picchi coincidono. Il nuovo controllo durante l'allineamento è stato esercitato dai test unitari e non è scattato in questa serie.

La configurazione del robot rimane quella di laboratorio. Queste prove non convalidano la consegna fisica con una persona.

## Avvicinamento e selezione delle prese del 16 dicembre

Il confronto parte da `FR3guard15` (8 offerte, seme 0) e `FR3uniqueB15` (12 offerte, seme 1).
La verifica confronta per ciascuna offerta oggetto, identificatore, palmo, punto di consegna,
tipo di offerta, lato, rotazioni e posa iniziale. Le due serie usano la stessa sequenza
dei rispettivi riferimenti. Una durata diversa può cambiare le osservazioni successive.
I pesi della rete restano mm9 e gq5d7. Le varianti intervengono sulla selezione delle
pose, sull'avvicinamento e sulla conferma della presa.

Per contare una presa entro 5 s servono sia l'inizio del sollevamento entro 5 s
dalla prima offerta sia la tenuta finale. La colonna della chiusura indica quando
è partito il comando riuscito. I tentativi falliti restano nel denominatore e nei massimi.
Il picco sulla mano misura il contatto diretto fra robot e persona nel modello.
L'urto sull'oggetto è il massimo contatto con l'oggetto ancora offerto a pinza aperta.
Questi due canali non quantificano la forza trasmessa alla mano attraverso l'oggetto.

| Serie, seme 0 | Tenute | Chiusura entro 5 s | Sollevamento entro 5 s | Picco mano | Urto oggetto |
|---|---:|---:|---:|---:|---:|
| FR3guard15, riferimento | 6/8 | 2/8 | 2/8 | 0 N | 204,9 N |
| FR3sweep244, spazio per la rotazione | 7/8 | 4/8 | 3/8 | 0 N | 74,4 N |
| FR3wait244, attesa della decisione geometrica | 7/8 | 5/8 | 5/8 | 0 N | 83,8 N |
| FR3reach244, 16 candidati | 7/8 | 3/8 | 3/8 | 0 N | 60,4 N |
| FR3palm244, filtro anticipato sul palmo | 6/8 | 6/8 | 4/8 | 0 N | 44,6 N |
| FR3span244, proposte sulla larghezza completa | 7/8 | 7/8 | 3/8 | 0 N | 30,0 N |

Il file locale `risultati/FR3_avvicinamento244.csv` include anche le prove interrotte
in fase di selezione (`parziale=1`) e il percorso dei dati grezzi. In `FR3reach244`
il confronto tra l'orario dell'immagine e quello dei giunti impediva di usare la
cinematica per ordinare le pose. Il controllo ora usa l'orario della decisione.
Su `FR3waitB244` la lattina da destra ha prodotto 159 N sull'oggetto. La serie è
stata interrotta dopo sei offerte. Una configurazione efficace su un solo seme
può quindi dare risultati molto diversi cambiando la posa.

### Tempo di calcolo delle collisioni

Durante un avvicinamento rettilineo senza rotazione nel riferimento della pinza
cambia solo la coordinata z della nuvola. Per ogni punto e per ogni volume della
pinza si può scegliere il campione più vicino lungo z prima di calcolare la distanza.
Restano gli stessi campioni, margini e volumi. Sulle nove viste salvate di
`FR3wait244`, il confronto locale ha restituito gli stessi 2.082 candidati nello
stesso ordine. Lo scarto massimo fra posizione, rotazione, distanza dalla mano
e margine delle dita è stato inferiore a 5 × 10⁻¹⁷ in valore assoluto.

Il file locale `risultati/FR3_geometria244.csv` riporta i tempi di una singola
esecuzione per vista sul PC con le simulazioni in corso. La sola generazione
dei candidati è passata da 15,687 a 2,133 s complessivi, con geometria standard
del test offline, apertura 8 cm e calcolo del margine attivo. Il gemello in
lockstep usa il proprio orologio. I tempi CPU non vengono sottratti alle prese.

Con i volumi ricavati da `d405_extrinsics.yaml` e le proposte per oggetti verticali
attive ho ripetuto il confronto sulle 31 viste di `FR3valid244` e `FR3validB244`.
Il tempo complessivo è sceso da 49,183 a 6,824 s. I 7.322 candidati coincidono
entro lo stesso errore numerico, verificato per ogni vista.

### Verifica sulle due serie complete

In `FR3valid244` e `FR3validB244` il polso usa `rot_omega=5.2`, la posizione
`target_omega=15.0`. La stima di raggiungibilità ordina le proposte già controllate.
Per il palmo laterale senza scheletro D405, `rules_cross_view` richiede i punti
D455 entro 100 ms dal fotogramma, la loro corrispondenza con la profondità
della maschera D405 della mano e i successivi controlli di prossimità.
Entrambe le tazze sono rimaste nella pinza, con sollevamenti a 3,615 e 5,825 s.

La coppia ha trattenuto 17 oggetti su 20, con 11 chiusure e 4 sollevamenti entro
5 s. Su queste 17 tenute, il tempo mediano di inizio dell'ultima discesa è
2,89 s dalla prima offerta. La mediana dalla discesa al comando di chiusura
è 1,48 s e quella dalla chiusura al sollevamento è 1,305 s. Sono mediane
separate. Il tempo mediano al sollevamento è 5,825 s. Il contatto diretto massimo
è 0 N e l'urto a pinza aperta ha raggiunto 96,5 N. Il video locale
`risultati/video/FR3_avvicinamento244.mp4` comprende le 20 offerte, anche quelle fallite.

Il gemello con `GRASP_SIM_FORCE_HOME_S=1` può riportare il braccio alla posa iniziale
tra due prove. In queste due serie lo ha fatto in tutti e 18 gli intervalli.
Fra pallina e tazza da destra nel seme 1, il controllore ha rilevato uno scarto
di 121 mrad e si è riallineato al braccio. Il test non verifica il rientro autonomo
fino alla posa iniziale sul sistema fisico.

### Contatti, chiusura e finecorsa

| Serie | Tenute | Chiusura entro 5 s | Sollevamento entro 5 s | Picco mano | Urto oggetto |
|---|---:|---:|---:|---:|---:|
| Riferimento, due semi | 15/20 | 8/20 | 7/20 | 0 N | 204,9 N |
| FR3valid244 e FR3validB244 | 17/20 | 11/20 | 4/20 | 0 N | 96,5 N |
| FR3shape244 e FR3shapeB244 | 13/20 | 9/20 | 4/20 | 98,54 N | 83,8 N |
| FR3sync244, interrotta | 1/1 | 1/1 | 1/1 | 23,34 N | 0 N |
| FR3wrist244, solo seme 0 | 8/8 | 5/8 | 5/8 | 0 N | 43,7 N |
| FR3motion244, interrotta | 2/3 | 1/3 | 0/3 | 0 N | 37,3 N |
| FR3path244 e FR3pathB244 | 13/20 | 7/20 | 4/20 | 0 N | 86,6 N |

La lattina da sinistra in `FR3shapeB244` ha causato un contatto sul pollice
già in `CONFIRM`, prima della selezione della posa. Il video locale
`risultati/video/FR3_forma244.mp4` include tutte le offerte dei due semi.
In `FR3sync244` il mouse è salito a 3,705 s ma il dito sinistro della pinza
ha toccato l'avambraccio durante la chiusura. Entrambe le varianti sono state scartate.

In `FR3wrist244` il filtro alla pubblicazione della posa controlla anche lo spazio
fra le dita durante la chiusura. Confronta il volume con i punti D455 disponibili
(almeno otto, polso incluso, entro 150 ms dal fotogramma). Al polso assegna
un raggio di 33 mm. I tempi delle due scatole, 16,485 e 12,925 s, includono i
tentativi ripetuti. Il filtro considera la posa di chiusura. Restano da verificare
l'intera traiettoria del braccio e le parti della persona fuori dalla vista.

In `FR3validB244` la somma delle due posizioni delle dita ha raggiunto
−16,87 mm. Il limite di corsa cedeva quando l'oggetto scivolava. Con il passo
di 1 ms, una prova di rilascio da 23 e 40 mm per dito ha dato un minimo di
−13,39 mm con la costante originale di 20 ms e −0,51 mm portandola a due
passi del simulatore. Rimane una piccola compenetrazione numerica.
Forza di chiusura, legge di controllo e contatti con la mano sono invariati.
Il test `grasp_sim/test_finger_limits.py` verifica il finecorsa dopo uno
scivolamento con le dita già in movimento.

Le serie precedenti a `FR3path244` usavano il vecchio finecorsa. Con la versione
aggiornata il filtro di chiusura si ripete anche quando la posa viene traslata
dal movimento del palmo o dal flusso ottico D405. Il confronto con le serie
precedenti comprende dunque modifiche sia al controllo sia al gemello.
Le misure dei giunti in queste due serie danno come apertura minima −0,66 e
−0,64 mm. Il video locale `risultati/video/FR3_percorso244.mp4` comprende tutte le offerte.
Queste prove precedono il riuso dello scheletro D455 nei controlli finali in caso
di maschera D405 corrispondente e il controllo della parte interna del palmo.


### Riproduzione nel gemello

Partendo dal profilo `presa_8cm`, usare le seguenti opzioni solo nel gemello.
I parametri di laboratorio restano separati. Eseguire i comandi dalla radice
della repository con etichette nuove.

```bash
(
  export FR3_PROFILE=presa_8cm
  export BRAIN_PLUS='-p hand_window_settle:=true -p pregrasp_m:=0.075 -p hand_descend_time_s:=1.1 -p grasp_pad_track_max_m:=0.03 -p hand_lateral_tol_m:=0.012 -p hand_descend_force_n:=20.0 -p hand_touch_close_m:=0.003 -p grip_pinch_n:=25.0 -p grasp_turn_clearance:=true -p rot_omega:=4.8 -p follow_goal_band_xy_m:=0.003 -p follow_goal_band_z_m:=0.004 -p grasp_camera_3d:=true'
  export POSE_PLUS='-p rules_unique:=true -p rules_stand_from_palm:=true -p rules_settle_s:=0.2 -p rules_wait:=true -p rules_full_slice:=true -p rules_tilt_w:=1.2 -p rules_fingers_min_deg:=20.0'
  # FR3wait244 usa le opzioni precedenti. Per FR3valid244 e FR3validB244 aggiungere le due righe seguenti.
  export BRAIN_PLUS="$BRAIN_PLUS -p target_omega:=15.0 -p rot_omega:=5.2"
  export POSE_PLUS="$POSE_PLUS -p rules_reach_w:=1.0 -p rules_retry_s:=0.55 -p rules_cross_view:=true"
  OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh prova_prese_A 0 91
  OGGETTI=mouse,box,can,cube,ball,cup tools/fr3_twin/gemello.sh prova_prese_B 1 92
  python3 tools/fr3_twin/analisi/obiettivo.py confronto=prova_prese_A,prova_prese_B
)
```

Per riprodurre `FR3palm244` partire dalle opzioni di `FR3wait244` e aggiungere
a `POSE_PLUS` soltanto `-p rules_reach_w:=1.0 -p rules_retry_s:=0.55 -p rules_palm_filter:=true`.
Per `FR3span244` sostituire l'ultima opzione con `-p rules_upright:=true`.
Il profilo sperimentale può ricalcolare un gruppo di pose interamente scartato.
Una posa già pubblicata interrompe il ricalcolo per quel gruppo.


Per ripetere i parametri di `FR3path244` e `FR3pathB244` aggiungere alle
opzioni di `FR3wait244` le righe seguenti, prima di lanciare i due comandi.
La prima riga corrisponde a `FR3shape244`, le prime tre a `FR3sync244`.
`FR3wrist244` ha gli stessi parametri di `FR3path244` con il codice precedente.

```bash
export POSE_PLUS="$POSE_PLUS -p rules_retry_s:=0.55 -p rules_cross_view:=true -p rules_upright:=true"
export BRAIN_PLUS="$BRAIN_PLUS -p rot_omega:=6.0 -p approach_omega:=7.5"
export POSE_PLUS="$POSE_PLUS -p rules_palm_filter:=true"
export POSE_PLUS="$POSE_PLUS -p closing_wrist_radius_m:=0.033"
```

Per `FR3motion244` la base è `FR3valid244` con `rules_reach_w=3.0`,
`rules_palm_filter=true`, `closing_wrist_radius_m=0.033` e `confirm_above_m=0.22`.
Nessuna di queste varianti sperimentali è stata attivata nel profilo di laboratorio.

## Verifica su 20 offerte con limite di 7 s

**Il profilo di partenza `seconda_vista` supera il limite di 7 s.** Il massimo è 12,915 s. Nelle serie
`FR3view245` e `FR3viewB245` sono riuscite 17 prese su 20. Per 11 delle 17
il sollevamento è iniziato entro 5 s dalla prima offerta. Mediana 4,765 s.
Il picco diretto sulla persona è stato 0 N su tutte le 20 prove, incluse le
tre mancate prese. Il video locale è `risultati/video/FR3_view245.mp4`.

La seconda vista ha recuperato la lattina da sinistra del seme 0 in 11,805 s.
Il cubo successivo ha impiegato 5,645 s. Sono rimasti tre fallimenti. La
scatola da destra del seme 0 e la tazza da sinistra del seme 1 hanno superato
il tempo disponibile. La pinza non ha confermato una presa stabile sulla
lattina da destra del seme 0.

Su tre offerte la pinza aperta ha urtato l'oggetto con un picco di almeno
30 N. Il massimo, 125,1 N sulla lattina da sinistra del seme 1, è avvenuto
in FOLLOW a 87,20 s simulati. Il dito destro ha toccato il bordo prima della
discesa. I 20 scenari sono stati usati nello sviluppo e il simulatore ha
riposizionato il braccio 18 volte fra le offerte. Il profilo non è validato
per una consegna fisica con una persona.

Su 20 offerte con un solo profilo servono almeno 17 tenute, il sollevamento
entro 5 s per più della metà delle tenute, entro 7 s per tutte le tenute
e 0 N di contatto diretto su tutte
le offerte. Per 17 tenute il minimo è 9 sollevamenti in tempo, per 18 o 19
è 10 e per 20 è 11. `analisi/obiettivo.py` riporta l'esito per gruppi di 20.
Ogni gruppo da confrontare deve avere le stesse offerte e gli stessi parametri
fra le due serie. Le prove dedicate e quelle interrotte restano fuori dal gruppo.

Nel modello storico, al rilascio, il movimento imposto alle dita della persona
può produrre spinte artificiali. Per questo il gemello sospende temporaneamente
alcune collisioni fra persona e robot. Inoltre registrava i picchi al centesimo
di newton. Gli zeri storici hanno questi limiti. Con `GRASP_SIM_STRICT_CONTACT=1`
le collisioni robot-persona restano attive anche durante il ritiro. Il modello
conserva le proprie regole sul contatto della mano con l'oggetto appena ceduto.
I nuovi dati mantengono la precisione del valore ricevuto. La misura è il massimo
della norma della forza di un singolo contatto diretto nel modello. Non misura
la forza che attraversa l'oggetto. Nessuna prova del gemello certifica la
sicurezza della consegna fisica.

### Pallina e tazza

In `FR3pathB244` il TCP alla chiusura era a 23 e 22 mm dal centro della
pallina. In entrambe le prove la larghezza continuava a diminuire, senza
conferma della presa. Con `rules_sphere=true` il nodo stima il centro dai
punti di profondità e propone chiusure che passano vicino all'equatore.
Usa la geometria osservata, senza conoscere il nome dell'oggetto o la posa
del simulatore. Rimangono attivi i controlli sulle collisioni e la verifica GQ5.

Nella prova dedicata `FR3ball245` le due prese sono riuscite con sollevamenti
a 4,875 e 3,715 s e picchi registrati di 0 N su mano e oggetto. In `FR3cup245`
è riuscita la tazza da destra in 4,735 s. Per quella da sinistra non è stata
completata la presa. Sono prove precedenti alla modalità con contatti attivi
durante il ritiro. Nella serie mista `FR3centerB245` il mouse ha causato
67,91 N fra un dito della pinza e il palmo. Il profilo è stato scartato.

Sulle registrazioni disponibili ho confrontato la classificazione geometrica con
l'oggetto offerto. Ho selezionato i file creati durante l'esecuzione identificata
dal relativo JSON, escludendo i file rimasti nelle cartelle riutilizzate. Ho
abbinato il tempo del fotogramma all'intervallo simulato di una sola offerta.
Nelle 3.249 viste di 203 serie il filtro ha riconosciuto 339 delle 362 viste
della pallina e nessuna delle 2.887 viste degli altri oggetti. I fotogrammi della
stessa prova sono correlati e alcune osservazioni sono state usate per sviluppare
il metodo. Il file locale `risultati/FR3_sfere245.csv` riporta l'abbinamento.
La classificazione della forma da sola non misura il successo della presa.

### Riproduzione delle prove con contatti durante il ritiro

Per `FR3strict245` e `FR3strictB245` partire dalle opzioni di `FR3wait244`
nella sezione precedente, prima delle due righe riservate a `FR3valid244`.
Il nodo verifica la parte interna del palmo fra polso e nocche e mantiene
l'apertura di controllo anche per il palmo rivolto verso l'alto. L'ultima posa
si può propagare per 200 ms. Il profilo `FR3keep245` conserva la preferenza
per la proposta effettivamente pubblicata dopo i filtri di collisione finché
rimane valida nello stesso gruppo di pose. Cambiano anche le frequenze dei
filtri di posizione e rotazione. Il confronto non isola il singolo effetto.

```bash
export GRASP_SIM_STRICT_CONTACT=1
export POSE_PLUS="$POSE_PLUS -p closing_wrist_radius_m:=0.033 -p rules_sphere:=true -p rules_retry_s:=0.55 -p rules_cross_view:=true -p rules_palm_filter:=true -p propagate_s:=0.20"
# Aggiungere solo per FR3keep245 e FR3keepB245
export POSE_PLUS="$POSE_PLUS -p rules_keep_published:=true"
export BRAIN_PLUS="$BRAIN_PLUS -p rot_omega:=6.0 -p target_omega:=15.0 -p approach_omega:=7.5"
```

Per ogni profilo eseguire le due serie con etichette nuove e valutare la
coppia con `analisi/obiettivo.py`. I risultati locali sono in
`risultati/FR3_prese245.csv`. Le colonne `dedicata`, `parziale` e
`contatti_ritiro_attivi` distinguono gli esperimenti.

### Risultati con contatti attivi durante il ritiro

| Serie | Tenute | Chiusura entro 5 s | Sollevamento entro 5 s | Picco mano | Urto oggetto |
|---|---:|---:|---:|---:|---:|
| FR3strict245 e FR3strictB245 | 16/20 | 10/20 | 4/20 | 38,13 N | 62,7 N |
| FR3keep245 e FR3keepB245 | 17/20 | 14/20 | 8/20 | 0 N | 122 N |
| FR3stable245, solo seme 0 | 5/8 | 5/8 | 2/8 | 112,85 N | 73,7 N |
| FR3smooth245 e FR3smoothB245 | 17/20 | 11/20 | 7/20 | 41,88 N | 73,2 N |
| FR3glide245 e FR3glideB245 | 16/20 | 11/20 | 5/20 | 31,17 N | 28,9 N |
| FR3mid245 e FR3midB245 | 16/20 | 13/20 | 12/20 | 0 N | 125,1 N |
| FR3recover245 e FR3recoverB245 | 16/20 | 13/20 | 12/20 | 0 N | 125,1 N |
| **FR3view245 e FR3viewB245** | **17/20** | **13/20** | **11/20** | **0 N** | **125,1 N** |
| FR3rate245, interrotta | 5/5 | 4/5 | 1/5 | 0,809 N | 34,6 N |
| FR3force245, interrotta | 1/3 | 1/3 | 1/3 | 0 N | 12,1 N |

Il tempo parte dalla prima offerta e comprende i tentativi successivi. Le colonne
dei tempi contano le sole prese riuscite. In `FR3keep245` e `FR3keepB245` serviva
un nono sollevamento entro 5 s. La scatola da sinistra ha impiegato 5,015 s,
anche il valore mediano delle 17 tenute. Per 14 tenute il sollevamento è iniziato
entro 6 s. Le tre mancate prese sono la scatola e la lattina da destra e la
tazza da sinistra. Il picco di 122 N è fra pinza aperta e lattina da sinistra.
Il video locale `risultati/video/FR3_keep245.mp4` mostra tutte le 20 offerte.

Il gemello riposiziona il braccio fra le offerte. Nelle serie `FR3keep245` e
`FR3keepB245` ci sono stati 18 riposizionamenti forzati. Sono prove di sviluppo sui
medesimi scenari. Restano da verificare la generalizzazione e il rientro
autonomo. Il profilo `FR3stable245` aggiunge a `FR3keep245` le opzioni
`-p grasp_switch_n:=18 -p grasp_switch_hold_s:=0.5`. Il contatto con il
pollice è avvenuto durante il ritorno, all'inizio dell'offerta della scatola
da sinistra.

Per `FR3smooth245` e `FR3smoothB245` si aggiungono invece
`-p target_omega:=18.0 -p grasp_settle_s:=0.10 -p grasp_early_yaw_tau_s:=0.45`
a `FR3keep245`. La pallina da sinistra è rimasta in presa, ma il contatto
diretto ha raggiunto 41,88 N. Il processo locale di raccolta si è interrotto
durante la seconda serie. Il container ha proseguito fino all'uscita con codice
zero. Il file `FR3smoothB245.json` indica la provenienza del riepilogo recuperato
dal registro originale delle 12 offerte, dall'ambiente del processo ROS e dagli
eventi Docker. Il log testuale è parziale. Le tracce dei giunti e il video
comprendono anche le ultime offerte.

Altre varianti, ciascuna con una sola modifica rispetto a `presa_75mm` nel gemello

- `FR3glide245` e `FR3glideB245` usano `BRAIN_PLUS='-p hand_descend_time_s:=1.00'`.
  La pallina da sinistra ha registrato il picco di 31,17 N.
- `FR3mid245` e `FR3midB245` usano `BRAIN_PLUS='-p hand_descend_time_s:=1.05'`.
  La mediana dei 16 sollevamenti è 4,430 s. Nel seme 0 sono fallite le prese della
  scatola da destra e delle due lattine. Nel seme 1 è fallita la tazza da sinistra.
- `FR3rate245` usa `BRAIN_PLUS='-p rate:=200.0'` per aggiornare il cervello
  ogni 5 ms, come il pianificatore. Prova interrotta dopo un contatto durante
  la consegna del mouse da sinistra.
- `FR3force245` usa `GRASP_SIM_GRASP_FORCE_N=25` per limitare la forza
  comandata alle dita durante la presa. La scatola e la lattina sono cadute.
  Prova interrotta. Il comando predefinito resta a 40 N. La forza comandata
  alla pinza e la forza di contatto sulla persona sono grandezze distinte.

### Diagnosi della serie con discesa da 1,05 s

Per confrontare il registro delle offerte con le tracce dei giunti occorre
sommare `sim_t0` ai tempi delle fasi di ogni offerta. In
`risultati/FR3_stabilita245.csv` la prima finestra stabile è il primo intervallo
di 200 ms dopo la chiusura in cui l'apertura misurata varia al massimo di 0,5 mm
e le dita si sono mosse di oltre 0,5 mm. È una ricostruzione dai campioni.

Nel seme 1 il mouse da destra richiede 1,770 s per arrivare alla prima finestra
stabile e 2,255 s dalla chiusura al sollevamento. Per la lattina da destra
bastano 0,285 s per la prima finestra, ma la chiusura comincia dopo 12,22 s.
Il cubo da destra sale dopo 5,235 s, quello da sinistra dopo 6,165 s.
La lattina da sinistra sale dopo 4,995 s con un urto di 125,1 N sull'oggetto.

Nel seme 0 l'apertura durante la presa della lattina da destra scende da 56,2 a
49,3 mm fra 34,38 e 37,67 s di simulazione. La conferma continua impedisce di
sollevare mentre le dita si muovono. Per la lattina da sinistra, la D405
continua a localizzare le ossa della mano lontano dal palmo tracciato.

### Recupero della vista

Il gruppo `FR3recover245` aggiunge a `FR3mid245` l'opzione
`POSE_PLUS='-p rules_cross_delay_s:=1.0'`. Se il disaccordo fra lo scheletro
D405 e il palmo persiste, il nodo può usare le ossa D455. Il campione deve
distare al massimo 100 ms dalla vista, essere vicino al palmo e avere riscontro
nella profondità della maschera D405 della mano. Resta attivo il controllo
dei punti vicini all'oggetto. Per la lattina da sinistra del seme 0 mancava
proprio questo riscontro locale.

Il profilo `seconda_vista` aggiunge `-p grasp_view_back_m:=0.065` al cervello.
Se dopo 5 s in FOLLOW manca ancora una proposta, con dati recenti della mano
il bersaglio si sposta verso la base fino a 65 mm a 60 mm/s. Il polso si
inclina verso la mano fino a 20°. Entrambi i nuovi parametri sono a zero
per impostazione predefinita. Il profilo è disponibile solo nel gemello.

### Selezione prima della verifica su oggetti nuovi

Dalla radice della repo, impostare `FR3_PROFILE=seconda_vista` e gli eventuali
`BRAIN_PLUS` e `POSE_PLUS` della variante. Eseguire
`python3 tools/fr3_twin/analisi/screening.py PREFISSO VERSIONE` con due etichette
nuove. Il programma acquisisce il blocco esclusivo in `risultati/tempo7/lock`.
Evitare altri lanci manuali mentre il blocco è attivo.

Per velocizzare le prove impostare anche
`export GRASP_SIM_COMPACT=1 GRASP_SIM_LOCKSTEP_FAST=1` nella shell delle prove.
In modalità compatta si rinuncia al filmato e all'archivio delle nuvole per
il debug. La D455 produce il colore solo quando ha un sottoscrittore.
Se Numba è installato, la modalità compatta applica il rumore e converte
la profondità in millimetri in un solo passaggio, con arrotondamento
identico alla versione NumPy. In sua assenza si usa NumPy.
Il conteggio vettoriale dei messaggi mantiene entrambe le attese del
lockstep. La fisica resta a 1 kHz, i nodi a 200 Hz e le telecamere a
60 e 20 Hz. Si conservano i registri dei giunti e le misure di forza.
Per controllare l'equivalenza usare gli stessi parametri, oggetti e semi
con prefissi nuovi e confrontare con `cmp` i file `.jsonl` di ciascun seme.
Per ripristinare la registrazione completa togliere le due variabili.

Alle 20 offerte dei semi 0 e 1 si aggiungono col seme 6 i nove oggetti
del gruppo b e mouse, box, can, cube. La 46ª offerta completa la coppia del
cubo. Si riportano le prime 45 e tutte le 46. Lo screening richiede almeno
17/20, 39/45 e 40/46, con la maggioranza delle tenute entro 5 s e nessun
contatto diretto. `PASS` richiede un massimo di 7 s. `TOLLERANZA` indica una
sola tenuta tra 7 s esclusi e 7,295 s inclusi. La tolleranza successiva
`TOLLERANZA_1_SU_50` ammette una tenuta oltre 7 s nelle prime 45 offerte,
compreso il sottoinsieme di 20, e nelle 46 a coppie complete. Sulle 146
offerte estese ne ammette fino a tre. Il massimo viene sempre riportato.
La valutazione estesa richiede almeno 125/146 e un minimo dell'80%
in ciascun gruppo. Occorrono 39/48 nel gruppo a, 15/18 nel gruppo b,
34/42 sul palmo, 12/14 in pinch e 20/24 in pugno. Il rapporto riporta
anche le tenute divise per seme.
Il verdetto originale di
`obiettivo.py` resta rigoroso. La soglia secondaria per l'urto è <30 N.

Le 45 offerte di sviluppo riguardano solo 15 oggetti. Per una nuova
verifica stratificata usare `screening.py PREFISSO VERSIONE --campione48`.
Il profilo e il campione vengono fissati prima di partire. Le 20 offerte
di riferimento e le 48 stratificate si valutano separatamente. La verifica
estesa parte con almeno 17/20 e 41/48 e i vincoli su tempi e contatti
rispettati in entrambe le serie. Il rapporto sulle sole 48 offerte è in
`campione48/risultati.md`.

Per valutare
un profilo già congelato su un campione proporzionale dei cinque gruppi
usare `python3 tools/fr3_twin/analisi/campione.py VERSIONE --simulate`.
Il programma legge `screening/parametri.json`, attende il blocco esclusivo
e confronta gli scenari con quelli delle 146 offerte di v75CE. La nuova
esecuzione scrive in `campione48`. Senza `--simulate` estrae le stesse
48 offerte da una serie completa esistente e scrive in `estratto48`.

L’estrazione ha seme 20261218 e mantiene le coppie destra e sinistra.
Sono 16 offerte del gruppo a, 6 del b, 14 sul palmo, 4 in pinch e 8 in
pugno. Il campione comprende 22 oggetti distinti. I 40 oggetti riservati
restano esclusi dalla scelta dei parametri. Per controllare le soglie
finali e i picchi di forza occorre l’intera serie di 146 offerte.

Da v19AB il gemello in lockstep con contatto rigoroso scrive la misura
di ogni offerta al termine del ritiro, anche sull'ultima. Nei log precedenti
il ritiro ricadeva sull'offerta successiva e quello finale era incompleto.
I vecchi risultati rimangono consultabili. Per qualificare una versione
serve `withdrawal_verified` su tutte le righe. Il controllo verifica
la presenza di un campione di forza negli ultimi 50 ms del ritiro.

Lo screening avvia automaticamente le 146 offerte distinte solo dopo il
superamento dei criteri. Su richiesta dell'utente il profilo AD viene
valutato anche se lo screening ha registrato un contatto e 38/45 tenute.
Il risultato dello screening resta negativo.
Sono 48 col seme da 2 a 5, 18 sugli altri nove oggetti col seme 0 e 80 sugli
oggetti mai visti col seme 0 (42 palmo, 14 pinch, 24 pugno). Servono almeno
125 tenute. Le offerte di verifica rimangono separate dallo sviluppo.
Il programma controlla gli hash prima e dopo ogni serie. I dati della
versione sono in `risultati/tempo7/VERSIONE`. La sottocartella `screening`
contiene i parametri, i risultati per oggetto e il dettaglio dei tentativi.

Per ripetere lo screening di AD dalla radice usare
`bash tools/fr3_twin/profili/AD.sh PREFISSO VERSIONE` con nomi nuovi.
Per ripetere BF, usare `bash tools/fr3_twin/profili/BF.sh PREFISSO VERSIONE`.
BF ha superato le 20 offerte di riferimento, ma ha tenuto solo 36 delle
prime 45 nello screening.
Per ripetere BH, usare `bash tools/fr3_twin/profili/BH.sh PREFISSO VERSIONE`.
BH ha tenuto 17/20 e 38/45, con 0 N sulla persona. La valutazione estesa
straordinaria ha dato 79/146 e un picco di 85,798 N sulla persona.
Lo script ripete lo screening e avvia le 146 solo se supera le soglie.
Per CE usare `bash tools/fr3_twin/profili/CE.sh PREFISSO VERSIONE`.
CE ha tenuto 17/20 e 40/45 con 0 N sulla persona e un solo ritardo di
5 ms. Sulle 146 ha tenuto 86 oggetti, 55 entro 5 s e 85 entro 7 s.
Tre offerte hanno registrato un contatto diretto, con picco di 196,7 N.
Il profilo rimane sperimentale. I dati sono in `risultati/tempo7/v75CE`.
Il formato compatto richiede 1 GiB di spazio libero durante lo screening.
La registrazione completa ne richiede 2.
Il file conserva l'ordine originale delle opzioni ROS. Vale l'ultimo
valore per i parametri ripetuti. Il lancio usa soltanto il gemello.

Le opzioni sperimentali non cambiano i valori di laboratorio.
Con `grasp_commit_abs_pad` attivo, `grasp_switch_pad_m` positivo limita
il cambio di presa ai fotogrammi recenti che concordano con il nuovo
punto entro la distanza impostata. Ogni istante conta una volta sola.
Al cambio di orientamento si usa la mediana delle nuove posizioni.
A zero rimane il criterio precedente basato sull'orientamento.
`grasp_switch_pad_after` permette di applicare il controllo della
posizione dopo un numero di cambi già accettati nella stessa offerta.
Il valore predefinito è zero, quindi il filtro, se attivo, vale dal primo cambio.

Nel cervello, `grasp_search_limit_s` limita il tempo per iniziare una
discesa a partire dalla conferma visiva dell’oggetto. A zero è disattivato.
I tentativi successivi condividono la stessa finestra. Dopo la scadenza,
in FOLLOW il robot torna a osservare dall’alto. Una discesa in corso,
la conferma della presa e il sollevamento proseguono con le regole usuali.
Lo scenario valuta comunque l’intera offerta, incluso il ritiro, e misura
i tempi dalla prima offerta della persona. Una rinuncia è un fallimento.

Con `hand_arrival_extra_s` positivo, alla scadenza del tempo di chiusura
il gemello può attendere il TCP che avanza ancora lungo l'asse di presa.
La condizione si applica ai tentativi che altrimenti verrebbero interrotti
con oltre 20 mm di distanza assiale. Richiede allineamento e misure
recenti della forza sotto soglia. Per chiudere occorre restare nella
tolleranza per tutto `hand_close_dwell_s`. Un contatto, la perdita di
allineamento o la scadenza dell'attesa interrompono il tentativo.
A zero, valore predefinito, il comportamento resta invariato.

`hand_abort_rise_m` abilita un rientro verticale dopo una chiusura
non confermata. In RETURN la pinza aspetta l'apertura prima di salire
a polso fermo. Il rientro normale riprende raggiunta la quota richiesta
(con 5 mm di tolleranza) o dopo 1,5 s dalla richiesta di apertura.
Arresto e reazione al contatto hanno precedenza. Il tentativo resta
fallito. Il parametro vale zero fuori dai profili che lo attivano.

`rules_turn_w` usa l'orientamento del TCP ricavato dai giunti.
`rules_rim_reserve_m` limita la profondità di inserimento sul bordo degli
oggetti bassi offerti sul palmo. La stima usa il 98° percentile della
distanza dal bordo nella nuvola, con inserimento fra 7 e 22 mm.
`rules_quality_w` consente di anticipare nella graduatoria una presa
geometrica di qualità superiore. Il punteggio GQ5 moltiplicato per il
peso viene sottratto alla posizione originale. Restano i veti, la priorità
della presa pubblicata ancora valida e l'ordine delle proposte di riserva.
Se il bordo non è raggiungibile in verticale, `rules_rim_lean_deg`
aggiunge una proposta con il polso inclinato verso la base, fino a 20°
e con inserimento massimo di 12 mm. `rules_flat_tilt_deg` limita
l’inclinazione per oggetti alti fino a 65 mm rispetto al palmo rivolto
verso l’alto. `rules_closing_margin_m` richiede spazio anche fra le
dita della pinza rispetto ai punti osservati della mano e alle ossa
stimate. Queste opzioni sono disattivate con valore zero.
`rules_release_margin_m` riserva spazio per le dita in apertura nelle
offerte laterali, usando le misure del tracker. `rules_live_guard`
ripete il controllo dopo la scelta dell'orientamento della D405 e verifica
la cinematica inversa quando è consentito un solo orientamento.
Se la rotazione di 180° della D405 interferisce con le dita in apertura,
il nodo blocca l’orientamento sicuro stimato anche nelle offerte laterali.
`rules_middle_w` pesa la distanza dal centro e `rules_pad_offset_w`
penalizza le prese con i contatti stimati sulle due dita sfalsati.
Con `rules_face_w` positivo, per gli oggetti sul palmo si provano anche
prese con le dita parallele alle facce del parallelepipedo stimato dai
punti. Il peso penalizza la chiusura obliqua. Restano i vincoli sulla
mano e sulla raggiungibilità. Queste stime non garantiscono l'assenza
di contatti.

Con `rules_lift_margin_m` positivo si verifica il volume percorso dalle
dita, dal corpo della pinza e dalla D405 durante un sollevamento verticale
di 12 cm. La verifica considera la mano osservata ferma e comprende la
chiusura. Con `rules_live_guard` si ripete sulle misure della maschera
della mano prima di pubblicare una presa delle regole. Il valore
predefinito è zero. Il calcolo non copre il moto successivo verso casa
né prevede gli spostamenti della mano.

Con il palmo rivolto verso l’alto, se lo spessore osservato lungo la normale
è al massimo 80 mm e la geometria non indica un oggetto in piedi,
`rules_low_tilt_w` positivo sostituisce il peso dell’inclinazione.
`rules_mid_tilt` aggiunge l’approccio intermedio a 22,5° nelle stesse
condizioni. Si applicano i normali controlli su mano, oggetto e
raggiungibilità. Entrambe le opzioni sono disattivate in laboratorio.

Con `rules_keep_published` e `rules_motion_w` positivo, le alternative alla
presa pubblicata vengono ordinate anche per lo spostamento del punto di
presa, del punto di avvicinamento a 75 mm e delle dita aperte. Il peso
moltiplica la somma degli spostamenti in centimetri. La priorità per la
distanza dalla mano viene mantenuta. Il calcolo vale solo all’interno
della stessa decisione geometrica. Il valore predefinito è zero.
Quando si salvano le nuvole con `rules_dump_dir` e il margine di rilascio
è attivo, il campo `sweep` include i punti previsti durante l’apertura
della mano per ripetere il controllo fuori dal gemello.

Con `rules_side_policy_delay_s` non negativo, in assenza di una decisione
geometrica per un’offerta laterale, il nodo può valutare anche proposte
della policy dopo l’attesa indicata. Servono `rules_live_guard`, margine
di apertura positivo, scheletro coerente con il palmo e riscontro nella
maschera D405 della mano. Restano attivi il veto GQ5 e i controlli al
momento della pubblicazione. Il valore predefinito è −1, opzione disattivata.

### Come leggere il risultato storico RU

Le quattro serie RU5–RU8 riportano 77 tenute su 88 offerte di 11 oggetti.
Il 67% corrisponde a 59 chiusure riuscite entro 5 s. Ricostruendo l'inizio
del sollevamento dai tempi CLOSE e HOLD, si contano 31 tenute entro 5 s
e 66 entro 7 s. La mediana al sollevamento è 5,24 s. Il risultato storico
non include la verifica integrale del ritiro. Otto tenute hanno avuto
un urto sull'oggetto di almeno 30 N, con picco di 295,7 N.

### Ripetere il confronto

Per ripetere `FR3view245` e `FR3viewB245` nel gemello dalla radice della repo,
usare etichette nuove. Per `FR3keep245` e `FR3keepB245` sostituire
`seconda_vista` con `presa_75mm`. Entrambi i profili impostano
`GRASP_SIM_STRICT_CONTACT=1`. I pesi restano mm9 e gq5d7.

```bash
(
  export FR3_PROFILE=seconda_vista
  unset POSE_PLUS BRAIN_PLUS
  OGGETTI=mouse,box,can,cube tools/fr3_twin/gemello.sh prese75_A 0 91
  OGGETTI=mouse,box,can,cube,ball,cup tools/fr3_twin/gemello.sh prese75_B 1 92
  python3 tools/fr3_twin/analisi/obiettivo.py prese75=prese75_A,prese75_B
)
```

Il programma conserva i dati descrittivi delle prove storiche. Per esprimere
un verdetto sulle 20 offerte verifica anche i metadati, l'uniformità dei
parametri, le collisioni durante il ritiro e l'assenza di doppioni per
seme e chiave dell'offerta. La pagina locale `risultati/FR3_confronto245.html`
mostra i tempi di ogni offerta e i collegamenti ai video delle serie complete.

## File

| Percorso | Cosa |
|---|---|
| `gemello.sh` | la run con la configurazione finale (variabili del gemello + `grasp_fr3_finale.sh`) |
| `simula.py` | lancia `gemello/sim_franka.launch.py` nel container `franka_ros2`, raccoglie i risultati |
| `installa.sh` | crea il container unico `franka_ros2` (robot vero, gemello, sviluppo) |
| `libera_pc_per_kuka.sh` | ferma i gemelli quando parte una run del KUKA in laboratorio |
| `analisi/` | strumenti sui risultati (tabella sotto) |
| `rigioca/` | gli inseguimenti veri dell'FR3 (22-23/12) rigiocati nel gemello: ritardo e distanza dei tool (sotto) |
| `../../gemello/sim_franka.launch.py` | i processi della run: mondo, scenario, tracker, nodo della presa, cervello, pianificatore |
| `../../grasp_sim/` | `mujoco_world.py` (fisica, camere, persona), `grasp_sim.py` (scenario, percezione simulata, punteggi), `scene.py` (oggetti, camere, offerte), `human/` (corpo e prese della persona), `lockstep_site/` (lockstep e traccia delle righe eseguite) |

## Analisi (`analisi/`)

| Script | Cosa |
|---|---|
| `obiettivo.py NOME=RUN,RUN ...` | tenute, chiusure e sollevamenti entro 5 s, picchi sulla mano e sugli oggetti |
| `tabella.py NOME=RUN,RUN ...` | tenute e tenute senza spinta ≥ 30 N per gruppo |
| `esiti.py RUN` | una riga per consegna: esito, spinte, forze sulla mano |
| `perche.py RUN` | perché ogni consegna fallita è fallita |
| `movimenti.py RUN...` | oscillazioni e su/giù del braccio in FOLLOW |
| `identici.py RUN_A RUN_B` | due run dello stesso seme, prova per prova (verifica dei refactoring) |
| `taglia_obiettivo.py`, `video_unico.py`, `player.py` | clip delle consegne, video unico in fila, player nel browser |
| `rilascio.py ID...` (da `risultati/`) | rilascio robot->persona: aperture giuste, forze, spostamento del braccio |
| `misura_hz.py BAG`, `hz_vivo.py` | frequenze dei topic in un bag / nel gemello acceso |

## Rigiocare le sessioni vere (`rigioca/`)

La mano, l'oggetto e i comandi registrati sul robot entrano nel cervello e nel pianificatore veri; il braccio simulato parte dai giunti
veri. I dati stanno in `risultati/rigioca/` (fuori da git).

1. Sul PC del laboratorio: `python3 gemello/gesto_registrato.py cache SESSIONE/bag RUN.pkl` (i messaggi da rigiocare) e `snello.py`
   (il moto vero, `RUN_reale.npz`, dai segnali già estratti in `experiment_logs/dati_run_fr3`).
2. `CONT=fr3_g1,fr3_g2,fr3_g3 python3 tools/fr3_twin/rigioca/tutti.py`: i 17 inseguimenti, circa 6 minuti con tre container.
3. `python3 tools/fr3_twin/rigioca/confronta.py` nel container `franka_ros2`: ritardo, stesse finestre nei due, e distanza dei tool.

Il robot vero pubblica i giunti nell'ordine 1 3 6 7 2 4 5: vanno riordinati per nome (`ordine` in `tutti.py`).

## Forza della mano dai giunti

Le coppie misurate reggono il braccio, quindi la loro variazione è l'opposto della forza della mano sull'utensile. `give_tau_sign: -1` la
corregge; il default 1 è il comportamento di prima. `GRASP_SIM_R2H_TRACE=1` salva forza e moti di ogni consegna.
