# Come funziona il QP discreto

Il **QP** (*quadratic program*, problema quadratico) sceglie le sette accelerazioni articolari che il controller vuole ottenere con la coppia da inviare. Il costo bilancia il tracking cartesiano e la preferenza articolare, che comprende la riduzione della massa efficace. La modalità `discrete` aggiunge una condizione sul moto previsto. Dopo aver applicato il comando, ogni giunto deve essere ancora entro i limiti e avere spazio per fermarsi.

## Cosa succede a ogni aggiornamento

Il controller calcola il target di tracking e la preferenza di accelerazione usando posizione e velocità misurate. Poi costruisce i vincoli.

1. **Si individua lo stato da cui agirà la nuova coppia.** In Gazebo la coppia inviata all'aggiornamento corrente entra in azione un passo di simulazione dopo. Il controller usa l'ultima coppia già inviata per prevedere posizione e velocità al termine di quel passo.
2. **Si calcola quanta accelerazione si può ancora dare a ciascun giunto.** Per ciascun finecorsa si considera la posizione che il giunto raggiungerebbe dopo un periodo di controllo e la velocità che avrebbe in quel punto. Lo spazio rimasto deve coprire lo spazio di arresto $D_h$, calcolato con la decelerazione disponibile. Se il giunto si allontana da quel finecorsa, per quel lato basta che la posizione prevista resti entro il limite.
3. **Si risolve un solo QP.** Lo spazio di arresto dà un limite inferiore e uno superiore sull'accelerazione di ciascun giunto. Il controller li combina con i vincoli di velocità e passa al solver gli intervalli risultanti e i limiti di coppia. L'accelerazione del ciclo successivo verrà scelta al nuovo aggiornamento. Il calcolo attuale verifica che da quello stato esista ancora la possibilità di frenare.

A 1 kHz la previsione registrata si riferisce a **2 ms dal campione corrente**. Il primo millisecondo copre il ritardo della coppia e il secondo l'applicazione del nuovo comando. Se il QP non trova una soluzione accettabile, il controller termina la prova e passa a una coppia di smorzamento limitata. [Calcolo dei limiti](../fr3_sim/methods/discrete_constraints_qp.py) · [Aggiornamento del controller](../fr3_sim/controllers/weighted_qp_tracking.py)

## Configurazione e scelta dei parametri

Per attivare il metodo, imposta `joint_limit_method: discrete` nella sezione `safety` dello YAML del [circolare](../config/optimized_full_online_qp_circular.yaml) o del [perpendicolare](../config/optimized_full_online_qp_perp.yaml). Il valore predefinito è `braking`.

| Parametro YAML | Funzione in modalità `discrete` |
|---|---|
| `position_margin` | Riduce l'intervallo fisico di **0,06 rad** per lato e definisce il margine operativo usato nella verifica dei campioni misurati. |
| `discrete_position_reserve` | Riserva **0,001 rad** per lato nella predizione, che usa quindi **0,061 rad** dal limite fisico. Serve a coprire piccoli scostamenti dal modello, come quelli osservati durante il contatto. |
| `discrete_braking_deceleration` | Moduli di decelerazione, in rad/s², usati per calcolare $D_h$. I valori predefiniti per i sette giunti sono **[9, 8, 8, 15, 10, 23, 46]**. |

Nella modalità `braking`, $\kappa_p$ fissa quanto la velocità verso il finecorsa può crescere con la distanza residua e $\kappa_v$ regola come quel limite viene fatto rispettare. Il buffer aggiuntivo $m_b$ anticipa l'intervento nel circolare. La modalità `discrete` ricava invece il limite di accelerazione dallo **spazio necessario per fermarsi alla velocità prevista**. Le decelerazioni usate nel calcolo sono state verificate rispetto alle coppie disponibili nel modello sugli stati esaminati. Il calcolo rimane nominale e il confronto con le misure si fa sui log.

## Formulazione matematica

I §§1–2 ricostruiscono la formulazione che verifica soltanto lo stato al prossimo campione. I §§3–6 mostrano come si aggiunge lo spazio di frenata e come si applica il calcolo in Gazebo.

## 1. QP discreto a un passo

### Stato e variabile di decisione

| Simbolo | Significato |
|---|---|
| $k$, $t_k$ | Indice e istante del campione corrente. |
| $h$ | Periodo nominale di controllo. A 1 kHz, $h=0{,}001\,\mathrm{s}$. |
| $q_k$, $v_k$ | Vettori delle posizioni e velocità misurate dei sette giunti, in rad e rad/s. |
| $u_k$ | Vettore di accelerazioni articolari nominali. È la variabile che il QP sceglie, in rad/s². |
| $M_k$ | Matrice di inerzia articolare, valutata in $q_k$. |
| $c_k$, $g_k$ | Vettore delle coppie di Coriolis e centrifughe e vettore delle coppie di gravità. Si valutano allo stato misurato. |
| $q_L$, $q_U$ | Limiti operativi inferiori e superiori di posizione, posti a $0{,}06\,\mathrm{rad}$ dai rispettivi limiti fisici. |
| $V$, $T$ | Limiti sul modulo di velocità e coppia di ciascun giunto, in rad/s e N·m. |

Dal valore scelto di $u_k$ si ricava il comando di coppia $\tau_{\mathrm{cmd}}=M_k u_k+c_k$. Con la compensazione di gravità, la coppia motore nominale è $\tau_{\mathrm{cmd}}+g_k$. Se agisce una coppia esterna $\tau_{\mathrm{ext}}$, per esempio durante un urto, l'accelerazione articolare effettiva $\ddot q$ all'istante $t_k$ è

$$
\ddot q(t_k)=u_k+M_k^{-1}\tau_{\mathrm{ext}}(t_k).
$$

### Vincoli al prossimo campione

Per la predizione nominale si assume che $u_k$ sia l'accelerazione costante durante il periodo $h$. Integrando una volta si ottiene la velocità prevista $v^+$ e integrando una seconda volta la posizione prevista $q^+$

$$
q^+=q_k+h v_k+\tfrac12 h^2u_k,
\qquad
v^+=v_k+h u_k.
$$

I vincoli $q_L\le q^+\le q_U$ e $-V\le v^+\le V$ si combinano in un limite inferiore $L^{\mathrm{disc}}$ e uno superiore $U^{\mathrm{disc}}$ su $u_k$. Ogni limite si calcola separatamente per ciascun giunto

$$
\begin{aligned}
L^{\mathrm{disc}} &=
\max\left(\frac{2(q_L-q_k-hv_k)}{h^2},\,\frac{-V-v_k}{h}\right),\\
U^{\mathrm{disc}} &=
\min\left(\frac{2(q_U-q_k-hv_k)}{h^2},\,\frac{V-v_k}{h}\right).
\end{aligned}
$$

### Obiettivo e vincoli di coppia

Il Jacobiano di posizione della punta $J_k$ trasforma la velocità articolare $v_k$ in velocità cartesiana $J_kv_k$. Siano $p$ la posizione della punta ricavata da $q_k$ e $p_d$, $\dot p_d$, $\ddot p_d$ la posizione, la velocità e l'accelerazione desiderate. Gli errori sono $e_k=p_d-p$ per la posizione e $\dot e_k=\dot p_d-J_kv_k$ per la velocità. Il tracking usa i guadagni proporzionale $K_p$ e derivativo $K_d$ (**PD**). Sottraendo il contributo dovuto alla variazione del Jacobiano, $\dot J_k v_k$, si ottiene il target $b_k$ per $J_k u_k$

$$
b_k=\ddot p_d+K_p e_k+K_d\dot e_k-\dot J_k v_k.
$$

La preferenza articolare $u_{\mathrm{pref},k}$ combina tracking, smorzamento e riduzione della massa efficace. Quando $J_k$ ha rango pieno, la pseudoinversa pesata con l'inerzia $J_{M,k}^{\#}$ dà la soluzione $J_{M,k}^{\#}b_k$ al compito istantaneo $J_k u_k=b_k$. Il proiettore $N_k$ seleziona le componenti nel *null space*, cioè quelle che danno variazione cartesiana nulla. Nelle formule, $I_7$ è l'identità di dimensione 7 e l'apice $\mathsf T$ indica la trasposta

$$
J_{M,k}^{\#}= M_k^{-1}J_k^{\mathsf T}(J_k M_k^{-1}J_k^{\mathsf T})^{-1},
\qquad N_k=I_7-J_{M,k}^{\#}J_k.
$$

Lungo la direzione unitaria $n$, normale alla parete, la massa efficace è $m_n=(n^{\mathsf T}J_kM_k^{-1}J_k^{\mathsf T}n)^{-1}$. Le sue derivate rispetto alle posizioni articolari formano il gradiente $\nabla_q m_n$, calcolato alla posa corrente. Detti $k_{\mathrm{ns}}$ il guadagno di smorzamento e $k_m$ il guadagno di massa al campione, comprensivo della rampa, la preferenza è

$$
u_{\mathrm{pref},k}=J_{M,k}^{\#} b_k
        - k_{\mathrm{ns}}N_k v_k
        - M_k^{-1} k_m N_k^{\mathsf T}\nabla_q m_n.
$$

Durante il rientro circolare si aggiunge il richiamo $k_{q,R}N_k(q_0-q_k)$ verso la posa iniziale $q_0$, con guadagno posturale $k_{q,R}$.

Il QP penalizza sia l'errore di tracking sia la distanza dalla preferenza. Il peso $w$ regola l'importanza relativa del tracking e $\lVert\cdot\rVert_2$ indica la norma euclidea. I moduli e i limiti sui vettori si applicano giunto per giunto

$$
\begin{aligned}
\underset{u_k}{\operatorname{minimize}}\quad &
\tfrac{w}{2}\lVert J_k u_k-b_k\rVert_2^2
+\tfrac12\lVert u_k-u_{\mathrm{pref},k}\rVert_2^2\\
\text{con i vincoli}\quad &
L^{\mathrm{disc}}\le u_k\le U^{\mathrm{disc}},\\
&|M_k u_k+c_k|\le T,\\
&|M_k u_k+c_k+g_k|\le T .
\end{aligned}
$$

Ogni campione usa **OSQP** (*Operator Splitting Quadratic Program*). Il codice combina i due limiti di coppia in un intervallo per giunto. Il solver riceve quindi sette intervalli di accelerazione e sette di coppia, per una matrice di vincolo da $14\times7$. [OSQP](https://osqp.org/docs/) · [Vincoli discreti](../fr3_sim/methods/discrete_constraints_qp.py) · [QP](../fr3_sim/methods/constrained_qp.py) · [Controller](../fr3_sim/controllers/weighted_qp_tracking.py)

## 2. Perché il controllo a un passo può fermare la prova

Un giunto può arrivare al prossimo campione entro il limite di posizione e con una velocità ancora elevata. Se la coppia disponibile permette di frenare solo più lentamente di quanto richieda lo spazio rimasto, i vincoli diventano incompatibili e la prova si arresta.

Nel run perpendicolare, prima del contatto, il giunto 6 avanzava verso il limite operativo a $2{,}72\,\mathrm{rad/s}$ con soli $0{,}00036\,\mathrm{rad}$ di spazio residuo. Restare entro il limite al campione successivo richiedeva almeno $4\,721\,\mathrm{rad/s^2}$ di decelerazione. Considerando il solo limite sul comando di coppia, la decelerazione massima in quello stato era circa $156\,\mathrm{rad/s^2}$. I dati sono in `runs/discrete_constraints_check_20261130_VSAy/validation.json`.

## 3. Spazio necessario per fermarsi dopo il prossimo campione

Per il giunto $i$ consideriamo un limite alla volta. Il segno $\sigma$ vale $+1$ per il limite superiore e $-1$ per quello inferiore. La distanza attuale $d$ dal limite è quindi $q_{U,i}-q_{k,i}$ oppure $q_{k,i}-q_{L,i}$. Usiamo $v=\sigma v_{k,i}$ per la velocità attuale e $z=\sigma u_{k,i}$ per l'accelerazione scelta dal QP. Entrambe sono positive quando puntano verso il limite considerato.

Indichiamo con $s$ la velocità orientata prevista al prossimo campione e con $d^+$ la distanza che resterà allora

$$
s=v+h z,\qquad d^+=d-\tfrac h2(v+s).
$$

Per calcolare lo spazio di arresto consideriamo solo la velocità verso il limite, $s_+=\max(s,0)$. Sia $a>0$ il modulo di decelerazione disponibile per questo giunto, in rad/s². Da $s_+$ applichiamo $m$ periodi a decelerazione piena $a$. Se resta una velocità $r>0$, usiamo un ultimo periodo a decelerazione $r/h$ per arrivare a zero al campione. Il simbolo $\lfloor\cdot\rfloor$ arrotonda all'intero inferiore

$$
m=\left\lfloor \frac{s_+}{a h}\right\rfloor,
\qquad r=s_+-m a h,
$$

Lo spazio di arresto discreto $D_h(s_+;a)$ si ottiene moltiplicando la durata di ogni parte della frenata per la sua velocità media

$$
D_h(s_+;a)=m h\,\frac{s_++r}{2}+h\,\frac{r}{2}.
$$

Il primo termine copre la discesa da $s_+$ a $r$, il secondo da $r$ a zero. Il QP deve lasciare, al prossimo campione, spazio sufficiente per questa frenata

$$
\boxed{d^+\ge D_h(s_+;a).}
$$

Se il giunto al prossimo campione si allontana dal limite considerato, $s_+=0$ e basta che $d^+\ge0$. [Del Prete, limiti articolari nel controllo discreto](https://iris.unitn.it/handle/11572/226150)

Nel caso del §2, anche ipotizzando di poter mantenere $a=156\,\mathrm{rad/s^2}$, fermarsi da $2{,}72\,\mathrm{rad/s}$ richiederebbe circa $0{,}024\,\mathrm{rad}$, molto più dello spazio rimasto.

## 4. Come ricavare i limiti per OSQP

Sostituendo $d^+$ nel vincolo di frenata si separa la parte che dipende dalla velocità futura $s$ da quella nota al campione corrente. Definiamo $G(s)$ come la somma dello spazio di arresto e del termine $hs/2$, e $B=d-hv/2$ come lo spazio disponibile dopo aver sottratto il termine noto $hv/2$. Il vincolo diventa

$$
G(s)=\tfrac12 h s+D_h(\max(s,0);a)\le B.
$$

$G(s)$ cresce con $s$. La massima velocità ammissibile $s_{\max}$ è quindi il valore per cui $G(s_{\max})=B$. Quando $B<0$, si ottiene $s_{\max}=2B/h$ perché lo spazio di arresto per quel lato è zero. Quando $B\ge0$, la funzione è lineare tra le velocità consecutive $j a h$ e $(j+1)a h$, dove $j$ è un intero non negativo. I valori $G(j a h)=a h^2j(j+1)/2$ individuano il tratto in cui cade $B$. Da lì si ricava direttamente $s_{\max}$

$$
j=\left\lfloor\frac{\sqrt{1+8B/(a h^2)}-1}{2}\right\rfloor,
\qquad
s_{\max}=\frac{B+\tfrac12 a h^2j(j+1)}{h(j+1)}.
$$

Poiché $s=v+hz$, la massima accelerazione verso il limite è $z_{\max}(\sigma)=(s_{\max}-v)/h$. Per $\sigma=+1$ si ottiene un limite superiore su $u_{k,i}$. Per $\sigma=-1$, il cambio di segno dà un limite inferiore. Indicando con $L_i$ e $U_i$ gli estremi finali dell'intervallo per il giunto $i$, si ha

$$
\begin{aligned}
L_i &= \max\bigl(L_i^{\mathrm{disc}},-z_{\max}(-1)\bigr),\\
U_i &= \min\bigl(U_i^{\mathrm{disc}},\phantom{-}z_{\max}(+1)\bigr).
\end{aligned}
$$

Il calcolo aggiorna i sette intervalli di accelerazione già usati nel QP. Se un intervallo è vuoto o i limiti sulle coppie lo rendono incompatibile, il QP è inammissibile per quello stato.

**Tra due campioni.** Se il giunto inverte il moto nel periodo corrente, può raggiungere il limite prima di tornare indietro. Quando $v>0$ e $0<d<hv/2$, il controllo anche all'interno del periodo aggiunge il limite $z\le -v^2/(2d)$. Questo impone che la distanza fino al punto di inversione rientri in $d$. Se $v>0$ e $d=0$, il giunto supera il limite all'inizio del periodo con qualunque accelerazione finita.

### Predizione in Gazebo

Il simulatore applica la nuova coppia con un ritardo $\Delta=1\,\mathrm{ms}$. Il controller parte dallo stato in cui inizierà ad agire il nuovo comando. Per calcolarlo usa $\tau_{\mathrm{prev}}$, l'ultima coppia attuatrice già inviata, e la corrispondente accelerazione nominale $u_{\mathrm{prev}}=M_k^{-1}(\tau_{\mathrm{prev}}-c_k)$. Indicando con $\delta=1\,\mathrm{ms}$ il passo di integrazione del simulatore, ottiene la posizione $q_a$ e la velocità $v_a$ all'istante di applicazione

$$
v_a=v_k+\Delta u_{\mathrm{prev}},\qquad
q_a=q_k+\Delta v_k+\tfrac12\Delta(\Delta+\delta)u_{\mathrm{prev}}.
$$

Da questo stato, l'integrazione semi-implicita su un periodo $h$ usa $h(h+\delta)/2$ come coefficiente dell'accelerazione nella posizione. La distanza di arresto integrata con lo stesso schema è $D_h(s_+;a)-\delta s_+/2$. Per $s\ge0$ i termini aggiuntivi si compensano e la formula del §4 resta valida con $B=d-(h-\delta)v/2$. Per $B<0$ si usa $s_{\max}=2B/(h+\delta)$. Le coppie del QP si calcolano col modello valutato in $(q_a,v_a)$. A 1 kHz il vettore previsto nel log è quindi a $2\,\mathrm{ms}$ dal campione misurato.

Il parametro `safety.discrete_position_reserve` restringe l'intervallo usato nella predizione di ulteriori $0{,}001\,\mathrm{rad}$. Serve ad assorbire piccoli scostamenti dal modello nominale osservati durante il contatto. Il margine operativo usato per verificare i campioni misurati resta $0{,}06\,\mathrm{rad}$.

## 5. Come stimare la decelerazione disponibile

Il valore $a$ usato per il giunto $i$ è il suo limite di decelerazione $a_i$. Deve essere disponibile lungo la frenata, anche mentre rallentano gli altri giunti. L'accoppiamento fra le accelerazioni e le coppie è descritto da $M_k$.

Una scelta prudente è cercare intervalli $-a_i\le u_{k,i}\le a_i$ tali che **ogni combinazione** di accelerazioni al loro interno rispetti entrambi i limiti di coppia. Indichiamo con $\ell$ il giunto per il quale controlliamo la coppia e con $R_\ell$ il margine simmetrico ancora disponibile quando $u_k=0$. Per ricavarlo si sottrae al limite $T_\ell$ il maggiore dei due moduli di coppia già richiesti

$$
R_\ell=T_\ell-\max\bigl(|c_{k,\ell}|,\,|c_{k,\ell}+g_{k,\ell}|\bigr).
$$

Il coefficiente $M_{k,\ell i}$ lega l'accelerazione del giunto $i$ alla coppia del giunto $\ell$. Sommando i contributi massimi si ottiene una condizione sufficiente per ciascun giunto $\ell$

$$
\sum_{i=1}^{7}|M_{k,\ell i}|a_i\le R_\ell
\qquad \text{per ogni } \ell.
$$

**Valori offline.** Il codice usa `safety.discrete_braking_deceleration` per fissare gli $a_i$. I valori predefiniti, $[9,8,8,15,10,23,46]\,\mathrm{rad/s^2}$, sono stati verificati con il modello sugli stati registrati dei due esperimenti e su frenate nominali da stati rappresentativi. La verifica copre gli stati esaminati. Durante il controllo gli stessi valori entrano nelle formule del §4.

**Stima puntuale della frenata.** Come estensione possibile, se tutti i margini $R_\ell$ sono positivi, si può partire da valori base $\bar a_i>0$ e scalarli con un fattore comune adimensionale $\lambda_k$. Il giunto con il rapporto più piccolo tra margine e coppia richiesta dai valori base determina il fattore

$$
\lambda_k=
\min_{\ell=1,\ldots,7}
\frac{R_\ell}{\sum_{i=1}^{7}|M_{k,\ell i}|\bar a_i},
\qquad
a_i=\lambda_k\bar a_i.
$$

La formula usa le quantità già valutate dal controller e stima la frenata simultanea disponibile **allo stato corrente**. Per usarla nel calcolo dello spazio di arresto, i valori scelti devono restare disponibili lungo la frenata.

Se al prossimo campione resta lo spazio richiesto e gli stessi $a_i$ valgono lungo tutta la frenata, il QP successivo può scegliere il primo comando della frenata prevista dal §3. Ogni passo di frenata riduce della stessa quantità lo spazio disponibile e quello necessario per fermarsi. Nel modello nominale l'opzione di frenare rimane quindi ammissibile.

Il contatto altera l'accelerazione tramite la coppia esterna definita nel §1 e un ritardo sposta l'istante in cui il comando si applica. Per includere questi effetti servono stime della loro entità e vincoli che ne tengano conto. [Zanolli e Del Prete, limiti articolari con disturbi](https://andreadelprete.github.io/publication/zanolli-2023/)

## 6. Costo per aggiornamento

Con le decelerazioni già configurate, ricavare i limiti di frenata richiede poche operazioni per lato, inclusa una radice quadrata quando $B\ge0$. In Gazebo si aggiungono la previsione durante il ritardo e una valutazione del modello allo stato in cui la coppia entrerà in azione. OSQP riceve sempre sette intervalli di accelerazione e sette di coppia. Il numero di iterazioni può cambiare quando i nuovi limiti diventano attivi.

## Appendice A. Perché il QP usa questi due termini

### Dalla legge di tracking al residuo cartesiano

La legge di tracking del §1 richiede alla punta l'accelerazione $a_{\mathrm{track},k}=\ddot p_d+K_p e_k+K_d\dot e_k$. Per una scelta di accelerazione articolare $u_k$, il modello nominale dà alla punta l'accelerazione $J_k u_k+\dot J_k v_k$. Il residuo $\eta_k$ è la differenza tra l'accelerazione prevista e quella richiesta

$$
\eta_k=(J_k u_k+\dot J_k v_k)-a_{\mathrm{track},k}
      =J_k u_k-b_k .
$$

Il residuo misura quanto il comando scelto si discosta dalla legge di tracking. Nel modello nominale entra nella dinamica dell'errore come

$$
\ddot e_k+K_d\dot e_k+K_p e_k=-\eta_k .
$$

Penalizzare $\|\eta_k\|_2^2$ significa quindi cercare di conservare la dinamica d'errore desiderata anche quando un limite articolare o di coppia costringe il controller a correggere il comando.

### Cosa cambia quando intervengono i vincoli

La preferenza $u_{\mathrm{pref},k}$ combina il tracking con lo smorzamento e la riduzione della massa efficace. Nel rientro circolare include anche il richiamo posturale. Nel modello del §1, i contributi secondari agiscono nel *null space* e vale $J_k u_{\mathrm{pref},k}=b_k$. Se la preferenza rispetta tutti i vincoli, il QP la sceglie perché entrambi i termini del costo valgono zero.

Quando occorre correggere la preferenza, poniamo $\Delta u=u_k-u_{\mathrm{pref},k}$. Il costo si può riscrivere come

$$
\tfrac12\|\Delta u\|_2^2+\tfrac{w}{2}\|J_k\Delta u\|_2^2 .
$$

Il primo termine penalizza la grandezza della correzione articolare. Il secondo ne penalizza l'effetto sull'accelerazione della punta. Così, se il vincolo di frenata limita un giunto, il QP può modificare anche le accelerazioni degli altri giunti per recuperare il moto cartesiano richiesto. Con il solo termine articolare, tracking, smorzamento e riduzione della massa entrerebbero ancora attraverso la preferenza. La correzione si sceglierebbe in base alla sola distanza articolare.

I quadrati danno un costo convesso. Il termine articolare rende il costo strettamente convesso e seleziona un'unica soluzione quando i vincoli ammettono almeno un comando. Il fattore $1/2$ semplifica la derivata. I due YAML impostano $w=1000$ in `tracking.qp_weight`. Il peso è una scelta di progetto e regola il compromesso tra residui espressi in coordinate diverse. I vincoli restano obbligatori e il tracking resta un obiettivo con peso finito. [Configurazione circolare](../config/optimized_full_online_qp_circular.yaml) · [Configurazione perpendicolare](../config/optimized_full_online_qp_perp.yaml)

### Perché il tracking aiuta a mantenere simile la velocità all'impatto

Baseline e optimized ricevono lo stesso riferimento di punta $p_d(t)$ e usano gli stessi guadagni. Se partono dallo stesso stato e realizzano esattamente quella legge nel modello nominale, hanno la stessa dinamica d'errore e quindi la stessa velocità della punta. Quando i vincoli intervengono, il residuo $\eta_k$ agisce come un termine forzante nella dinamica di $e_k$ e $\dot e_k$. Ridurlo lungo l'avvicinamento aiuta a contenere gli errori di posizione e velocità con cui la punta raggiunge il muro.

La velocità che conta per l'urto è la componente verso la parete, $v_n=-n^{\mathsf T}\dot p$. Il riferimento comune per questa componente è $v_{n,d}=-n^{\mathsf T}\dot p_d$. Poiché $\dot e=\dot p_d-\dot p$, l'errore di velocità normale è

$$
v_n-v_{n,d}=n^{\mathsf T}\dot e.
$$

Indicando con $t_B$ e $t_O$ gli istanti degli ultimi campioni prima del contatto, rispettivamente per baseline e optimized, si ottiene

$$
|v_{n,O}(t_O)-v_{n,B}(t_B)|
\le
|n^{\mathsf T}\dot e_O(t_O)|+
|n^{\mathsf T}\dot e_B(t_B)|+
|v_{n,d}(t_O)-v_{n,d}(t_B)|.
$$

I primi due termini sono gli errori rispetto alla velocità desiderata. Il terzo è la variazione della velocità di riferimento fra i due istanti. Durante il tratto a velocità normale costante del perpendicolare, piccoli scarti nel tempo d'arrivo lasciano invariato il riferimento di velocità. Nel circolare la componente normale cambia lungo il percorso, quindi conta anche arrivare al muro nella stessa fase del giro.

Il peso finito $w$ aiuta a contenere queste differenze attraverso il tracking. Il risultato si verifica sui log, perché l'energia cinetica normale d'ingresso $E_n=\tfrac12 m_n v_n^2$ dipende anche dalla velocità effettiva. La soglia predefinita richiede due velocità positive e uno scarto di al più il $5\%$ rispetto al baseline. [Criterio di confronto](../fr3_sim/analysis/compare_runs.py)
