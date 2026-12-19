# TP Actionneur et Automatique Appliquée - 3ème année ESE

**Élaboré par :** Roua Jaouadi, Wejden Hazami, Yahya Kabbasi, Yasmine Chakroun  
**Enseignant :** Nicolas PAPAZOGLOU  

---

## Objectif du TP

Ce TP a pour but de concevoir et valider la commande numérique d'un moteur à courant continu (**MCC MP77S**) piloté par un hacheur en pont en H à partir d'une carte onduleur personnalisée basée sur un microcontrôleur **STM32G431CBU6** :

1. **Séance 1 (parties 6.1 et 6.2) :** Générer 4 signaux PWM complémentaires décalés à 20 kHz avec temps mort matériel, et piloter le rapport cyclique via un shell série (`USART3`).
2. **Séance 2 (parties 6.3, 7.1, 7.2 et 7.3) :** Tester le moteur en boucle ouverte, implémenter la mesure de courant par capteur à effet Hall (en polling puis en DMA synchrone sur la PWM) et la mesure de vitesse par codeur incrémental en quadrature.
3. **Asservissement en boucle imbriquée (cascade) :** Mettre en œuvre une boucle interne rapide de régulation de courant (20 kHz) imbriquée dans une boucle externe plus lente de régulation de vitesse (100 Hz).

---

## Architecture matérielle de notre carte (`2026_kicad_inverter`)

Notre banc utilise une carte onduleur triphasée personnalisée (**`Inverter_MIC4605_SQJQ910EL`**) dont deux bras (**U** et **V**) sont utilisés pour alimenter la MCC en pont en H :

| Sous-système | Composants principaux (schéma KiCad) | Rôle sur la carte |
|---|---|---|
| **Microcontrôleur** | `STM32G431CBU6` (`U102`, UFQFPN48) | Cadencé à **170 MHz** (HSI + PLL) |
| **Drivers de grille** | `MIC4605-1YM` (`U203` × 3) + portes ET `SN74LVC2G08` (`U202`) | Pilotage demi-pont +12 V avec autorisation matérielle `PWM_EN` via l'interrupteur `SW106` |
| **MOSFET de puissance** | `SQJQ910EL` (`U201` × 3, Vishay) | Double MOSFET N par bras avec résistances de grille $R_G = 33\ \Omega$ |
| **Capteurs de courant** | `LEM GO 10-SME/SP3` (`U204` × 3) | Capteurs à effet Hall alimentés en **+3,3 V**, un sur chaque bras (**U**, **V**, **W**) |
| **Mesures de tension** | Pont diviseur $180\ \text{k}\Omega / 10\ \text{k}\Omega$ + `BAT54S` | Mesure des tensions de phase `U_V_Sense`, `V_V_Sense`, `W_V_Sense` |
| **Interface codeur** | `MAX3097ECSE+` (`U104`) | Récepteur différentiel RS-422/RS-485 (`A, /A, B, /B, Z, /Z`) vers `TIM8` |
| **Alimentations** | Buck `WE 171013801` / `173951275` + LDO `AZ1117-3.3` (`U101`) | Génération +12 V, +5 V et +3,3 V depuis le bus puissance |
| **USB / Shell** | USB-C (`J106`) + `USBLC6-2SC6` (`U103`) / STDC14 (`J104`) | Interface série `USART3` (`115200 bauds`) |

---

## Organisation du code STM32

Le projet est généré sous **STM32CubeMX / STM32CubeIDE** (`Inverter_STM32G431CBU6.ioc`) et structuré dans `Core/Src/` :

- `Core/Src/tim.c` : configuration de `TIM1` (PWM 20 kHz + `TRGO`), `TIM4` (base de temps vitesse 100 Hz) et `TIM8` (interface codeur $\times 4$).
- `Core/Src/adc.c` et `Core/Src/dma.c` : configuration de `ADC2` (12 bits, déclenchement matériel sur `TIM1_TRGO`) et `DMA1_Channel2` en mode circulaire.
- `Core/Src/usart.c` : configuration de `USART3` (`PC10`/`PC11`) à `115200 bauds` pour le shell.
- `Core/Src/main.c` : logique applicative (commandes moteur `motor_start`, `motor_stop`, `motor_set_duty`, calibration d'offset `calibrate_current_offset`, régulateurs PI en cascade `pi_step`, shell non bloquant avec ring buffer RX et télémétrie `trace`).

---

## Séance 1 : commande MCC basique (parties 6.1 et 6.2)

### 6.1 Génération des 4 PWM complémentaires décalées

#### Brochage utilisé (`TIM1`)

Les deux bras **U** et **V** du hacheur sont pilotés par le timer avancé **TIM1** (le bras **W** sur `PA10`/`PB15` reste inactif) :

| Signal | Pin STM32 | Fonction TIM1 | Rôle |
|---|---|---|---|
| `PWM_U_H` | `PA8` | `TIM1_CH1` | Bras U, transistor haut |
| `PWM_U_L` | `PB13` | `TIM1_CH1N` | Bras U, transistor bas |
| `PWM_V_H` | `PA9` | `TIM1_CH2` | Bras V, transistor haut |
| `PWM_V_L` | `PB14` | `TIM1_CH2N` | Bras V, transistor bas |

#### Commande complémentaire décalée

Le bras U reçoit le rapport cyclique $\alpha$ et le bras V reçoit le rapport cyclique complémentaire $1 - \alpha$. La tension moyenne aux bornes de la MCC vaut :

$$V_{mot} = (2\alpha - 1) \cdot V_{bus}$$

Ainsi, $\alpha = 50\,\%$ correspond à une tension moyenne nulle (arrêt). Dans le code (`motor_set_duty`), `duty` est écrit dans `TIM1->CCR1` et `MOTOR_PWM_ARR - duty` (`4249 - duty`) dans `TIM1->CCR2`. Pour garantir la recharge des condensateurs bootstrap des drivers `MIC4605-1YM`, le rapport cyclique est borné entre **5 %** (`MOTOR_DUTY_MIN = 212`) et **95 %** (`MOTOR_DUTY_MAX = 4037`).

Pour obtenir une fréquence PWM de **20 kHz** en mode *Center-Aligned* (`TIM_COUNTERMODE_CENTERALIGNED1`) avec `Prescaler = 0` et `Period (ARR) = 4249` sur une horloge à **170 MHz** :

$$f_{PWM} = \frac{f_{clk}}{2 \times (\text{PSC} + 1) \times (\text{ARR} + 1)} = \frac{170\ \text{MHz}}{2 \times 4250} = 20\ \text{kHz} \quad (T_{PWM} = 50\ \mu\text{s})$$

De plus, `RepetitionCounter = 1` assure que `TIM_TRGO_UPDATE` ne se déclenche qu'**une seule fois par période PWM complète** (20 kHz) et non sur les deux extremums (40 kHz).

#### Temps mort (*Dead-Time*)

Pour éviter toute conduction simultanée (*shoot-through*) des deux MOSFET d'un même bras `SQJQ910EL` en tenant compte des résistances de grille $R_G = 33\ \Omega$ et du driver `MIC4605-1YM`, le temps mort matériel de `TIM1` est réglé dans `tim.c` à `DeadTime = 50` :

$$t_{DTS} = \frac{1}{170\ \text{MHz}} \approx 5{,}88\ \text{ns} \implies T_{dead} = 50 \times 5{,}88\ \text{ns} \approx 294\ \text{ns}$$

Cela représente environ **0,59 %** de la période de $50\ \mu\text{s}$, garantissant une commutation sûre sans perte de tension notable.

#### Mesures à l'oscilloscope (sans moteur, sans alimentation de puissance)

Les captures ci-dessous (base de temps $20\ \mu\text{s/div}$, soit $2{,}5\ \text{div} = 50\ \mu\text{s} \rightarrow 20\ \text{kHz}$) confirment la génération des **4 signaux PWM complémentaires décalés** (`D2..D5`), la complémentarité haut/bas sur chaque bras et le décalage entre U et V pour différents rapports cycliques :

- **Validation des 4 signaux PWM complémentaires décalés (`D2..D5`, $\alpha \approx 32\,\%$ / $68\,\%$, $\Delta = 15{,}98\ \mu\text{s}$ à 20 kHz) :**

<div align="center">
  <img src="./images/pwm_complementaires_decalees.png" alt="4 signaux PWM complementaires decales">
</div>

- **$\alpha = 50\,\%$ (`CCR = 2125`) — point d'arrêt ($V_{mot} = 0\ \text{V}$) :**

<div align="center">
  <img src="./images/ccr50.png" alt="PWM 50 pourcent">
</div>

- **$\alpha = 60\,\%$ (`CCR = 2550`) — bras U à 60 % / bras V à 40 % :**

<div align="center">
  <img src="./images/ccr60.png" alt="PWM 60 pourcent">
</div>

- **$\alpha = 70\,\%$ (`CCR = 2975`) — bras U à 70 % / bras V à 30 % :**

<div align="center">
  <img src="./images/ccr70.png" alt="PWM 70 pourcent">
</div>

---

### 6.2 Commande et dialogue par le shell (`USART3`)

Le shell communique via `USART3` (`PC10 = VCP_TX`, `PC11 = VCP_RX`) à **115200 bauds**. Les octets reçus sous interruption (`HAL_UART_Receive_IT`) sont placés dans un ring buffer (`rx_ring`) puis traités dans `while(1)` via `shell_process_uart_rx()` (évitant tout blocage UART dans l'ISR et toute collision `HAL_BUSY`). `HAL_UART_ErrorCallback()` relance automatiquement la réception en cas d'erreur d'overrun.

Commandes disponibles pour la boucle ouverte et le pilotage de base :

| Commande | Action |
|---|---|
| `start` | Réinitialise les régulateurs, fixe le rapport cyclique à 50 % (`2125`) et active les 4 sorties PWM (`TIM1` CH1/CH1N et CH2/CH2N) |
| `stop` | Désactive les 4 PWM et remet les consignes/intégrateurs à zéro |
| `SET_CCR <val>` | Passe en boucle ouverte manuelle et applique directement `val`, borné dans `[212 ; 4037]` (ex. `SET_CCR 2125` = arrêt, `SET_CCR 3000` = 70,6 %) |

---

## Séance 2 : essais moteur, mesures courant/vitesse et boucle imbriquée

### 6.3 & 7.1 Essais moteur en boucle ouverte

#### Branchement

Le moteur **MP77S** ($k = 0{,}14\ \text{V/(rad/s)}$, $R = 0{,}9\ \Omega$, $L = 0{,}5\ \text{mH}$, $J = 0{,}002\ \text{kg}\cdot\text{m}^2$, $\Gamma_0 = 0{,}2\ \text{N}\cdot\text{m}$) est raccordé entre les sorties des bras **U** et **V** du hacheur, avec l'interrupteur `SW106` sur ON et une alimentation de puissance réglée à **24 V** et limitée à **5 A**.

**Problème observé lors de la mise sous tension en boucle ouverte :**
- À l'arrêt, la force contre-électromotrice du moteur étant nulle, un échelon brusque de rapport cyclique provoque un fort appel de courant limité uniquement par la résistance d'induit ($R = 0{,}9\ \Omega$). C'est ce qui justifie l'implémentation de la mesure de courant et de la boucle interne de régulation/limitation de courant ($\pm 5\ \text{A}$).

#### Relevés de vitesse et de courant en boucle ouverte

Lors de la phase de calibration initiale (sous $V_{bus} = 18\ \text{V}$, puis montée à **24 V / 5 A** atteignant $\approx 1100\ \text{tr/min}$ à vide à plein rapport cyclique) :

| Commande (`CCR`) | Rapport cyclique ($\alpha$) | Tension moteur ($V_{mot}$ sous 18 V) | Vitesse mesurée (`get_speed`) | Courant mesuré (`get_current`) |
|---|---|---|---|---|
| `2125` | 50,0 % | $0\ \text{V}$ | $0\ \text{tr/min}$ | $\approx 0\ \text{mA}$ |
| `2550` | 60,0 % | $+3{,}60\ \text{V}$ | $139\text{--}142\ \text{tr/min}$ | — |
| `3000` | 70,6 % | $+7{,}41\ \text{V}$ | $382\ \text{tr/min}$ | — |
| `900` | 21,2 % | $-10{,}38\ \text{V}$ | — | $-1419\ \text{mA}$ |
| `212` | 5,0 % | $-16{,}20\ \text{V}$ | — | $-2225\ \text{mA}$ |

**Analyse des essais en boucle ouverte :**
- **Calibration codeur validée :** entre `CCR = 2550` et `CCR = 3000`, la vitesse augmente de $+242\ \text{tr/min}$ pour $+3{,}81\ \text{V}$, soit une pente de **$63{,}5\ \text{tr/min/V}$**, cohérente avec la constante théorique du MP77S ($60 / (2\pi \cdot 0{,}14) = 68{,}2\ \text{tr/min/V}$).
- **Frottements secs importants :** d'après `constantes_MP77S.m`, le couple de frottement sec vaut $\Gamma_0 = 0{,}2\ \text{N}\cdot\text{m}$, ce qui correspond à un courant de décollement et de maintien à vide $I_0 = \Gamma_0 / k = 0{,}2 / 0{,}14 \approx \mathbf{1{,}43\ \text{A}}$ (en adéquation avec les $-1419\ \text{mA}$ mesurés à `CCR = 900`) et explique le décalage constant d'environ $80\text{--}120\ \text{tr/min}$ en boucle ouverte ainsi que les appels de courant lors d'échelons brusques de tension.

---

### 7.2 Mesure de courant (`LEM GO 10-SME/SP3` + `ADC2` / DMA)

#### Brochage ADC2 sur la carte

Contrairement à d'autres cartes du TP, notre schéma KiCad mesure uniquement les **3 courants de bras** via des capteurs à effet Hall **`GO 10-SME/SP3`** (pas de capteur dédié sur le bus DC) :

| Signal KiCad | Pin STM32 | Canal ADC | Utilité |
|---|---|---|---|
| `U_I_Sense` | `PB2` | `ADC2_IN12` | **Mesure retenue** ($I_{mot} = I_U = -I_V$) |
| `V_I_Sense` | `PA7` | `ADC2_IN4` | Bras V (non utilisé en boucle fermée) |
| `W_I_Sense` | `PA4` | `ADC2_IN17` | Bras W (non utilisé en MCC) |

#### Fonction de transfert

Le `GO 10-SME/SP3` est alimenté en **+3,3 V**, mesure $\pm 25\ \text{A}$ crête avec une sensibilité de **$50\ \text{mV/A}$** autour d'une référence interne $V_{offset} \approx 1{,}65\ \text{V}$ :

$$V_{ADC} = \text{raw} \times \frac{3{,}3}{4095} \quad (\approx 0{,}806\ \text{mV/pas}), \qquad I_{mes} = \frac{V_{ADC} - V_{offset}}{0{,}05} \quad (\approx 16{,}1\ \text{mA/pas})$$

#### Validation en polling puis passage en DMA synchrone sur `TIM1`

1. **Test initial en polling :** après calibration interne (`HAL_ADCEx_Calibration_Start`), la valeur brute au repos a été relevée à **`ADC raw = 2057`** ($V_{offset} = 1{,}6577\ \text{V}$), avec un bruit de quelques LSB ($\approx \pm 50\ \text{mA}$) à l'arrêt mais une dispersion importante dès que la PWM commute.
2. **Chaîne synchrone Timer / ADC / DMA :**
   - `TIM1` (`TIM_COUNTERMODE_CENTERALIGNED1`, `RepetitionCounter = 1`) génère un événement matériel `TIM_TRGO_UPDATE` à **20 kHz exact**, au centre du créneau PWM loin des fronts de commutation.
   - `ADC2` (`ADC_CHANNEL_12`, `ADC_EXTERNALTRIG_T1_TRGO`, `DMAContinuousRequests = ENABLE`) convertit à chaque période PWM.
   - `DMA1_Channel2` (mode `Circular`, `Half Word`) transfère automatiquement la valeur dans `adc2_dma_val` et déclenche `HAL_ADC_ConvCpltCallback()` à **20 kHz**.
   - Au démarrage (`calibrate_current_offset()`), 256 échantillons DMA à PWM arrêtées calibrent automatiquement `current_offset_v` (également relançable par `cal_offset`).

---

### 7.3 Mesure de vitesse (`TIM8` + `TIM4`)

#### Capteur et brochage

Le codeur incrémental différentiel (**1024 impulsions/tour**) passe par le récepteur **`MAX3097ECSE+`** avant d'attaquer **TIM8** en mode encodeur quadrature $\times 4$ (`TIM_ENCODERMODE_TI12`, `Period = 65535`) :

| Signal | Pin STM32 | Fonction TIM8 |
|---|---|---|
| `ENC_A` | `PA15` | `TIM8_CH1` |
| `ENC_B` | `PB8` | `TIM8_CH2` |
| `ENC_Z` | `PB6` | `TIM8_ETR` |

En comptage $\times 4$, la résolution est de $4 \times 1024 = \mathbf{4096\ \text{ticks/tour}}$.

#### Base de temps et calcul de vitesse

D'après `constantes_MP77S.m`, la constante de temps mécanique vaut :

$$T_m = \frac{J}{f} = \frac{0{,}002}{0{,}037 \times 60 / (1000 \times 2\pi)} \approx 5{,}66\ \text{s}$$

La période d'échantillonnage de la boucle vitesse est fixée à **$T_e = 10\ \text{ms}$ ($f_e = 100\ \text{Hz}$)** via **TIM4** (`Prescaler = 170-1`, `Period = 9999` à `170 MHz`), ce qui reste très rapide devant $T_m$ tout en conservant une bonne résolution de comptage sur `TIM8`. À chaque interruption de `TIM4` (`HAL_TIM_PeriodElapsedCallback`), le delta signé 16 bits est lu puis remis à zéro :

$$N\ [\text{tr/min}] = \text{encoder\_sign} \times \frac{\Delta\text{compteur}}{4096 \times 0{,}01} \times 60$$

---

### Asservissement en boucle imbriquée (Vitesse externe + Courant interne)

<div align="center">
  <img src="./images/boucles_imbriquees.png" alt="Architecture de régulation par boucles imbriquées">
</div>

#### Paramètres des deux régulateurs PI (`Core/Src/main.c`)

1. **Boucle interne de courant (20 kHz, $T_{e,i} = 50\ \mu\text{s}$ dans `HAL_ADC_ConvCpltCallback`) :**
   - Gains : `KP_CURRENT = 0.009f`, `KI_CURRENT = 18.0f` ($K_i / K_p = 2000\ \text{s}^{-1} \approx R/L$).
   - Sortie : décalage de rapport cyclique $\Delta\alpha \in [-0{,}45\,;\,+0{,}45]$ autour de $\alpha_0 = 0{,}5$, avec anti-windup par clamping conditionnel (`pi_step()`).
   - **Validation isolée :** la boucle de courant seule (`set_current 900`) s'est stabilisée à `I_mes = 917 mA` (écart $< 2\,\%$).
2. **Boucle externe de vitesse (100 Hz, $T_{e,\omega} = 10\ \text{ms}$ dans `TIM4`) :**
   - Erreur convertie en $\text{rad/s}$ ($\omega = N \cdot 2\pi / 60$).
   - Gains : `KP_SPEED = 0.224f`, `KI_SPEED = 1.40f` (ajusté par rapport au gain initial `0.061f` qui donnait une constante d'intégration de $3{,}67\ \text{s}$ trop lente face au frottement sec $\Gamma_0 = 0{,}2\ \text{N}\cdot\text{m}$).
   - Sortie : consigne de courant $I_{ref}$ saturée à $\pm I_{max} = \pm 5{,}0\ \text{A}$, avec anti-windup et transfert sans à-coup lors du passage `set_current` $\rightarrow$ `speed`.
3. **Priorités d'interruption NVIC :** `DMA1_Channel2` (boucle courant 20 kHz) en priorité `0` $>$ `TIM4` (boucle vitesse 100 Hz) en priorité `1` $>$ `USART3` (shell) en priorité `2`.

#### Commandes shell complètes disponibles

| Commande | Description |
|---|---|
| `start` / `stop` | Démarre (mode courant `I_ref = 0 mA`) ou arrête les PWM |
| `SET_CCR <val>` | Commande manuelle en boucle ouverte (`[212 ; 4037]`) |
| `set_current <mA>` | Teste la boucle interne de courant seule (`[-5000 ; +5000]` mA) |
| `speed <rpm>` | Active la cascade complète vitesse + courant (`[-3000 ; +3000]` tr/min) |
| `get_speed` / `get_current` | Affiche les consignes, mesures (`tr/min`, `mA`, `ADC raw`), `delta` codeur et `CCR` |
| `trace <0\|1>` | Active/désactive un flux CSV toutes les 50 ms (`t_ms,mode,N_ref,N_mes,I_ref_mA,I_mes_mA,CCR`) |
| `enc_sign <1\|-1>` | Inverse le sens logiciel du codeur sans recompiler |
| `pi_w <kp> <ki>` / `pi_i <kp> <ki>` | Modifie les gains PI vitesse ou courant à chaud |
| `cal_offset` | Recalibre l'offset du capteur de courant à l'arrêt |

---

## Bilan d'avancement et problème matériel rencontré

- **Fonctionnalités validées :** génération des 4 PWM complémentaires décalées à 20 kHz avec temps mort, shell `USART3`, pilotage en boucle ouverte sous 18 V et 24 V, mesure de vitesse par codeur `TIM8`/`TIM4` et implémentation complète de l'architecture d'asservissement en cascade (compilation validée sans erreur ni avertissement).
- **Blocage rencontré lors de la validation finale :** malgré l'implémentation complète du code d'asservissement en boucle imbriquée (courant interne + vitesse externe), **un problème matériel sur la carte au niveau du capteur à effet Hall (`GO 10-SME/SP3`)** a perturbé la mesure de courant lors des essais finaux en charge/sous 24 V, empêchant la validation expérimentale complète de la boucle fermée en cascade sur le banc.
