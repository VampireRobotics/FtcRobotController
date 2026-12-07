# BIOBUZZ — Caiet tehnic software

Document de referință pentru subsistemele software ale robotului BIOBUZZ (modul `TeamCode`).
Fiecare capitol descrie arhitectura, parametrii expuși prin FTC Dashboard (`@Config`), fluxul de date
și limitările cunoscute. Toate valorile numerice sunt citite din cod; ce nu e validat pe teren e marcat explicit.

Surse principale: `TeamCode/src/main/java/{autotune, autonomii, hardwareParts, teleOp, util, localization}`.

---

## 0. Arhitectură generală

- **Platformă:** Control Hub (REV), Limelight 3A (detecție și AprilTag), motoare goBILDA, encoder absolut AndyMark HexBore am-5200.
- **Localizare:** PedroPathing `Follower` încapsulat în `localization.PedroLocalization`; coordonate în inch, convenție Pedro (heading 0 = +X).
- **Vizualizare / tuning live:** FTC Dashboard (`@Config`, `TelemetryPacket`, grafice la `http://192.168.43.1:8080/dash`).
- **Persistență:** valorile calibrate sunt scrise în JSON pe Control Hub și reaplicate la inițializarea subsistemelor (vezi cap. 1.4).
- **Tipologie OpMode:** TeleOp (`teleopBioBuzz`, `…Blue`, `…Red`, `TeleOpBluePollenSearchPlusScore`), Autonomie (`AutoBioBuzzBlue`, `AutoBioBuzzCurent`), AutoTune (`autotune.*`), teste (`teleOp/test*`).

| Subsistem | Clasa principală | Hardware |
|---|---|---|
| Sasiu / odometrie roți | `hardwareParts.Sasiu` | 4× DcMotor mecanum, IMU Control Hub |
| Turelă | `hardwareParts.turelaodometrieNew` | motor goBILDA 6000 rpm + absoluteEncoder |
| Encoder absolut turelă | `hardwareParts.absoluteEncoder` | AndyMark HexBore am-5200, ieșire analogică |
| Detecție polen (culoare) | `hardwareParts.limelightBB` | Limelight 3A, pipeline 2 |
| Detecție polen (NN) | `hardwareParts.PolenDetector` | Limelight 3A, pipeline 3 |
| AprilTag | `hardwareParts.limelightBB` (pipeline 0/1) | Limelight 3A |
| Autonomie colectare | `autonomii.ColectorPolenAuto` | — |
| Calcul țintă / coordonate | `util.FieldCoords`, `util.ZoneInterzise`, `hardwareParts.CalculateTarget*` | — |
| Auto-calibrare | `autotune.*` | toate de mai sus |

---

## 1. Auto-tuner (`autotune`)

### 1.1 Scop
Calibrare automată, fără intervenție a pilotului, a parametrilor de control ai: flywheel-ului (`ShooterPSV`),
turelei, transferului, intake-ului și sasiului (TeleOp prin IMU și viteză de roată). Procedura rulează în `LinearOpMode`:
INIT afișează lista de verificări, START pornește secvența fără input de la pilot.

### 1.2 Puncte de intrare (OpMode-uri)

| OpMode | Conținut |
|---|---|
| `AutoTune ALL` | `IntakeTune`, `TransferTune`, `ShooterTune`, `TurretTune`, `DriveTune` (în această ordine) |
| `AutoTune Drive` | `DriveTune` |
| `AutoTune Turret` | `TurretTune` |
| `AutoTune Drive Velocity` | `DriveVelocityTune` — separat, se activează cu `Sasiu.VELOCITY_MODE = true` |
| `AutoTune Verify` | verificare live a câștigurilor încărcate, cu grafice; nu calibrează nimic |

### 1.3 Arhitectură
- **`TuneRunner`** — orchestrator. Activează bulk caching `AUTO` pe toate hub-urile (o tranzacție Lynx per buclă, pentru temporizare regulată în identificarea sistemului). Rulează procedurile în ordine; fiecare rezultat trecut e salvat imediat, deci un eșec nu pierde calibrările anterioare.
- **`TuneProcedure`** — clasă de bază. Contract: `name()`, `section()`, `checklist()`, `setup(HardwareMap)`, `run()`, `stopHardware()`. Gestionează: verificare tensiune minimă de start (`MIN_START_VOLTAGE = 11.5 V`), excepția `Abort` (oprire OpMode, limite de poziție, „nimic nu s-a mișcat”), `stopHardware()` garantat în `finally`, `TuneLog` per procedură.
- **`SysId`** — funcții pure (testabile în `TeamCode/src/test`). Model de motor folosit peste tot:
  `u_eff = kS·sgn(v) + kV·v + kA·a`, unde `u_eff = u · (V_baterie / 12)` (normalizare la 12 V). Estimare prin cele mai mici pătrate.
- **`GainDesign`** — transformă modelele identificate în câștiguri.
  - *Flywheel:* regulator P de ordinul întâi, `tau_cl = tau / (1 + K·kP)`, cu `kP = kV·(tau/tau_cl − 1)`, plafonat de zgomotul filtrat al vitezei (`power jitter ≤ 0.04`). Filtru EMA `velAlpha` ales astfel încât întârzierea lui să fie sub `tau_cl/3`.
  - *Poziție (turelă, heading):* plasare de poli pentru `kA·s² + (kV+kD)·s + kP = 0` ⇒ `kP = kA·ωn²`, `kD = 2ζωn·kA − kV`, `kFF = kV`.
  - *SDK velocity PIDF:* procedura oficială FTC, `F = 32767 / ticks_max/s`, `P = 0.1F`, `I = 0.1P`, `D = 0`.
- **`Refiner`** — căutare greedy pe coordonate, folosită după proiectarea pe model: încearcă fiecare parametru înmulțit cu `up` și `down`, păstrează ce scade costul, oprește la o rundă fără îmbunătățire sau la `BUDGET` evaluări (5–7 în mod curent).
- **`TuneLog`** — un rând pe buclă: grafic live în Dashboard și CSV în `/sdcard/FIRST/autotune/`.

### 1.4 Persistență și aplicare
- Fișier: `/sdcard/FIRST/settings/biobuzz_gains.json`, secțiuni `shooter`, `turret`, `intake`, `transfer`, `drive`, `driveVel`. Fiecare secțiune conține `gains`, `info`, `savedAt`, `batteryVoltage`.
- Scriere atomată: fișier `.tmp` → redenumire; versiunea anterioară e păstrată ca `.bak`.
- `GainStore.applyX()` copiază câștigurile în static-urile `@Config`. O versiune (`savedAt`) se aplică **o singură dată** per sesiune: o modificare live din Dashboard rămâne până la următoarea calibrare.
- Revenire la valorile din cod: ștergerea fișierului sau a unei secțiuni.

### 1.5 Procedurile, pe scurt

| Procedură | Identifică | Calculează | Verificare de siguranță |
|---|---|---|---|
| `ShooterTune` | kS, kV din trepte; τ din răspuns în buclă deschisă; zgomot | kP, `velAlpha`, kI dacă există eroare staționară | fără bile; overshoot ≤ 5 %; eroare staționară ≤ 30 rpm; zgomot ≤ 0.05 |
| `TransferTune` / `IntakeTune` | PIDF per motor | PIDF prin căutare | fără bile; ~30 s |
| `TurretTune` | ramp de breakaway (kS), pulsuri ±40° pentru `u·V/12 = kS·sgn(v)+kV·v+kA·a`, escaladare | kP, kD, kFF = kV; `wn`, `ζ` prin `Refiner` | start cu turela drept înainte (devine 0°); limită ±100°; ~90 s |
| `DriveTune` | rotație pe loc (câștig yaw K, constantă de timp, semnul rotației), rampă înainte (`DRIVE_KS`), picioare înainte/înapoi (`DRIVE_BALANCE`), pași de heading | `HEADING_KP`, `HEADING_KD`, `TURN_YAW_SIGN` | robot pe podea, ~1.5 m liber în față și spate; ~60 s |
| `DriveVelocityTune` | per roată: test de sens la putere mică, viteză maximă la putere totală, pași 40/70/90/40 % | `VEL_F_*`, `P = pFrac·F`, `I = iFrac·P` | roți concordante la ±25 % față de mediană; mod `FLOOR_MODE` (pe podea, deplasări scurte alternante) sau pe blocuri |

### 1.6 Limitări cunoscute
- Tensiunea minimă de 11.5 V oprește calibrarea; bateria trebuie încărcată.
- `AutoTune ALL` nu include `DriveVelocityTune`; aceasta rulează doar separat.
- Calibrarea turelei presupune că encoderul absolut și encoderul motorului sunt cablate corect (vezi cap. 6.4).

---

## 2. Autonomia și colectarea de polen (`autonomii`)

### 2.1 Scop
Autonomia (`AutoBioBuzzBlue`, `AutoBioBuzzCurent`) lansează cele 4 POLLEN preîncărcate, merge la GARDEN-ul de colectare,
strânge POLLEN cu Limelight și revine la aruncare; apoi parchează în LOADING ZONE. Buget de timp: 30 s total.
`AutoLowStartBlue15` este `@Disabled`.

### 2.2 `ColectorPolenAuto` — mașină de stări
Stări: `CAUTA → URMARESTE → INGHITE → RETRAGE → GATA` (enum `Stare`).

- **Intrare:** `PolenSource` (în practică `limelightBB`, pipeline culoare). Ieșire în convenția Pedro: `forward +`, `strafe +` = stânga, `turn +` = trigonometric. Se apelează `update(pose)` în fiecare buclă și apoi `follower.manual(...)`.
- **Proiecție pe teren** (`pozitieBila`): din `ty` și din geometria camerei se calculează distanța pe podea
  `dist = (CAM_INALTIME_IN − RAZA_BILA_IN) / tan(CAM_INCLINARE_JOS_DEG − ty)`, cu `CAM_INALTIME_IN = 6.74`, `RAZA_BILA_IN = 1.4`, deplasarea camerei `CAM_INAINTE_IN = 8.24`, `CAM_STANGA_IN = 1.04`. Detecțiile aflate la mai puțin de 2° sub orizont sau la o distanță mai mare de `DIST_MAX_BILA_IN = 80` inch sunt respinse.
- **Filtrul de admisibilitate** (`bilaPermisa`): respinge bilele pe partea adversarului (regula G402 — `x` față de `MIJLOC_X`), sub cadrul HIVE (G409/G417, cu `MARGINE_HIVE_IN = 3`), lângă un FLOWER (G418, rază `RAZA_FLOARE_IN = 8`), sau în afara terenului.
- **Alegerea țintei:** cost `dist + COST_UNGHI_IN_PER_DEG · unghi`; când există deja o țintă, lock de `RAZA_LOCK_IN` în coordonate de teren, nu în pixeli. Dacă bila iese din cadru (sub intake), robotul continuă spre ea din odometrie până la timeout.
- **Căutare:** evantai limitat `±CAUTARE_DEG` în jurul direcției de start, nu rotire continuă.
- **Condiții de oprire:** `MAX_BILE = 4` (G407, maximum 4 controlate) sau timeout.
- **Siguranță:** robotul nu intră pe partea adversarului și nu intră sub HIVE, indiferent de detecții; verificarea conturului (`ROBOT_FATA_IN = 9.76`, `ROBOT_SPATE_IN = 7.48`, `ROBOT_JUM_LATIME_IN = 5.75`) face previziune de `PREVIZIUNE_IN = 3` / `PREVIZIUNE_ROTIRE_DEG = 8`.

### 2.3 TeleOp: `PolenSearchDrive`
Același principiu, dar în coordonate de cameră (fără proiecție pe teren):
- urmărire: `turn = KP_TURN·tx` (saturat la `MAX_TURN = 0.5`), `forward = FORWARD_SPEED·(1 − |tx|/30)`;
- la `ta ≥ ARRIVE_TA = 6 %`: împingere `PUSH_SPEED = 0.25` timp de `PUSH_MS = 600` ms;
- pierdere scurtă: se ține ultima țintă `LOST_HOLD_MS = 250`;
- cautare în pulsuri: rotire `SEARCH_ROTATE_MS = 250`, pauză `SEARCH_PAUSE_MS = 300`, inversare la fiecare `SWEEP_PULSES = 6`;
- paza de zone: `ZoneInterzise.inainteLiber` oprește mersul înainte înainte de o zonă interzisă (`zonaFrana`).

### 2.4 Limitări cunoscute
- Autonomia folosește pipeline-ul de culoare (`limelightBB`), nu rețeaua neuronală. Vezi cap. 3.
- Constantele de cameră din `ColectorPolenAuto` sunt din CAD; nu există în cod o verificare măsurată pe robotul real.

---

## 3. Detecție polen cu rețea neuronală (`PolenDetector`)

### 3.1 Pipeline-uri Limelight (convenție comună)

| Index | Pipeline | Clasă | Folosit de |
|---|---|---|---|
| 0 | AprilTag roșu (tag 30–37) | fiducial | `limelightBB.modRedTag()` |
| 1 | AprilTag albastru (tag 38–45) | fiducial | `limelightBB.modBlueTag()` |
| 2 | Detecție culoare (threshold galben) | color / detector | `limelightBB` (`PIPELINE_BILE`), autonomie |
| 3 | Rețea neuronală (Neural Detector) | detector | `PolenDetector` (`PIPELINE_POLEN`) |

Alegerea între cele două surse din TeleOp: `USE_NEURAL_DETECTOR` (boolean `@Config`, implicit **`false`** în toate cele patru TeleOp-uri). Când e `true`, se instanțiază `PolenDetector`, altfel `limelightBB`. Ambele implementează `PolenSource`.

### 3.2 Fluxul de date
1. `update()` citește `LLResult`. Dacă pipeline-ul real diferă de cel dorit, comanda `/pipeline-switch?index=N` e retrimisă asincron, cu cooldown (`SWITCH_RESEND_MS = 500`). Clientul HTTP propriu are timeout de conectare de 1000 ms, citire 1500 ms; SDK-ul e folosit ca plan B.
2. Rezultatele sunt respinse dacă sunt vechi (`staleness > STALE_MS = 500`) sau invalide.
3. Filtre aplicate fiecărei detecții:
   - clasa == `CLASS_NAME` (implicit `"polen"`, gol = orice clasă);
   - `confidence ≥ CONF_MIN = 0.5`;
   - `TA_MIN ≤ ta ≤ TA_MAX` (implicit 0–100 %);
   - `ty ≤ TY_MAX_DEG` (implicit oprit = 100°, pentru eliminarea detecțiilor „la orizont”).
4. Scor: `scor(tx, ta) = ta / (1 + |tx| / SCOR_TX_DEG)`, cu `SCOR_TX_DEG = 30`. Favorizează bilele mari și apropiate de centru.
5. Lock: în raza `LOCK_RADIUS_DEG = 8` față de ultima țintă, timp de `LOCK_MS = 500` ms, se păstrează aceeași bilă; altfel se alege scorul maxim.
6. Ieșire: `areBila()`, `getBilaTx/Ty/Ta()`, `getDetectii()` (toate detecțiile din cadru, folosite de autonomie).

### 3.3 Parametri de ajustat la pistă
`CONF_MIN`, `TA_MIN/MAX`, `TY_MAX_DEG`, `STALE_MS`, `SCOR_TX_DEG`, `LOCK_MS`, `LOCK_RADIUS_DEG`, `POLL_HZ = 100`.

### 3.4 Limitări cunoscute
- Rețeaua rulează pe CPU-ul Limelight; FPS-ul mic e tratat prin `STALE_MS`, nu prin predicție.
- Neurala nu e cablată în autonomie.
- Nu există în repo un fișier de model sau o referință la antrenarea lui; numele pipeline-ului („Polen_NN”) vine din comentariile din cod și din interfața Limelight.

---

## 4. AprilTag (pipeline 0/1)

### 4.1 Citire
`limelightBB.citesteTaguri()`: din `getFiducialResults()` se alege fiducialul cu aria cea mai mare (cel mai apropiat). Se expun `areTag()`, `getTagId()`, `getTagTx/Ty/Ta()`.

### 4.2 Utilizare reală în cod
Căutarea în toate sursele din `TeamCode` arată că datele de tag **nu sunt consumate** pentru localizare sau țintire. Singura utilizare este comutarea pipeline-ului:
`teleopBioBuzz`, `teleopBioBuzzBlue`, `teleopBioBuzzRed`, `TeleOpBluePollenSearchPlusScore` apelează `modBlueTag()` / `modRedTag()` după colectarea polenului, ca să revină la pipeline-ul de tag.

### 4.3 Clase vechi
`hardwareParts.limelightBioBuzz` conține o variantă anterioară cu seturile de taguri `RED_TAGS = {30…37}` și `BLUE_TAGS = {38…45}`. Clasa e nefolosită (`@TeleOp` comentat, fără instanțiere în cod).

### 4.4 Limitări cunoscute
- Lipsește o corecție de poziție din tag-uri: orice precizie de localizare vine din odometrie Pedro.
- Mapping-ul de taguri (roșu 30–37, albastru 38–45) e înregistrat în cod, dar nu e verificat automat față de configurația de câmp.

---

## 5. Sasiu (`hardwareParts.Sasiu`)

### 5.1 Hardware
Patru `DcMotor`: `leftFront`, `leftRear` (inversate), `rightFront`, `rightRear`; ZeroPowerBehavior `BRAKE`.
IMU-ul Control Hub (`"imu"`) inițializat cu `RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)`; implicit `FORWARD` / `UP`.

### 5.2 Moduri de comandă
- **Putere brută** (implicit, `VELOCITY_MODE = false`): `Drive(forward, strafe, turn)` mecanum, `setWheelPowers(lf, lr, rf, rr)`.
- **Viteză pe roată** (`VELOCITY_MODE = true`, necesită calibrare `driveVel`): `setWheelVelocities` prin PIDF SDK pe hub, `DRIVE_MAX_TPS` = ticks/s la comandă maximă; PIDF per roată: `F = VEL_F_*`, `P = VEL_P_FRAC·F`, `I = VEL_I_FRAC·P`.

### 5.3 Corecții
- `DRIVE_KS`: putere minimă adăugată peste orice comandă nenulă, ca roata să pornească.
- `DRIVE_BALANCE` = B: stânga `×(1−B)`, dreapta `×(1+B)`, pentru mers drept.
- **Heading lock** (`HEADING_LOCK`): cu stick-ul de rotire lăsat, robotul menține direcția din IMU. `HEADING_KP`, `HEADING_KD`, `HEADING_DEADBAND = 0.05`, `HEADING_MAX_POWER = 0.6`. Direcția se reține abia când viteza de yaw scade sub `HEADING_CAPTURE_RATE = 30` °/s.
- `TURN_YAW_SIGN`: semnul vitezei de yaw pentru `turn > 0` (măsurat de `DriveTune`).

### 5.4 Limitări cunoscute
- `DRIVE_KS`, `DRIVE_BALANCE`, `HEADING_*`, `VEL_*` sunt zero/implicite până la prima calibrare; sasiul funcționează fără ele, dar nu la performanța calibrată.
- Calibrarea IMU-ului depinde de montajul din `IMU_LOGO / IMU_USB`; o schimbare fizică a Control Hub-ului cere re-calibrare.

---

## 6. Turela (`hardwareParts.turelaodometrieNew`)

### 6.1 Principiu
Unghiul dorit al turelei față de robot = `wrap180(atan2(target) − heading_robot) + manualTrim`, cu limite `[MIN_REL_DEG, MAX_REL_DEG] = [−180, 180]`.
Controlul: PD pe eroarea de poziție a turelei citită din encoderul absolut, plus feedforward `kFF · ω_robot` (turela compensează rotația șasiului), plus `kS·sgn(e)` peste zona moartă.

Formule (din `loop()`):
- `p = kP·e + kD·de/dt + ff + kS·sgn(e)`, unde `ff = −ω_robot·kFF` în urmărire;
- `p ← p · (12 / V_baterie)` (compensare de tensiune, dacă `VOLTAGE_COMP`), apoi saturare la `MAX_POWER = 0.8`;
- histerezis de oprire: `TOLERANCE_DEG = 1.0` pentru a intra în „hold”, `RESTART_ERROR_DEG = 2.0` pentru a ieși.

### 6.2 Moduri
- **Urmărire:** `enableSearchOdometrie()` → `turelaStart = true`; țintă din `setTarget(x, y)`.
- **Fixă / emergență:** `enableTurelaFixa()` → turela merge la `FIXA_REL_DEG` (implicit 0°), fără odometrie. Folosită de `AutoTuneVerify` și de `AutoTuneTurret` (ca să păstreze poziția de referință).
- **Trim manual:** `trimLeft/Right()` ±`TRIM_STEP_DEG = 1°`, limitat la `±TRIM_MAX_DEG = 20°`.
- **Gate de siguranță:** `permiteMotor()` trebuie apelat după START; în INIT motorul primește putere 0.
- **Raw (doar auto-tune):** `setRawPower(u)`.

### 6.3 Parametri curenți (valori implicite în cod)
`kP = 0.02`, `kD = 0.0008`, `kFF = 0.0015`, `kS = 0.04`, `MAX_POWER = 0.8`, `ENCODER_FILTER = 0.5`, `RATE_FILTER = 0.3`.

### 6.4 Raportul mecanic și numărarea rotațiilor
- Raport: fulie GT2 30T pe motor → curea → GT2 180T pe turelă, `RAPORT_TURELA = 6`. Encoderul absolut e pe arborele motorului, deci o rotație a turelei înseamnă 6 rotații ale arborelui.
- Encoderul incremental al motorului (28 pași/rotație, `TICKS_MOTOR_PE_ROTATIE`) numără rotațiile întregi; encoderul absolut dă unghiul fin. `FOLOSESTE_ENCODER_MOTOR = true` (implicit). Dacă lipsește cablul de encoder, se folosește diferența citirilor absolute, valabilă doar când arborele face sub o jumătate de rotație per buclă.
- Detecție de salt: `SALT_SUSPECT_DEG = 120`; contorul `SALTURI_SUSPECTE` și `nepotrivireDeg` sunt afișate în telemetrie. Ele indică cablaj greșit sau direcție inversă (`QUAD_DIR`, `ENCODER_DIR`, `MOTOR_DIR`).

### 6.5 Zero și persistență
- `setZeroAici()` memorează unghiul absolut actual ca 0° (turela trebuie să fie dreaptă). Se apelează la constructor dacă nu există zero din autonomie, și în `AutoTuneTurret.setup()`.
- După autonomie, `SharedAutoData.turretZeroDeg` păstrează zero-ul pentru TeleOp.
- `GainStore.applyTurret()` încarcă `kP, kD, kFF, kS` la construcție.

### 6.6 Limitări cunoscute
- Comentariul din cod spune că cursa mecanică e de 270° (±135°), dar limitele software sunt ±180°. Valoarea corectă trebuie verificată pe robot înainte de a fi folosită la cabluri.
- Există și `turelaodometrie` (varianta veche, cu servo) și `TurelaServo`. Sunt păstrate pentru compatibilitate; nu sunt cele active.

---

## 7. Encoderul absolut HexBore (`hardwareParts.absoluteEncoder`)

### 7.1 Specificație
AndyMark **HexBore am-5200**, raport 1:1 cu arborele turelei-motor, ieșire analogică pe portul `"encoder"` (`AnalogInput`).
Ieșirea variază de la 0 la ≈1 V pe o rotație completă; factorul AndyMark până la 3.3 V este `3.125`, deci 360° = `3.3 / 3.125 = 1.056 V`.

### 7.2 Conversie
`angle = voltage · 3.125 / 3.3 · 360°`, calculată în `update()`. `getAngle()` întoarce `(int) angle`, deci fără fracțiune; pentru precizie se folosește `angle` direct (câmpul public).

### 7.3 Limitări cunoscute
- Rezoluția e limitată de convertorul analog al hub-ului; cifrele de rezoluție nu sunt măsurate în repo.
- `getAngle()` trunchiază la întreg. Folosit în cod doar în `testAbsoluteEncoder`, unde e suficient.
- Lipsește filtrare pe citirea analogică în clasă; filtrarea se face în `turelaodometrieNew` (`ENCODER_FILTER`).

---

## 8. Sistemul nou de coordonate și calculul pozițiilor pe teren

### 8.1 Convenția BIOBUZZ (`util.FieldCoords`)
- Origine: pe peretele dinspre alianța **roșie**, la jumătatea terenului pe verticală.
- `X ∈ [0, 144]` inch, crește spre alianța albastră.
- `Y ∈ [−72, +72]`, pozitiv spre partea opusă publicului.
- Heading neschimbat (0 = +X, trigonometric).
- Conversie din sistemul vechi („stânga jos”, origine în colț, văzut dinspre public):
  `x_nou = x_vechi`, `y_nou = y_vechi − 72`; funcțiile `dinStangaJos()` și `inStangaJos()` fac conversia; `ZERO_Y_STANGA_JOS = 72`.

### 8.2 Elemente de teren (estimări de validat)
- `HIVE_X_BLUE = 84.75`, `HIVE_X_RED = 59.25` (centrul terenului ±25.5/2, din figurile manualului).
- `CELL_Y = 13.0`: distanța |Y| a centrului deschiderii CELL-ului de sus.
- `HISTEREZA_Y = 2.0`: histerezis la trecerea robotului peste Y = 0, ca turela să nu tremure la schimbarea coșului.
- Cadrul HIVE: `HIVE_CADRU_JUM_X = 19.5`, `HIVE_CADRU_JUM_Y = 24.75`.
- FLOWER (4 pereți): `{50, 72}`, `{144, 24}`, `{0, −24}`, `{94, −72}`. Valori **estimate**, de măsurat pe teren.

Codul marchează explicit toate cele de mai sus ca „de verificat pe teren”.

### 8.3 Calculul țintei
- **`CalculateTargetRPM`** (aruncare în CELL-ul de sus): țintă la `(HIVE_X, ±CELL_Y)` în funcție de semnul lui Y al robotului, cu histerezis. `inFataCosului = y · parteCos > CELL_Y`. RPM-ul se obține prin interpolare liniară în tabelul `distIn = {24 … 108}` → `rpm = {2500 … 3400}`, filtrat cu `alpha = 0.8`. **Tabelul RPM nu este măsurat**, ci calculat din parametri de geometrie (`DESCHIDERE_*`, `EFICIENTA = 0.45`, diametrul roții); calibrarea e descrisă în comentariul din clasă.
- **`CalculateTargetPower`** (versiunea veche de putere): același mecanism, cu tabel `distIn = {24 … 150}` și `power` măsurat din fotografii.

### 8.4 Zone interzise (`util.ZoneInterzise`)
Două benzi verticale, ambele cu `y ∈ [51, 91]`: `x = 0` și `x = 46` (`A_X_*`, `B_X_*`, `BARA_Y_*`). Fiecare zonă e mărită cu `MARGINE_IN = 8` (jumătate de robot plus siguranță) și `MARGINE_JOS_IN = 4` pe latura de jos.
- `estePeBara(x, y, heading, tx, ta)`: proiectează bila la distanța `DIST_K / √ta` (`DIST_K = 15`, `DIST_MAX_IN = 60`) și verifică dacă segmentul robot→bilă intersectează o zonă (Liang–Barsky).
- `inainteLiber(x, y, heading)`: verifică un segment de `LOOKAHEAD_IN = 8` inch înainte.
- Se folosește doar în `PolenSearchDrive` (TeleOp). Autonomia are propria verificare (cap. 2.2).

### 8.5 Localizare
`localization.PedroLocalization` împachetează `Follower`:
- `update()`: `follower.update()`, apoi pozițiile și heading-ul; `headingDeg = heading + startHeadingDeg` (offset din turelă, dacă nu e blocat).
- `resetPose(pose)`: setează poziția și blochează offset-ul la 0 (folosit din TeleOp la reset).
- Turela primește poziția prin `PoseProvider` (`x, y, heading`), iar `PolenSearchDrive` prin `poseProvider`.

### 8.6 Limitări cunoscute
- Coordonatele de cosuri și FLOWER-e sunt estimări din manual; nu sunt măsurate.
- Există două convenții de coordonate în cod (vechea „stânga jos” și cea nouă); conversiile trebuie folosite explicit.

---

## 9. Verificare și întreținere

| Ce | Unde | Când |
|---|---|---|
| Teste unitare | `TeamCode/src/test/java/autotune/SysIdTest.java`, `hardwareParts/IntakeCurrentDetectorTest.java` | după modificări în `SysId` / `GainDesign` / `IntakeCurrentDetector` |
| Calibrare completă | `AutoTune ALL` | după schimbarea motoarelor, a curelelor sau a bateriei |
| Verificare | `AutoTune Verify` | înainte de meci |
| Log-uri | `/sdcard/FIRST/autotune/*.csv`, `/sdcard/FIRST/settings/biobuzz_gains.json(.bak)` | diagnostic după run |

---

## 10. Întrebări deschise (de închis la echipă)
1. Cursa turelei: 270° (comentariu) sau ±180° (cod)?
2. Tag-urile AprilTag: se vor folosi pentru corecție de poziție, sau rămân doar pentru schimbarea pipeline-ului?
3. Rețeaua neuronală: se trece și în autonomie, sau rămâne doar în TeleOp?
4. Coordonatele FLOWER-elor și ale CELL-urilor: măsurate pe teren?
5. Tabelul RPM din `CalculateTargetRPM`: înlocuit cu valori măsurate?
