package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import autotune.GainStore;
import localization.PedroLocalization;
import util.FieldCoords;

/**
 * Turela BioBuzz: control PIDF pe pozitie + tracking pe odometrie (Pinpoint) SAU pe viziune (HiveVision), independente.
 *
 * Unghiul turelei vine DOAR din HBE (AndyMark HexBore), pe iesirea ANALOGICA, portul analog "absolutehbe"
 * (encoderul motorului nu se mai foloseste):
 *   - HBE e absolut doar pe o rotatie de HBE (360 / HBE_RAPORT grade de turela): cu HBE 1:1 pe turela (HBE_RAPORT = 1)
 *     toata cursa turelei (250 grade) e absoluta; cu HBE pe axul motorului (175/30) doar ~61.7 grade;
 *   - rotatiile de HBE se numara din pasul fata de ultima citire buna (cel mai scurt drum, -180..180), pe un
 *     thread separat care citeste la ~SAMPLER_PERIOD_MS;
 *   - o citire mai departe de GLITCH_DEG de predictie (ultima citire buna + viteza * dt) e ignorata (rampa de
 *     semnal la trecerea prin 0); e acceptata doar daca CONFIRM_SAMPLES citiri la rand stau langa ea;
 *   - 0-ul: daca HBE e calibrat (hbeBiobuzz.ZERO_OFFSET_DEG, OpMode "Calibrare Zero HBE"), init() gaseste 0-ul
 *     ADEVARAT, cu turela pusa oricum la < ~30 grade de fata; altfel pozitia de la init() = 0 (pusa manual exact).
 *
 * Ca numaratoarea sa nu piarda rotatii, HBE nu are voie sa faca mai mult de ~SAFE_HBE_DEG_PER_SAMPLE intre doua
 * citiri: governor-ul limiteaza VITEZA (nu puterea) la SAFE_HBE_DEG_PER_SAMPLE / timpul intre citiri. Puterea poate
 * fi mare (accelerare rapida); viteza maxima depinde doar de cat de des e citit senzorul.
 * Protectii: senzor care nu se misca desi motorul impinge -> FAULT rapid; langa limite viteza spre exterior e
 * limitata la cat se poate frana.
 *
 * Coordonate: sistemul FieldCoords (inch, zero la mijlocul peretelui rosu, heading in radiani, trigonometric).
 * Unghiul turelei: grade fata de fata robotului, pozitiv = trigonometric (spre stanga robotului).
 *
 * Folosire: init() o data (turela drept in fata), apoi in fiecare loop: setTarget(x, y) + update(pose).
 * Totul e neblocant.
 */
@Config
@Configurable
public class TurelaBioBuzz {

    /** FAULT = motor oprit dupa o blocare sau un unghi imposibil (vezi faultReason). */
    public enum Stare { IDLE, HOLD, TRACKING, RETURN_TO_ZERO, FAULT }

    // ================= HARDWARE =================
    /** Rotatii de motor pentru o rotatie de turela (curea 175/30). */
    public static double RAPORT = 175.0 / 30.0;
    /** +1 / -1: daca unghiul citit creste invers fata de sensul trigonometric al turelei, pune -1. */
    public static double ENCODER_DIR = 1.0; // masurat pe robot 2026-12-15 (motor fara putere): cu -1 unghiul scadea spre stanga
    /** +1 / -1: daca puterea pozitiva duce turela in sensul negativ, pune -1. */
    public static double MOTOR_DIR = 1.0;

    // ================= LIMITE =================
    /**
     * Limitele turelei (grade fata de fata robotului), ca sa nu se rupa cablurile.
     * MAX_DEG = stanga (unghi pozitiv), MIN_DEG = dreapta (unghi negativ).
     */
    public static double MIN_DEG = -170.0; //-115.0;
    public static double MAX_DEG = 170.0; //135.0;
    /** Tinta nu se pune mai aproape de limita decat atat; motorul nu mai impinge spre exterior dincolo de ea. */
    public static double LIMIT_BUFFER_DEG = 0.0;
    /** Cand tinta e in zona interzisa (in spatele robotului), nu schimba limita aleasa decat daca cealalta e mai aproape cu atat. */
    public static double CLAMP_HYST_DEG = 10.0;

    // ================= PROTECTIE =================
    /** Unghi citit mai departe de limita decat atat = imposibil fizic: numaratoarea e gresita -> FAULT. */
    public static double IMPOSSIBLE_MARGIN_DEG = 20.0;
    /** Blocare: putere >= STALL_POWER, viteza < STALL_DPS si eroare > STALL_ERR_DEG timp de STALL_TIME_S -> FAULT. */
    public static double STALL_POWER = 0.5;
    public static double STALL_DPS = 5.0;
    public static double STALL_ERR_DEG =2.9; // sub ~5 deg puterea poate fi sub frecarea statica (~0.34) fara sa fie blocata
    public static double STALL_TIME_S = 1.0 ;

    // ================= PIDF =================
    // Valori calculate din masuratorile autotune-ului pe robot (2026-12-16): breakaway 0.31-0.35, Ku 0.234,
    // Tu 0.315 s -> kP = 0.15*Ku, kD = kP*0.2*Tu, kS = 0.7*breakaway. Merg si fara autotune trecut.
    // La constructie se suprascriu cu ce a salvat AutoTuneTurret (GainStore, sectiunea "turretBioBuzz"), daca exista.
    // AutoTune Turret PASS 2026-12-16 19:57 (OS 5.3 deg, settle 0.51 s, sweep RMS 2.7 deg). Tot asa sunt salvate in
    // biobuzz_gains.json (sectiunea "turretBioBuzz"), care are prioritate; valorile de aici raman daca fisierul lipseste.
    public static double kP = 0.0215;    //0.0381469;  // putere / grad de eroare
    public static double kI = 1.0;        // putere / (grad*s); 0 = oprit. Se tuneaza cu "AutoTune Turret kI"
    public static double kD = 0.140; //0.00151; // putere / (grad/s) de eroare de viteza
    public static double kS = 0.101;   // frecare statica (putere), aplicata in afara deadband-ului
    public static double kFF = 0.502;// putere / (grad/s) a tintei (compenseaza rotatia robotului)
    public static double kBias = 0.0421871;

    /**
     * Limita de viteza la apropierea de tinta: |viteza| <= sqrt(2 * APPROACH_DECEL_DPS2 * |eroare|) + APPROACH_MIN_DPS.
     * Daca turela vine mai repede spre tinta, FRANEAZA ACTIV: putere inversa APPROACH_BRAKE_GAIN * (viteza in plus),
     * cel mult APPROACH_BRAKE_MAX. Doar cu putere 0 (log 2026-12-16) turela franea ~1800 grade/s^2 (cablurile o
     * impingeau) si depasea -45 cu 12 grade.
     */
    public static boolean APPROACH_LIMIT = true;
    public static double APPROACH_DECEL_DPS2 = 1500.0;
    public static double APPROACH_MIN_DPS = 30.0;
    public static double APPROACH_BRAKE_GAIN = 0.004; // putere / (grad/s) peste viteza permisa
    public static double APPROACH_BRAKE_MAX = 0.45;
    /** Integratorul lucreaza doar cand eroarea e sub atat (grade). */
    public static double I_ZONE_DEG = 6.0;
    /** Contributia maxima a integratorului (putere). */
    public static double I_MAX = 0.1;

    /**
     * Putere maxima pe motor. Viteza e limitata separat de governor (cat poate numara senzorul). Cu 0.55 turela
     * ajunge deja la ~500 grade/s; mai mult = depasiri mai mari ale tintei (frecarea e mare, breakaway ~0.33).
     */
    public static double MAX_POWER = 0.85;
    /** Intra in deadband sub DEADBAND_DEG, iese peste DEADBAND_EXIT_DEG (histerezis, ca sa nu oscileze). */
    public static double DEADBAND_DEG = 1.0;
    public static double DEADBAND_EXIT_DEG = 2.0;
    /** Compensare la tensiunea bateriei (putere * 12 / V). */
    public static boolean VOLTAGE_COMP = true;

    // ================= SENZOR: HBE analogic =================
    /** Rotatii de HBE la o rotatie de turela. HBE pe axul motorului = 175/30; HBE pe axul turelei = 1. */
    public static double HBE_RAPORT = 175.0 / 30.0; // confirmat 2026-12-17: HBE fix pe axul motorului
    /**
     * Cat de mult are voie sa se miste HBE intre doua citiri (grade de HBE). Cu GLITCH_DEG = 90, simularea
     * (glitch-uri dese la trecerea prin 0) nu pierde nicio rotatie pana la ~30; peste ~35 incepe sa piarda.
     */
    public static double SAFE_HBE_DEG_PER_SAMPLE = 30.0;
    /** Governor-ul incepe sa reduca puterea de la fractiunea asta din viteza sigura. */
    public static double GOVERNOR_SOFT_FRAC = 0.7;
    /**
     * O citire mai departe decat atat (grade de HBE) de unde AR TREBUI sa fie HBE (ultima citire buna + viteza * dt)
     * e suspecta. Pe robot (2026-12-16), la trecerea prin 0 semnalul analogic da 1-2 citiri intermediare (ex. 0.80 V
     * = 273 grade intre 347 si 20): fata de ultima citire buna erau doar -74 grade (trecea de vechiul prag de 90),
     * fata de predictie sunt ~-80 -> prinse.
     */
    public static double GLITCH_DEG = 45.0;
    /** Viteza folosita in predictie e limitata la atatea grade HBE pe citire (o viteza falsa nu strica predictia). */
    public static double PREDICT_MAX_DEG = 40.0;
    /**
     * Acceleratia maxima fizica a turelei (grade/s^2). Viteza calculata nu poate varia mai repede: o singura citire
     * proasta (ex. 0.978 V dupa 1.003 V, inapoi, la trecerea prin 0) nu mai poate intoarce viteza de la +146 la
     * -20 grade/s in cateva ms. Masurat pe robot: frana ~4500, accelerare ~4300.
     */
    public static double MAX_ACCEL_DPS2 = 10000.0;

    /**
     * ANALOG = HBE pe portul analog "absolutehbe" (absolut, dar trece prin 0 la fiecare ~62 grade de turela:
     * numarare de rotatii + filtre de glitch). CUADRATURA = iesirea in cuadratura a HBE in portul de ENCODER al
     * motorului HBE_QUAD_PORT (implicit motorTurela, portul e liber de cand nu mai folosim encoderul motorului):
     * numarata in hardware, nu pierde pasi, fara glitch-uri, fara limita de viteza. Se citeste la constructie.
     */
    public enum ModHBE { ANALOG, CUADRATURA }
    public static ModHBE HBE_MOD = ModHBE.ANALOG;
    /**
     * true = la init/rezero, 0-ul turelei vine din zero-ul calibrat al HBE (hbeBiobuzz.ZERO_OFFSET_DEG, cel mai
     * apropiat de pozitia de acum, turela la < ~30 grade de fata). Fara calibrare (sau false): pozitia de la init = 0.
     */
    public static boolean USE_HBE_ZERO = true;
    public static String HBE_QUAD_PORT = "motorTurela";
    /** Counts pe rotatie de HBE in cuadratura (1024 pulsuri x 4). */
    public static double HBE_CPR = 4096.0;
    /** +1 / -1 doar pentru CUADRATURA: sensul ticks-urilor fata de unghiul analogic (verifica cu testul de senzor). */
    public static double QUAD_DIR = 1.0;
    /**
     * Cate citiri suspecte la rand, apropiate intre ele, trebuie ca un salt sa fie acceptat. Pe robot zgomotul
     * dureaza uneori 2 citiri, de aici 3. O miscare reala de peste GLITCH_DEG intr-o citire nu e posibila cat
     * timp governor-ul tine HBE sub SAFE_HBE_DEG_PER_SAMPLE.
     */
    public static int CONFIRM_SAMPLES = 3;
    /** ...si doar daca saltul tine cel putin atatea ms (o rampa de semnal la trecerea prin 0 e mai scurta). */
    public static double CONFIRM_MS = 30.0;
    /** Filtru pe viteza (1 = fara filtru). */
    public static double VEL_FILTER = 0.6;
    /** Viteza se calculeaza pe cel putin atatea ms. */
    public static double VEL_WINDOW_MS = 10.0;
    /**
     * HBE e citit pe un thread separat, la ~SAMPLER_PERIOD_MS: cu citiri dese viteza sigura a turelei
     * (SAFE_HBE_DEG_PER_SAMPLE / timpul intre citiri) e mult mai mare decat cu o citire pe loop.
     * false = o citire pe loop, in update() (turela mult mai lenta).
     */
    public static boolean USE_SAMPLER_THREAD = true;
    public static double SAMPLER_PERIOD_MS = 3.0;
    /** Cat timp tine minte governor-ul cea mai mare pauza intre citiri (s). */
    public static double DT_WORST_TAU_S = 3.0;
    /**
     * Senzor mort: putere >= DEAD_POWER si unghiul s-a miscat sub DEAD_DEG (grade turela) in DEAD_MS -> FAULT
     * (cablul analog scos / port gresit: tensiunea sta pe loc).
     */
    public static double DEAD_POWER = 0.35;
    public static double DEAD_DEG = 1.0;
    public static double DEAD_MS = 150.0;

    // ================= FRANARE LANGA LIMITE =================
    /**
     * Viteza maxima spre o limita = SOFT_LIMIT_DPS_PER_DEG * distanta pana la ea (grade) + SOFT_LIMIT_MIN_DPS.
     * Daca turela merge mai repede spre exterior, puterea spre exterior e taiata (franeaza, BRAKE).
     */
    public static double SOFT_LIMIT_DPS_PER_DEG = 20.0;
    public static double SOFT_LIMIT_MIN_DPS = 30.0;

    // ================= TRACKING =================
    /** Pas si maxim pentru trim (grade), adaugat peste unghiul spre cos in TRACKING. */
    public static double TRIM_STEP_DEG = 1.0;
    public static double TRIM_MAX_DEG = 15.0;
    /** Filtru pe viteza tintei (pentru kFF). */
    public static double TARGET_RATE_FILTER = 0.3;
    /** Salt de tinta peste atat (grade intr-un loop) = schimbare de cos / limita, nu miscare: nu intra in kFF. */
    public static double TARGET_JUMP_DEG = 15.0;
    /**
     * De unde vine tinta in TRACKING. Cele doua surse sunt complet independente:
     *   ODOMETRIE = pozitia robotului (Pinpoint) + coordonatele cosului (setTarget), fara camera;
     *   VIZIUNE   = AprilTag-urile HIVE-ului (HiveVision), fara pozitia robotului;
     *   AUTO      = viziune cand vede cosul, altfel odometrie (si invers, daca odometria lipseste).
     */
    public enum SursaTinta { AUTO, ODOMETRIE, VIZIUNE }
    public static SursaTinta SURSA = SursaTinta.AUTO;
    /** AUTO: dupa ce viziunea revine, o foloseste abia dupa atatea ms stabile (fara comutari de la un cadru izolat). */
    public static double VIZIUNE_CONFIRM_MS = 100.0;
    /** RETURN_TO_ZERO trece in HOLD cand e in deadband si viteza turelei e sub atat (grade/s). */
    public static double SETTLE_DPS = 10.0;
    /** Dupa atatea ms nemiscata, eroarea curenta e raportata ca "eroare la oprire". */
    public static double SETTLED_MS = 300.0;

    // ================= HARDWARE OBJECTS =================
    public final DcMotor motorTurela;
    public final hbeBiobuzz encoder;        // HBE pe portul analog "absolutehbe" (null in CUADRATURA daca lipseste)
    public final DcMotor hbeQuad;           // portul de encoder cu HBE in cuadratura (null in ANALOG)
    public final ModHBE mod;                // modul citit la constructie
    private VoltageSensor batterySensor = null;

    // ================= STARE (publica pentru telemetrie / auto-tune) =================
    public Stare stare = Stare.IDLE;
    public double voltage;          // tensiunea HBE (V)
    public double hbeRawDeg;        // unghiul HBE in rotatia curenta (0..360)
    public double hbeTotalDeg;      // unghiul HBE cu rotatiile numarate
    public int rotatii;             // rotatii de HBE numarate de la init
    public double angleDeg;         // unghiul turelei fata de fata robotului
    public double turretVelDegS;    // viteza turelei
    public double targetDeg;        // tinta curenta (deja adusa in limite)
    public double errorDeg;
    public double power;
    public double aimFieldDeg = Double.NaN; // unghiul spre cos in coordonatele terenului
    public int glitchCount = 0;      // citiri ignorate (inofensive daca forcedAccepts ramane 0)
    public int forcedAccepts = 0;    // salturi mari confirmate (miscare foarte rapida): aici se poate pierde o rotatie
    public double lastGlitchRawDeg = Double.NaN, lastGlitchV = Double.NaN, lastGlitchDevDeg = Double.NaN;
    public int speedLimitHits = 0;
    public double speedLimitDegPerS = 0; // viteza maxima sigura a turelei in momentul asta
    public int softLimitHits = 0;    // de cate ori a franat langa limite
    public int approachHits = 0;     // de cate ori a franat la apropierea de tinta
    public String faultReason = "";
    private double stallTimeS = 0;
    public double settledErrorDeg = Double.NaN; // eroarea dupa ce turela s-a oprit
    private long stillSinceNs = 0;
    public double loopMs = 0;            // timpul loop-ului principal (intre doua update)
    public double sampleMs = 0;          // timpul dintre ultimele doua citiri ale HBE
    public double maxSampleMs = 0;       // cel mai mare timp intre citiri de la init
    /** 0 = citire normala, 1 = ignorata (glitch), 2 = salt acceptat dupa confirmare. Pentru log. */
    public int lastSampleFlag = 0;
    public volatile String samplerError = "";

    public static boolean zeroFromHbe = true; // init a folosit zero-ul calibrat al HBE
    public static double zeroCorrDeg = 0.0;      // unghiul turelei la init, fata de 0-ul adevarat (grade turela)

    private double hbeZeroDeg;
    private double hbeVelDegS = 0;
    private boolean sensorStarted = false;
    private double lastGoodRawDeg = 0;
    private final Object lock = new Object();
    private Thread sampler = null;
    private volatile boolean samplerRunning = false;
    private volatile long lastMainNs = 0;
    private long velWinNs = 0;
    private double velWinTotal = 0;
    private double pendingRawDeg = Double.NaN;
    private int pendingCount = 0;
    private long pendingStartNs = 0;
    private long lastSampleNs = 0;
    private long lastGoodNs = 0;
    private double dtWorst = 0.02;
    private double deadAngle = 0;
    private long deadSinceNs = 0;
    private long lastUpdateNs = 0;

    private double holdTargetDeg = 0;
    private double holdRateDegS = 0;
    private double trimDeg = 0;
    private double goalX = Double.NaN, goalY = Double.NaN;
    private double lastAimRel = Double.NaN;
    private double targetRateDegS = 0;
    private int clampedSide = 0; // 0 = tinta in limite, +1 / -1 = tinta tinuta la limita MAX / MIN

    private double integral = 0;
    private boolean inDeadband = false;

    // ---- viziune (optionala) + istoric unghi pentru latenta camerei de pe turela ----
    private HiveVision vision = null;
    public double aimOdoDeg = Double.NaN;     // unghiul dorit din odometrie (fara trim)
    public double aimVizDeg = Double.NaN;     // unghiul dorit din viziune (fara trim)
    public String sursaActiva = "-";
    private long vizValidSinceNs = 0;
    private static final int ISTORIC = 64;
    private final long[] istNs = new long[ISTORIC];
    private final double[] istDeg = new double[ISTORIC];
    private int istHead = 0, istCount = 0;

    public TurelaBioBuzz(HardwareMap hw) {
        motorTurela = hw.get(DcMotor.class, "motorTurela");
        motorTurela.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurela.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTurela.setDirection(DcMotorSimple.Direction.REVERSE);
        motorTurela.setPower(0);
        mod = HBE_MOD;
        if (mod == ModHBE.CUADRATURA) {
            hbeQuad = HBE_QUAD_PORT.equals("motorTurela") ? motorTurela : hw.get(DcMotor.class, HBE_QUAD_PORT);
            hbeBiobuzz a = null;
            try { a = new hbeBiobuzz(hw); } catch (RuntimeException ignored) { } // telemetrie + zero calibrat
            encoder = a;
        } else {
            hbeQuad = null;
            encoder = new hbeBiobuzz(hw);
        }
        for (VoltageSensor vs : hw.getAll(VoltageSensor.class)) { batterySensor = vs; break; }
        GainStore.applyTurretBioBuzz(); // coeficientii salvati de AutoTuneTurret
    }

    // ================= COMENZI PUBLICE =================

    /**
     * Fixeaza 0-ul, apoi tine 0. HBE calibrat: turela la < ~30 grade de fata, 0-ul e cel adevarat (din offset).
     * Necalibrat: turela TREBUIE sa fie exact drept in fata, pozitia de acum devine 0.
     */
    public void init() {
        synchronized (lock) {
            sensorStarted = false;
            glitchCount = 0;
            forcedAccepts = 0;
            maxSampleMs = 0;
            speedLimitHits = 0;
            sampleOnce(); // pozitia de acum = 0
            applyHbeZero(); // ...sau, daca HBE e calibrat, 0-ul adevarat (cel mai apropiat de pozitia de acum)
        }
        softLimitHits = 0;
        readSensor();
        deadAngle = angleDeg;
        deadSinceNs = 0;
        holdAt(0.0);
    }

    /** Porneste urmarirea cosului (tinta vine din setTarget + pozitia din update). */
    public void startTracking() {
        if (stare == Stare.IDLE) return;
        stare = Stare.TRACKING;
        lastAimRel = Double.NaN;
        targetRateDegS = 0;
        clampedSide = 0;
        resetController();
    }

    /** Opreste tracking-ul: turela ramane pe loc, tinuta de PIDF. */
    public void stopTracking() {
        if (stare == Stare.IDLE) return;
        holdAt(angleDeg);
    }

    /** Urgenta: opreste tracking-ul si duce turela la 0 (pozitia de la init), apoi o tine acolo. */
    public void returnToZero() {
        if (stare == Stare.IDLE) return;
        stare = Stare.RETURN_TO_ZERO;
        targetRateDegS = 0;
        resetController();
    }

    /** Reseteaza pozitia robotului in localizare (Pinpoint prin Pedro), apoi reia tracking-ul de la noua pozitie. */
    public void resetPose(PedroLocalization localization, Pose resetPose) {
        if (localization != null) localization.resetPose(resetPose);
        startTracking();
    }

    /** Tine turela la un unghi fix (grade fata de robot). Folosit de HOLD si de auto-tune. */
    public void holdAt(double deg) {
        followAt(deg, 0.0);
    }

    /**
     * HOLD cu tinta in miscare: unghiul tintei + viteza ei (grade/s), ca in TRACKING (kFF si kD lucreaza pe viteza
     * tintei). Folosit de auto-tune ca sa testeze kFF fara odometrie.
     */
    public void followAt(double deg, double rateDegS) {
        holdTargetDeg = Range.clip(deg, MIN_DEG + LIMIT_BUFFER_DEG, MAX_DEG - LIMIT_BUFFER_DEG);
        if (stare != Stare.HOLD) resetController();
        stare = Stare.HOLD;
        holdRateDegS = rateDegS;
        targetRateDegS = 0;
    }

    /**
     * Re-zero: turela TREBUIE pusa manual drept in fata. Pozitia de acum devine 0 (ca la init), iese din FAULT
     * si tine 0. Folosit cand numaratoarea s-a stricat.
     */
    public void rezero() {
        faultReason = "";
        stare = Stare.IDLE; // ca holdAt sa reseteze controlerul
        init();
    }

    private void fault(String reason) {
        faultReason = reason;
        stare = Stare.FAULT;
        stallTimeS = 0;
        resetController();
        deadSinceNs = 0;
    }

    /** Opreste motorul complet (fara control). */
    public void disable() {
        stare = Stare.IDLE;
        setRawPower(0);
    }

    /** Coordonatele cosului, in sistemul FieldCoords (inch). */
    public void setTarget(double x, double y) {
        goalX = x;
        goalY = y;
    }

    /** Trim spre stanga (trigonometric) / dreapta / reset. Se aplica doar in TRACKING. */
    public void trimLeft()  { trimDeg = Range.clip(trimDeg + TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG); }
    public void trimRight() { trimDeg = Range.clip(trimDeg - TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG); }
    public void resetTrim() { trimDeg = 0; }
    public double getTrimDeg() { return trimDeg; }

    /** Sursa de viziune (HiveVision, actualizata separat in loop). null = doar odometrie. */
    public void setVision(HiveVision v) { vision = v; }

    /** Schimba sursa tintei: AUTO -> ODOMETRIE -> VIZIUNE -> AUTO. */
    public void nextSursa() {
        SursaTinta[] s = SursaTinta.values();
        SURSA = s[(SURSA.ordinal() + 1) % s.length];
    }

    public Stare getStare() { return stare; }
    public boolean isTracking() { return stare == Stare.TRACKING; }

    // ================= LOOP =================

    /**
     * Cheama o data pe loop. robotPose = pozitia robotului (FieldCoords, inch, heading in radiani);
     * poate fi null (atunci TRACKING tine ultima tinta).
     */
    public void update(Pose robotPose) {
        long now = System.nanoTime();
        double dt = (lastUpdateNs == 0) ? 0.02 : (now - lastUpdateNs) / 1e9;
        lastUpdateNs = now;
        loopMs = dt * 1000.0;
        dt = Range.clip(dt, 1e-3, 0.2);

        readSensor();
        istNs[istHead] = now;
        istDeg[istHead] = angleDeg;
        istHead = (istHead + 1) % ISTORIC;
        if (istCount < ISTORIC) istCount++;

        // ambele tinte se calculeaza mereu (si pentru telemetrie), fiecare din sursa ei
        aimOdoDeg = aimRelDeg(robotPose);
        aimVizDeg = visionAimRelDeg();

        if (stare != Stare.IDLE && stare != Stare.FAULT
                && (angleDeg > MAX_DEG + IMPOSSIBLE_MARGIN_DEG || angleDeg < MIN_DEG - IMPOSSIBLE_MARGIN_DEG)) {
            fault(String.format("unghi imposibil %.0f deg: rotatii HBE pierdute (vezi fortate)", angleDeg));
        }
        if (stare == Stare.IDLE || stare == Stare.FAULT) {
            setRawPower(0);
            return;
        }

        // ---- tinta ----
        double rate = 0;
        switch (stare) {
            case HOLD:
                targetDeg = holdTargetDeg;
                rate = holdRateDegS; // 0 cu holdAt(); viteza tintei cu followAt()
                break;
            case RETURN_TO_ZERO:
                targetDeg = 0.0;
                break;
            case TRACKING:
                double aim = chooseAim(now);
                if (!Double.isNaN(aim)) {
                    aim = wrap180(aim + trimDeg);
                    double rawRate = 0;
                    if (!Double.isNaN(lastAimRel)) {
                        double step = wrap180(aim - lastAimRel);
                        if (Math.abs(step) < TARGET_JUMP_DEG) rawRate = step / dt;
                    }
                    lastAimRel = aim;
                    targetDeg = chooseReachable(aim);
                    if (clampedSide != 0) rawRate = 0; // tinuta la limita: tinta nu se misca
                    targetRateDegS += TARGET_RATE_FILTER * (rawRate - targetRateDegS);
                    rate = targetRateDegS;
                }
                // fara pozitie / tinta: targetDeg ramane ultima valoare
                break;
            default:
                break;
        }

        // ---- PIDF ----
        errorDeg = targetDeg - angleDeg; // tinta e deja in limite si nenormalizata: eroarea arata drumul permis

        if (inDeadband) {
            if (Math.abs(errorDeg) > DEADBAND_EXIT_DEG) inDeadband = false;
        } else if (Math.abs(errorDeg) < DEADBAND_DEG) {
            inDeadband = true;
        }

        double u;
        if (inDeadband) {
            integral = 0;
            u = kFF * rate + kBias; // in deadband doar feed-forward + bias (sub frecare: nu misca turela)
        } else {
            double prevIntegral = integral;
            if (Math.abs(errorDeg) < I_ZONE_DEG && kI > 0) {
                integral += errorDeg * dt;
                double iLim = I_MAX / kI;
                integral = Range.clip(integral, -iLim, iLim);
            } else {
                integral = 0;
            }
            u = kP * errorDeg
                    + kI * integral
                    + kD * (rate - turretVelDegS)
                    + kS * Math.signum(errorDeg)
                    + kFF * rate
                    + kBias;
            // anti-windup: daca iesirea e saturata in sensul erorii, nu mai integram
            if (Math.abs(u) > MAX_POWER && Math.signum(u) == Math.signum(errorDeg)) integral = prevIntegral;
        }

        if (VOLTAGE_COMP && batterySensor != null) {
            double v = batterySensor.getVoltage();
            if (v > 6.0) u *= 12.0 / v;
        }
        u = Range.clip(u, -MAX_POWER, MAX_POWER);

        // ---- apropiere: prea repede spre tinta -> fara putere spre tinta (franeaza din timp) ----
        if (APPROACH_LIMIT && !inDeadband) {
            double towards = Math.signum(errorDeg);                 // sensul spre tinta
            double vTowards = turretVelDegS * towards;              // > 0 = se apropie
            double vAllowed = Math.sqrt(2.0 * APPROACH_DECEL_DPS2 * Math.abs(errorDeg)) + APPROACH_MIN_DPS
                    + Math.abs(rate);                               // tinta in miscare: plus viteza ei
            if (vTowards > vAllowed) {
                double brake = Math.min(APPROACH_BRAKE_MAX, APPROACH_BRAKE_GAIN * (vTowards - vAllowed));
                u = -towards * Math.min(brake, MAX_POWER); // putere in sens invers miscarii
                approachHits++;
            }
        }

        // ---- limite software: nu impinge spre exterior dincolo de buffer ----
        if (angleDeg >= MAX_DEG - LIMIT_BUFFER_DEG && u > 0) u = 0;
        if (angleDeg <= MIN_DEG + LIMIT_BUFFER_DEG && u < 0) u = 0;

        // ---- franare langa limite ----
        u = softLimit(u);

        // ---- governor: viteza maxima la care numaratoarea rotatiilor HBE inca e corecta ----
        u = governor(u);

        // ---- senzor mort: motorul impinge, unghiul nu se misca deloc (cablu analog scos / port gresit) ----
        if (Math.abs(u) >= DEAD_POWER && Math.abs(angleDeg - deadAngle) < DEAD_DEG) {
            if (deadSinceNs == 0) deadSinceNs = now;
            if ((now - deadSinceNs) / 1e6 >= DEAD_MS) {
                fault(String.format("HBE nu se misca (putere %.2f, %.3f V): cablul in portul analog \"absolutehbe\"?",
                        u, voltage));
                setRawPower(0);
                return;
            }
        } else {
            deadAngle = angleDeg;
            deadSinceNs = 0;
        }

        // ---- blocare: impinge tare, nu se misca si e departe de tinta (opritor mecanic / citire gresita) ----
        if (Math.abs(u) >= STALL_POWER && Math.abs(turretVelDegS) < STALL_DPS && Math.abs(errorDeg) > STALL_ERR_DEG) {
            stallTimeS += dt;
            if (stallTimeS >= STALL_TIME_S) {
                fault(String.format("blocata la %.0f deg (tinta %.0f, putere %.2f)", angleDeg, targetDeg, u));
                setRawPower(0);
                return;
            }
        } else {
            stallTimeS = 0;
        }

        setRawPower(u);

        // eroarea ramasa dupa ce turela s-a oprit (nemiscata de SETTLED_MS): arata daca frecarea o blocheaza
        if (Math.abs(turretVelDegS) < SETTLE_DPS) {
            if (stillSinceNs == 0) stillSinceNs = now;
            if ((now - stillSinceNs) / 1e6 >= SETTLED_MS) settledErrorDeg = errorDeg;
        } else {
            stillSinceNs = 0;
        }

        if (stare == Stare.RETURN_TO_ZERO && inDeadband && Math.abs(turretVelDegS) < SETTLE_DPS) {
            holdAt(0.0);
        }
    }

    // ================= ACCES PENTRU AUTO-TUNE =================

    /** Citeste encoderul si intoarce unghiul turelei (grade), fara sa comande motorul. */
    public double readAngleDeg() {
        readSensor();
        return angleDeg;
    }

    /** Putere directa (pozitiv = unghiul creste), fara controler. */
    public void setRawPower(double u) {
        power = Range.clip(u, -1.0, 1.0);
        motorTurela.setPower(power * MOTOR_DIR);
    }

    public double getEncoderVoltage() { return voltage; }

    // ================= INTERN =================

    /**
     * Zero calibrat (hbeBiobuzz.ZERO_OFFSET_DEG, din "Calibrare Zero HBE"): unghiul turelei la init nu mai e 0
     * presupus, ci distanta reala pana la 0-ul adevarat. HBE se repeta la fiecare 360 / HBE_RAPORT grade de turela,
     * deci se alege 0-ul cel mai apropiat: cu 1:1 merge din orice pozitie a cursei (-115..135); cu HBE pe motor
     * (175/30) turela trebuie pusa la mai putin de ~30 de grade de drept in fata.
     * Se cheama doar cu lacatul `lock` luat, imediat dupa prima citire (sensorStarted tocmai a devenit true).
     */
    private void applyHbeZero() {
        zeroFromHbe = true;
        zeroCorrDeg = 5;
        if (!USE_HBE_ZERO || encoder == null) return;
        hbeBiobuzz.loadSavedZero();
        if (!hbeBiobuzz.isCalibrated()) return;
        // unghiul analogic (fata de fabrica) care corespunde exact cu hbeTotalDeg de acum
        double rawRef;
        if (hbeQuad == null) {
            rawRef = hbeRawDeg;                      // aceeasi citire din care s-a luat hbeTotalDeg
        } else {
            try {
                rawRef = encoder.readAveragedRawDeg(20); // cuadratura: legatura cu analogul, mediata
            } catch (RuntimeException e) {
                return;
            }
        }
        double relHbe = wrap180(rawRef - hbeBiobuzz.ZERO_OFFSET_DEG); // grade de HBE de la 0-ul nostru
        hbeZeroDeg = hbeTotalDeg - relHbe;
        zeroCorrDeg = ENCODER_DIR * relHbe / HBE_RAPORT;
        zeroFromHbe = true;
    }

    /** O citire HBE + numararea rotatiilor. Se cheama doar cu lacatul `lock` luat. */
    private void sampleOnce() {
        long now = System.nanoTime();
        double dt = (lastSampleNs == 0) ? 0.02 : (now - lastSampleNs) / 1e9;
        lastSampleNs = now;
        dt = Range.clip(dt, 1e-4, 0.2);
        // cea mai mare pauza recenta intre citiri, pentru governor (scade cu constanta DT_WORST_TAU_S)
        dtWorst = Math.max(dt, dtWorst * Math.exp(-dt / DT_WORST_TAU_S));
        sampleMs = dt * 1000.0;
        if (sensorStarted) maxSampleMs = Math.max(maxSampleMs, sampleMs);

        double quadDeg = 0;
        if (hbeQuad != null) {
            quadDeg = QUAD_DIR * hbeQuad.getCurrentPosition() * 360.0 / HBE_CPR;
            hbeRawDeg = wrap360(quadDeg);
            voltage = Double.NaN;
        } else {
            encoder.update();
            voltage = encoder.getVoltage();
            hbeRawDeg = encoder.getRawDeg(); // fata de zero-ul din fabrica, 0..360
        }

        if (!sensorStarted) {
            sensorStarted = true;
            hbeTotalDeg = (hbeQuad != null) ? quadDeg : hbeRawDeg;
            // CUADRATURA: numaratoarea hub-ului NU se reseteaza intre OpMode-uri, deci zero = valoarea totala,
            // nu cea impachetata 0..360 (altfel turela ar porni cu un offset de multipli de ~62 grade)
            hbeZeroDeg = hbeTotalDeg;
            hbeVelDegS = 0;
            lastGoodRawDeg = hbeRawDeg;
            lastGoodNs = now;
            pendingRawDeg = Double.NaN;
            pendingCount = 0;
            dtWorst = 0.02;
            velWinNs = now;
            velWinTotal = hbeTotalDeg;
            lastSampleFlag = 0;
            return;
        }

        if (hbeQuad != null) {
            hbeTotalDeg = quadDeg;      // numarat in hardware: fara unwrapping, fara glitch-uri
            lastSampleFlag = 0;
        } else {
            unwrapAnalog(now);
        }
        updateVelocity(now);
    }

    /** ANALOG: numara rotatiile din pasul fata de ultima citire buna, cu filtrul de glitch pe predictie. */
    private void unwrapAnalog(long now) {
        // pasul e mereu cel mai scurt drum intre doua citiri (-180..180): cand turela sta, unghiul nu fuge singur
        double delta = wrap180(hbeRawDeg - lastGoodRawDeg);
        // unde ar trebui sa fie HBE la viteza de acum (de la ultima citire buna)
        double sinceGood = Range.clip((now - lastGoodNs) / 1e9, 0.0, 0.05);
        double predicted = Range.clip(hbeVelDegS * sinceGood, -PREDICT_MAX_DEG, PREDICT_MAX_DEG);
        double deviation = delta - predicted;
        boolean accept;
        if (Math.abs(deviation) <= GLITCH_DEG) {
            accept = true;                       // citire normala
            lastSampleFlag = 0;
        } else {
            // salt suspect: il acceptam doar daca CONFIRM_SAMPLES citiri la rand stau langa el
            if (!Double.isNaN(pendingRawDeg) && Math.abs(wrap180(hbeRawDeg - pendingRawDeg)) <= GLITCH_DEG) {
                pendingCount++;
            } else {
                pendingCount = 1;
                pendingStartNs = now;
            }
            pendingRawDeg = hbeRawDeg;
            accept = pendingCount >= CONFIRM_SAMPLES && (now - pendingStartNs) / 1e6 >= CONFIRM_MS;
            lastSampleFlag = accept ? 2 : 1;
            if (accept) {
                forcedAccepts++;                 // senzorul chiar e in alta parte (sau o rotatie pierduta)
            } else {
                glitchCount++;                   // zgomot: nu miscam unghiul
                lastGlitchRawDeg = hbeRawDeg;
                lastGlitchV = voltage;
                lastGlitchDevDeg = deviation;
            }
        }
        if (accept) {
            hbeTotalDeg += delta;
            lastGoodRawDeg = hbeRawDeg;
            lastGoodNs = now;
            pendingRawDeg = Double.NaN;
            pendingCount = 0;
        }

    }

    /** Viteza pe o fereastra de cel putin VEL_WINDOW_MS, cu variatia limitata la MAX_ACCEL_DPS2. */
    private void updateVelocity(long now) {
        double winS = (now - velWinNs) / 1e9;
        if (winS * 1000.0 >= VEL_WINDOW_MS) {
            double vNew = (hbeTotalDeg - velWinTotal) / winS;
            double maxDv = MAX_ACCEL_DPS2 * HBE_RAPORT * winS; // in grade HBE / s
            vNew = Range.clip(vNew, hbeVelDegS - maxDv, hbeVelDegS + maxDv);
            hbeVelDegS += VEL_FILTER * (vNew - hbeVelDegS);
            velWinNs = now;
            velWinTotal = hbeTotalDeg;
        }
    }

    /**
     * Actualizeaza unghiul turelei (thread-ul principal). Cu USE_SAMPLER_THREAD, HBE e citit separat la
     * ~SAMPLER_PERIOD_MS, aici doar se preia ultima valoare; altfel se citeste aici, o data pe loop.
     */
    private void readSensor() {
        lastMainNs = System.nanoTime();
        synchronized (lock) {
            if (!useSampler() || !sensorStarted || !samplerRunning) sampleOnce();
            // rotatii complete de HBE fata de pozitia de la init, in acelasi sens cu unghiul turelei
            rotatii = (int) (ENCODER_DIR * (hbeTotalDeg - hbeZeroDeg) / 360.0);
            angleDeg = ENCODER_DIR * (hbeTotalDeg - hbeZeroDeg) / HBE_RAPORT;
            turretVelDegS = ENCODER_DIR * hbeVelDegS / HBE_RAPORT;
        }
        if (useSampler()) ensureSampler();
    }

    /** Thread de citire doar pentru ANALOG (cuadratura e numarata in hardware). */
    private boolean useSampler() {
        return USE_SAMPLER_THREAD && hbeQuad == null;
    }

    /** Porneste thread-ul de citire daca nu ruleaza. Se opreste singur la 0.5 s dupa ultimul update (OpMode oprit). */
    private void ensureSampler() {
        if (sampler != null && sampler.isAlive()) return;
        samplerRunning = true;
        sampler = new Thread(() -> {
            try {
                while (useSampler() && (System.nanoTime() - lastMainNs) < 500_000_000L) {
                    synchronized (lock) { sampleOnce(); }
                    Thread.sleep(Math.max(1L, Math.round(SAMPLER_PERIOD_MS)));
                }
            } catch (InterruptedException ignored) {
            } catch (Exception e) {
                samplerError = e.toString();
            } finally {
                samplerRunning = false;
            }
        }, "TurelaBioBuzz-HBE");
        sampler.setDaemon(true);
        sampler.start();
    }

    /** Alege tinta (grade fata de robot, fara trim) dupa SURSA. NaN = nicio sursa disponibila. */
    private double chooseAim(long now) {
        boolean viz = !Double.isNaN(aimVizDeg);
        if (!viz) vizValidSinceNs = 0;
        else if (vizValidSinceNs == 0) vizValidSinceNs = now;
        switch (SURSA) {
            case ODOMETRIE:
                sursaActiva = Double.isNaN(aimOdoDeg) ? "odometrie (lipsa)" : "odometrie";
                return aimOdoDeg;
            case VIZIUNE:
                sursaActiva = viz ? "viziune" : "viziune (nu vede cosul)";
                return aimVizDeg;
            default:
                // viziunea castiga doar dupa ce e stabila VIZIUNE_CONFIRM_MS, sau oricand daca odometria lipseste
                boolean vizStabila = viz && (now - vizValidSinceNs) / 1e6 >= VIZIUNE_CONFIRM_MS;
                if (vizStabila || (viz && Double.isNaN(aimOdoDeg))) {
                    sursaActiva = "AUTO: viziune";
                    return aimVizDeg;
                }
                sursaActiva = Double.isNaN(aimOdoDeg) ? "AUTO: nicio sursa" : "AUTO: odometrie";
                return aimOdoDeg;
        }
    }

    /**
     * Unghiul spre cos din viziune (grade fata de fata robotului, -180..180, fara trim), sau NaN. Nu foloseste
     * pozitia robotului. Camera pe turela: unghiul masurat e fata de turela, la momentul capturii, deci se adauga
     * unghiul pe care il avea turela atunci (din istoric).
     */
    private double visionAimRelDeg() {
        if (vision == null || !vision.isValid()) return Double.NaN;
        double b = vision.getBearingDeg();
        if (Double.isNaN(b)) return Double.NaN;
        if (vision.isCameraPeTurela()) b += angleAtNs(vision.getCaptureNs());
        return wrap180(b);
    }

    /** Unghiul turelei la momentul t (System.nanoTime), interpolat din istoric; ultimul unghi daca nu e istoric. */
    private double angleAtNs(long t) {
        if (istCount == 0) return angleDeg;
        int newest = (istHead - 1 + ISTORIC) % ISTORIC;
        if (t >= istNs[newest]) return istDeg[newest];
        for (int k = 1; k < istCount; k++) {
            int i = (newest - k + ISTORIC) % ISTORIC;      // mai vechi
            int j = (i + 1) % ISTORIC;                       // mai nou
            if (t >= istNs[i]) {
                double span = istNs[j] - istNs[i];
                double f = span > 0 ? (t - istNs[i]) / span : 1.0;
                return istDeg[i] + f * (istDeg[j] - istDeg[i]);
            }
        }
        return istDeg[(newest - istCount + 1 + ISTORIC) % ISTORIC]; // mai vechi decat istoricul: cel mai vechi
    }

    /** Unghiul spre cos din ODOMETRIE, fata de fata robotului (grade, -180..180, fara trim), sau NaN. */
    private double aimRelDeg(Pose p) {
        if (p == null || Double.isNaN(goalX) || Double.isNaN(goalY)) return Double.NaN;
        double x = FieldCoords.clampX(p.x());
        double y = FieldCoords.clampY(p.y());
        double headingDeg = Math.toDegrees(p.heading());
        // de la axa turelei (punctul de iesire), nu de la centrul robotului
        double px = CalculateTargetRPM.shooterX(x, y, headingDeg);
        double py = CalculateTargetRPM.shooterY(x, y, headingDeg);
        aimFieldDeg = Math.toDegrees(Math.atan2(goalY - py, goalX - px));
        return wrap180(aimFieldDeg - headingDeg);
    }

    /**
     * Aduce unghiul dorit (-180..180) in cursa permisa. Daca exista o varianta (+/-360) in limite, o foloseste
     * (cursa e < 360, deci e cel mult una). Altfel tinta e in spatele robotului, in zona interzisa: turela sta la
     * limita cea mai apropiata, fara sa treaca prin zona interzisa.
     */
    private double chooseReachable(double aim) {
        double lo = MIN_DEG + LIMIT_BUFFER_DEG;
        double hi = MAX_DEG - LIMIT_BUFFER_DEG;
        for (int k = -1; k <= 1; k++) {
            double c = aim + 360.0 * k;
            if (c >= lo && c <= hi) {
                clampedSide = 0;
                return c;
            }
        }
        double dHi = Math.abs(wrap180(aim - hi));
        double dLo = Math.abs(wrap180(aim - lo));
        int side = (dHi <= dLo) ? +1 : -1;
        if (clampedSide != 0 && side != clampedSide && Math.abs(dHi - dLo) < CLAMP_HYST_DEG) side = clampedSide;
        clampedSide = side;
        return side > 0 ? hi : lo;
    }

    /** Viteza maxima a turelei (grade/s) la care numararea rotatiilor HBE e sigura, cu timpul de citire de acum. */
    public double safeTurretSpeedDegS() {
        return SAFE_HBE_DEG_PER_SAMPLE / dtWorst / HBE_RAPORT;
    }

    /** Reduce puterea cand turela se apropie de viteza la care HBE ar pierde rotatii. Franarea e mereu permisa. */
    private double governor(double u) {
        if (hbeQuad != null) {
            speedLimitDegPerS = Double.POSITIVE_INFINITY; // cuadratura nu pierde pasi
            return u;
        }
        double limit = safeTurretSpeedDegS();
        speedLimitDegPerS = limit;
        boolean sameDir = u != 0 && Math.signum(u) == Math.signum(turretVelDegS);
        if (!sameDir) return u;
        double v = Math.abs(turretVelDegS);
        double soft = GOVERNOR_SOFT_FRAC * limit;
        if (v <= soft) return u;
        speedLimitHits++;
        double scale = Range.clip((limit - v) / Math.max(1e-6, limit - soft), 0.0, 1.0);
        return u * scale;
    }

    /**
     * Langa limite: daca turela merge spre exterior mai repede decat poate frana pana la limita, taie puterea
     * spre exterior (BRAKE). Franarea (putere spre interior) e mereu permisa.
     */
    private double softLimit(double u) {
        double hi = MAX_DEG - LIMIT_BUFFER_DEG, lo = MIN_DEG + LIMIT_BUFFER_DEG;
        if (u > 0 && turretVelDegS > 0
                && turretVelDegS > SOFT_LIMIT_DPS_PER_DEG * Math.max(0, hi - angleDeg) + SOFT_LIMIT_MIN_DPS) {
            softLimitHits++;
            return 0;
        }
        if (u < 0 && turretVelDegS < 0
                && -turretVelDegS > SOFT_LIMIT_DPS_PER_DEG * Math.max(0, angleDeg - lo) + SOFT_LIMIT_MIN_DPS) {
            softLimitHits++;
            return 0;
        }
        return u;
    }

    private void resetController() {
        stallTimeS = 0;
        integral = 0;
        inDeadband = false;
    }

    public static double wrap360(double deg) {
        deg %= 360.0;
        if (deg < 0) deg += 360.0;
        return deg;
    }

    public static double wrap180(double deg) {
        deg = wrap360(deg);
        if (deg > 180.0) deg -= 360.0;
        return deg;
    }

    // ================= TELEMETRIE =================

    public void addTelemetry(Telemetry t, Pose robotPose) {
        if (t == null) return;
        t.addLine("--- Turela BioBuzz ---");
        t.addData("Stare", stare);
        if (stare == Stare.FAULT) {
            t.addLine("!!! TURELA OPRITA: " + faultReason);
            t.addLine("!!! Pune turela DREPT IN FATA si apasa OPTIONS (re-zero)");
        }
        t.addData("kP / kI / kD / kS / kFF / kBias", "%.4f / %.3f / %.5f / %.3f / %.6f / %.3f", kP, kI, kD, kS, kFF, kBias);
        t.addData("Franari la apropiere", approachHits);
        t.addData("Eroare la oprire / I_MAX", "%.2f deg / %.2f", settledErrorDeg, I_MAX);
        t.addData("HBE mod / V / unghi / rotatii", "%s / %.3f V / %.1f deg / %d", mod, voltage, hbeRawDeg, rotatii);
        if (zeroFromHbe) {
            t.addData("Zero HBE", "calibrat %.1f deg (%.0f mV); turela era la %.1f deg la init",
                    hbeBiobuzz.ZERO_OFFSET_DEG, hbeBiobuzz.zeroOffsetMv(), zeroCorrDeg);
            if (Math.abs(zeroCorrDeg) > 0.8 * 180.0 / HBE_RAPORT)
                t.addLine("!!! la init turela era aproape de ~" + Math.round(180.0 / HBE_RAPORT)
                        + " deg de fata: 0-ul poate fi gresit cu ~" + Math.round(360.0 / HBE_RAPORT) + " deg");
        } else {
            t.addData("Zero HBE", USE_HBE_ZERO ? "necalibrat (ruleaza Calibrare Zero HBE): pozitia de la init = 0"
                    : "oprit (USE_HBE_ZERO = false): pozitia de la init = 0");
        }
        t.addData("Glitch-uri / fortate", "%d / %d", glitchCount, forcedAccepts);
        t.addData("Ultim glitch: unghi HBE / V / abatere", "%.0f deg / %.3f V / %.0f deg",
                lastGlitchRawDeg, lastGlitchV, lastGlitchDevDeg);
        t.addData("Turela unghi / tinta / eroare", "%.1f / %.1f / %.1f deg", angleDeg, targetDeg, errorDeg);
        t.addData("Putere / viteza", "%.2f / %.0f deg/s", power, turretVelDegS);
        t.addData("Viteza sigura / limitari / franari la limite", "%.0f deg/s / %d / %d",
                speedLimitDegPerS, speedLimitHits, softLimitHits);
        t.addData("Loop principal", "%.1f ms", loopMs);
        t.addData("Citire HBE acum / max", "%.1f / %.1f ms (%s)", sampleMs, maxSampleMs,
                USE_SAMPLER_THREAD ? (samplerRunning ? "thread" : "thread OPRIT") : "in loop");
        if (!samplerError.isEmpty()) t.addData("Eroare thread HBE", samplerError);
        t.addData("Sursa tinta / activa", "%s / %s", SURSA, sursaActiva);
        t.addData("Tinta odometrie / viziune / diferenta", "%.1f / %.1f / %.1f deg", aimOdoDeg, aimVizDeg,
                (Double.isNaN(aimOdoDeg) || Double.isNaN(aimVizDeg)) ? Double.NaN : wrap180(aimVizDeg - aimOdoDeg));
        t.addData("Trim / la limita", "%.1f deg / %s", trimDeg,
                clampedSide == 0 ? "nu" : (clampedSide > 0 ? "MAX" : "MIN"));
        t.addData("Cos X / Y / unghi teren", "%.1f / %.1f / %.1f deg", goalX, goalY, aimFieldDeg);
        if (robotPose != null) {
            t.addData("Robot X / Y / heading", "%.1f / %.1f / %.1f deg",
                    robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading()));
        } else {
            t.addLine("Robot: pozitie lipsa");
        }
    }
}
