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
 * Turela cu encoder INCREMENTAL: aceleasi functii ca TurelaBioBuzz (PIDF pe pozitie, tracking pe odometrie SAU pe
 * viziune, trim, limite, franare, protectii), dar unghiul vine DOAR din encoderul incremental INTERN al motorului
 * "motorTurela" (goBILDA bar, 28 ticks / rotatie de motor). Niciun alt senzor: fara HBE, fara encoder absolut,
 * fara alt port de encoder.
 *
 * Rezolutie: 28 * 175/30 = ~163 ticks pe rotatie de turela = ~2.2 grade / tick. De aceea deadband-ul si fereastra
 * de viteza sunt mai mari decat la TurelaBioBuzz (altfel turela "vaneaza" un tick si viteza e doar zgomot).
 *
 * Diferente fata de TurelaBioBuzz:
 *   - ticks-urile sunt numarate in hardware de hub: nu se pierd pasi, fara glitch-uri, fara thread de citire,
 *     fara governor de viteza (nu exista limita de viteza a senzorului), fara zero calibrat;
 *   - 0-ul: pozitia de la init() = 0. Turela TREBUIE pusa EXACT drept in fata la init / rezero (nu exista 0 absolut).
 *     Numaratoarea hub-ului nu se reseteaza intre OpMode-uri, deci 0-ul se tine ca offset (ticks de la init).
 *
 * Coordonate: sistemul FieldCoords (inch, zero la mijlocul peretelui rosu, heading in radiani, trigonometric).
 * Unghiul turelei: grade fata de fata robotului, pozitiv = trigonometric (spre stanga robotului).
 *
 * Folosire: init() o data (turela drept in fata), apoi in fiecare loop: setTarget(x, y) + update(pose).
 * Totul e neblocant.
 */
@Config
@Configurable
public class turelaIncremental {

    /** FAULT = motor oprit dupa o blocare sau un unghi imposibil (vezi faultReason). */
    public enum Stare { IDLE, HOLD, TRACKING, RETURN_TO_ZERO, FAULT }

    // ================= HARDWARE =================
    /** Ticks ai encoderului motorului pe o rotatie a arborelui motorului (goBILDA bar = 28). */
    public static double MOTOR_CPR = 28.0;
    /** Rotatii de motor la o rotatie de turela (curea 175/30). */
    public static double RAPORT = 175.0 / 30.0;
    /** +1 / -1: daca unghiul citit creste invers fata de sensul trigonometric al turelei, pune -1. */
    public static double ENCODER_DIR = 1.0; // verificat pe robot 2026-12-19: turela spre stanga -> unghi pozitiv
    /** +1 / -1: daca puterea pozitiva duce turela in sensul negativ, pune -1. */
    public static double MOTOR_DIR = 1.0;

    // ================= LIMITE =================
    /** MAX_DEG = stanga (unghi pozitiv), MIN_DEG = dreapta (unghi negativ). */
    public static double MIN_DEG = -100.0;
    public static double MAX_DEG = 100.0;
    /** Tinta nu se pune mai aproape de limita decat atat; motorul nu mai impinge spre exterior dincolo de ea. */
    public static double LIMIT_BUFFER_DEG = 10;
    /** Cand tinta e in zona interzisa (in spatele robotului), nu schimba limita aleasa decat daca cealalta e mai aproape cu atat. */
    public static double CLAMP_HYST_DEG = 10.0;

    // ================= PROTECTIE =================
    /** Unghi citit mai departe de limita decat atat = imposibil fizic (0 gresit / ENCODER_DIR gresit) -> FAULT. */
    public static double IMPOSSIBLE_MARGIN_DEG = 20.0;
    /** Blocare: putere >= STALL_POWER, viteza < STALL_DPS si eroare > STALL_ERR_DEG timp de STALL_TIME_S -> FAULT. */
    public static double STALL_POWER = 0.5;
    public static double STALL_DPS = 5.0;
    public static double STALL_ERR_DEG = 2.9;
    public static double STALL_TIME_S = 1.0;
    /**
     * Encoder mort: putere >= DEAD_POWER si unghiul s-a miscat sub DEAD_DEG in DEAD_MS -> FAULT
     * (cablul encoderului scos / port gresit: ticks-urile stau pe loc).
     */
    public static double DEAD_POWER = 0.35;
    public static double DEAD_DEG = 1.0;
    public static double DEAD_MS = 150.0;

    // ================= PIDF =================
    // La constructie: daca exista sectiunea "turretIncremental" (salvata de "AutoTune Turret Inc"), se iau de acolo.
    // Altfel, daca GAINS_FROM_BIOBUZZ = true, o data se copiaza din TurelaBioBuzz (cu ce a salvat AutoTuneTurret).
    public static boolean GAINS_FROM_BIOBUZZ = false;
    public static double kP = 0.0225; // > fast correction, high parkinsons, < snail mode
    public static double kI = 0.0; // > small offset, < large offset
    public static double kD = 0.006; // > smooth, < vibrator
    public static double kS = 0.0100; // > goes haywire/ crawls, < stall at precision
    public static double kFF = 0.00502; // > holds without much kP, to high haywire, < below target, kP makes difference, higher offset
    public static double kBias = 0.0421871; // yes this does something i forgot what. oops :)

    /** Limita de viteza la apropierea de tinta + franare activa (vezi TurelaBioBuzz). */
    public static boolean APPROACH_LIMIT = true;
    public static double APPROACH_DECEL_DPS2 = 1500.0;
    public static double APPROACH_MIN_DPS = 30.0;
    public static double APPROACH_BRAKE_GAIN = 0.004;
    public static double APPROACH_BRAKE_MAX = 0.45;
    /** Integratorul lucreaza doar cand eroarea e sub atat (grade). */
    public static double I_ZONE_DEG = 10.0;
    /** Contributia maxima a integratorului (putere). */
    public static double I_MAX = 0.1;

    public static double MAX_POWER = 0.95;
    /** Intra in deadband sub DEADBAND_DEG, iese peste DEADBAND_EXIT_DEG (histerezis). */
    // ~2.2 grade / tick: intra doar la eroare 0 ticks (sub 1.5), iese abia la 2 ticks (peste 3), fara vanare de un tick
    public static double DEADBAND_DEG = 1.5;
    public static double DEADBAND_EXIT_DEG = 3.0;
    /** Compensare la tensiunea bateriei (putere * 12 / V). */
    public static boolean VOLTAGE_COMP = true;

    // ================= VITEZA =================
    /** Filtru pe viteza (1 = fara filtru). */
    public static double VEL_FILTER = 0.5;
    /**
     * Viteza se calculeaza pe cel putin atatea ms. Un tick (~2.2 grade) intr-o fereastra de 40 ms = ~55 grade/s:
     * cu fereastra de 10 ms ar fi ~220 grade/s de zgomot, care prin kD ar zgaltai turela.
     */
    public static double VEL_WINDOW_MS = 40.0;
    /** Acceleratia maxima fizica a turelei (grade/s^2): viteza calculata nu poate varia mai repede. */
    public static double MAX_ACCEL_DPS2 = 10000.0;

    // ================= FRANARE LANGA LIMITE =================
    public static double SOFT_LIMIT_DPS_PER_DEG = 20.0;
    public static double SOFT_LIMIT_MIN_DPS = 30.0;

    // ================= TRACKING =================
    /**
     * Pas de trim (dpad stanga / dreapta). Peste un tick (~2.2 deg) si peste DEADBAND_DEG, ca fiecare apasare sa
     * miste turela (cu 1 deg nu se misca decat dupa 3-4 apasari: sub un tick si sub iesirea din deadband).
     */
    public static double TRIM_STEP_DEG = 2.5;
    public static double TRIM_MAX_DEG = 15.0;
    public static double TARGET_RATE_FILTER = 0.3;
    public static double TARGET_JUMP_DEG = 15.0;
    /** ODOMETRIE / VIZIUNE / AUTO (viziune cand vede cosul, altfel odometrie). */
    public enum SursaTinta { AUTO, ODOMETRIE, VIZIUNE }
    public static SursaTinta SURSA = SursaTinta.AUTO;
    public static double VIZIUNE_CONFIRM_MS = 100.0;
    public static double SETTLE_DPS = 10.0;
    public static double SETTLED_MS = 300.0;

    // ================= HARDWARE OBJECTS =================
    public final DcMotor motorTurela;       // motorul + encoderul lui intern (singurul senzor)
    private VoltageSensor batterySensor = null;
    private static boolean gainsCopied = false;

    // ================= STARE (publica pentru telemetrie / auto-tune) =================
    public Stare stare = Stare.IDLE;
    public int ticks;                // ticks bruti de la hub
    public int zeroTicks;            // ticks la init (0-ul turelei)
    public double encDeg;            // grade de arbore de motor de la init
    public int rotatii;              // rotatii de motor de la init
    public double angleDeg;
    public double turretVelDegS;
    public double targetDeg;
    public double errorDeg;
    public double power;
    public double aimFieldDeg = Double.NaN;
    public int softLimitHits = 0;
    public int approachHits = 0;
    public String faultReason = "";
    private double stallTimeS = 0;
    public double settledErrorDeg = Double.NaN;
    private long stillSinceNs = 0;
    public double loopMs = 0;

    private double velWinDeg = 0;
    private long velWinNs = 0;
    private boolean sensorStarted = false;
    private double deadAngle = 0;
    private long deadSinceNs = 0;
    private long lastUpdateNs = 0;

    private double holdTargetDeg = 0;
    private double holdRateDegS = 0;
    private double trimDeg = 0;
    private double goalX = Double.NaN, goalY = Double.NaN;
    private double lastAimRel = Double.NaN;
    private double targetRateDegS = 0;
    private int clampedSide = 0;

    private double integral = 0;
    private boolean inDeadband = false;

    // ---- viziune (optionala) + istoric unghi pentru latenta camerei de pe turela ----
    private HiveVision vision = null;
    public double aimOdoDeg = Double.NaN;
    public double aimVizDeg = Double.NaN;
    public String sursaActiva = "-";
    private long vizValidSinceNs = 0;
    private static final int ISTORIC = 64;
    private final long[] istNs = new long[ISTORIC];
    private final double[] istDeg = new double[ISTORIC];
    private int istHead = 0, istCount = 0;

    public turelaIncremental(HardwareMap hw) {
        motorTurela = hw.get(DcMotor.class, "motorTurela");
        motorTurela.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // encoderul e citit, dar nu folosit de hub pt control
        motorTurela.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTurela.setDirection(DcMotorSimple.Direction.REVERSE);
        motorTurela.setPower(0);
        for (VoltageSensor vs : hw.getAll(VoltageSensor.class)) { batterySensor = vs; break; }
        if (GainStore.hasTurretIncremental()) {
            GainStore.applyTurretIncremental(); // gain-urile tunate pe encoderul motorului
        } else if (GAINS_FROM_BIOBUZZ && !gainsCopied) {
            GainStore.applyTurretBioBuzz(); // coeficientii salvati de AutoTuneTurret (in TurelaBioBuzz)
            kP = TurelaBioBuzz.kP;
            kI = TurelaBioBuzz.kI;
            kD = TurelaBioBuzz.kD;
            kS = TurelaBioBuzz.kS;
            kFF = TurelaBioBuzz.kFF;
            kBias = TurelaBioBuzz.kBias;
            gainsCopied = true;
        }
    }

    // ================= COMENZI PUBLICE =================

    /** Turela TREBUIE sa fie exact drept in fata: pozitia de acum devine 0, apoi tine 0. */
    public void init() {
        sensorStarted = false;
        softLimitHits = 0;
        approachHits = 0;
        readSensor(); // prima citire fixeaza 0-ul
        deadAngle = angleDeg;
        deadSinceNs = 0;
        holdAt(0.0);
    }

    public void startTracking() {
        if (stare == Stare.IDLE) return;
        stare = Stare.TRACKING;
        lastAimRel = Double.NaN;
        targetRateDegS = 0;
        clampedSide = 0;
        resetController();
    }

    public void stopTracking() {
        if (stare == Stare.IDLE) return;
        holdAt(angleDeg);
    }

    public void returnToZero() {
        if (stare == Stare.IDLE) return;
        stare = Stare.RETURN_TO_ZERO;
        targetRateDegS = 0;
        resetController();
    }

    public void resetPose(PedroLocalization localization, Pose resetPose) {
        if (localization != null) localization.resetPose(resetPose);
        startTracking();
    }

    public void holdAt(double deg) {
        followAt(deg, 0.0);
    }

    public void followAt(double deg, double rateDegS) {
        holdTargetDeg = Range.clip(deg, MIN_DEG + LIMIT_BUFFER_DEG, MAX_DEG - LIMIT_BUFFER_DEG);
        if (stare != Stare.HOLD) resetController();
        stare = Stare.HOLD;
        holdRateDegS = rateDegS;
        targetRateDegS = 0;
    }

    /** Re-zero: turela TREBUIE pusa manual drept in fata. Pozitia de acum devine 0, iese din FAULT si tine 0. */
    public void rezero() {
        faultReason = "";
        stare = Stare.IDLE;
        init();
    }

    /**
     * Muta 0-ul fara sa miste turela: unghiul de acum devine `deg` (ex. corectia din HBE absolut).
     * Rezolutia e 1 tick (~2.2 grade de turela). Starea nu se schimba (cheama apoi returnToZero / holdAt).
     */
    public void setCurrentAngle(double deg) {
        readSensor();
        double oldAngle = angleDeg;
        double ticksPerDeg = MOTOR_CPR * RAPORT / 360.0;
        zeroTicks = ticks - (int) Math.round(ENCODER_DIR * deg * ticksPerDeg);
        readSensor();
        velWinDeg += angleDeg - oldAngle; // fara salt fals de viteza
        lastAimRel = Double.NaN;
        resetController();
    }

    private hbeBiobuzz hbeZero = null;
    public String zeroHbeRezultat = "-";

    /**
     * 0-ul adevarat din HBE absolut (setarile TurelaBioBuzz / hbeBiobuzz), fara ca TurelaBioBuzz sa comande motorul.
     * HBE e pe axul motorului: se repeta la ~61.7 grade de turela, deci se alege varianta cea mai apropiata de
     * unghiul din encoderul motorului (corectie mereu < ~31 grade), apoi returnToZero. Cheama dupa init().
     */
    public String zeroCuHbe(HardwareMap hw) {
        try {
            if (hbeZero == null) {
                hbeZero = new hbeBiobuzz(hw);
                hbeBiobuzz.loadSavedZero();
            }
        } catch (Exception e) {
            hbeZero = null;
        }
        if (hbeZero == null || !hbeBiobuzz.isCalibrated()) {
            zeroHbeRezultat = (hbeZero == null ? "HBE lipsa" : "HBE necalibrat") + ": 0 = pozitia de la init";
            returnToZero();
            return zeroHbeRezultat;
        }
        double raw = hbeZero.readAveragedRawDeg(10);
        double rel = hbeBiobuzz.wrap180(raw - hbeBiobuzz.ZERO_OFFSET_DEG);
        double perioada = 360.0 / TurelaBioBuzz.HBE_RAPORT;
        double hbeDeg = TurelaBioBuzz.ENCODER_DIR * rel / TurelaBioBuzz.HBE_RAPORT;
        readSensor();
        double estimat = angleDeg;
        double real = hbeDeg + Math.round((estimat - hbeDeg) / perioada) * perioada;
        setCurrentAngle(real);
        returnToZero();
        zeroHbeRezultat = String.format("OK: unghi %.1f -> %.1f deg (corectie %.1f), apoi la 0",
                estimat, real, real - estimat);
        return zeroHbeRezultat;
    }

    private void fault(String reason) {
        faultReason = reason;
        stare = Stare.FAULT;
        stallTimeS = 0;
        resetController();
        deadSinceNs = 0;
    }

    public void disable() {
        stare = Stare.IDLE;
        setRawPower(0);
    }

    public void setTarget(double x, double y) {
        goalX = x;
        goalY = y;
    }

    /**
     * Trim spre stanga (trigonometric) / dreapta. In TRACKING muta corectia peste unghiul spre cos (tinuta minte,
     * max TRIM_MAX_DEG); in HOLD muta direct unghiul tinut. Iese din deadband, ca turela sa se miste imediat.
     */
    public void trimLeft()  { trim(+TRIM_STEP_DEG); }
    public void trimRight() { trim(-TRIM_STEP_DEG); }
    public void resetTrim() { trimDeg = 0; inDeadband = false; }

    private void trim(double step) {
        if (stare == Stare.HOLD) {
            holdTargetDeg = Range.clip(holdTargetDeg + step, MIN_DEG + LIMIT_BUFFER_DEG, MAX_DEG - LIMIT_BUFFER_DEG);
        } else {
            trimDeg = Range.clip(trimDeg + step, -TRIM_MAX_DEG, TRIM_MAX_DEG);
        }
        inDeadband = false;
    }
    public double getTrimDeg() { return trimDeg; }

    public void setVision(HiveVision v) { vision = v; }

    public void nextSursa() {
        SursaTinta[] s = SursaTinta.values();
        SURSA = s[(SURSA.ordinal() + 1) % s.length];
    }

    public Stare getStare() { return stare; }
    public boolean isTracking() { return stare == Stare.TRACKING; }

    // ================= LOOP =================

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

        aimOdoDeg = aimRelDeg(robotPose);
        aimVizDeg = visionAimRelDeg();

        if (stare != Stare.IDLE && stare != Stare.FAULT
                && (angleDeg > MAX_DEG + IMPOSSIBLE_MARGIN_DEG || angleDeg < MIN_DEG - IMPOSSIBLE_MARGIN_DEG)) {
            fault(String.format("unghi imposibil %.0f deg: 0 gresit la init sau ENCODER_DIR gresit", angleDeg));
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
                rate = holdRateDegS;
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
                    if (clampedSide != 0) rawRate = 0;
                    targetRateDegS += TARGET_RATE_FILTER * (rawRate - targetRateDegS);
                    rate = targetRateDegS;
                }
                break;
            default:
                break;
        }

        // ---- PIDF ----
        errorDeg = targetDeg - angleDeg;

        if (inDeadband) {
            if (Math.abs(errorDeg) > DEADBAND_EXIT_DEG) inDeadband = false;
        } else if (Math.abs(errorDeg) < DEADBAND_DEG) {
            inDeadband = true;
        }

        double u;
        if (inDeadband) {
            integral = 0;
            u = kFF * rate + kBias;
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
            if (Math.abs(u) > MAX_POWER && Math.signum(u) == Math.signum(errorDeg)) integral = prevIntegral;
        }

        if (VOLTAGE_COMP && batterySensor != null) {
            double v = batterySensor.getVoltage();
            if (v > 6.0) u *= 12.0 / v;
        }
        u = Range.clip(u, -MAX_POWER, MAX_POWER);

        // ---- apropiere: prea repede spre tinta -> franeaza activ ----
        if (APPROACH_LIMIT && !inDeadband) {
            double towards = Math.signum(errorDeg);
            double vTowards = turretVelDegS * towards;
            double vAllowed = Math.sqrt(2.0 * APPROACH_DECEL_DPS2 * Math.abs(errorDeg)) + APPROACH_MIN_DPS
                    + Math.abs(rate);
            if (vTowards > vAllowed) {
                double brake = Math.min(APPROACH_BRAKE_MAX, APPROACH_BRAKE_GAIN * (vTowards - vAllowed));
                u = -towards * Math.min(brake, MAX_POWER);
                approachHits++;
            }
        }

        // ---- limite software ----
        if (angleDeg >= MAX_DEG - LIMIT_BUFFER_DEG && u > 0) u = 0;
        if (angleDeg <= MIN_DEG + LIMIT_BUFFER_DEG && u < 0) u = 0;

        // ---- franare langa limite ----
        u = softLimit(u);

        // ---- encoder mort: motorul impinge, unghiul nu se misca deloc ----
        if (Math.abs(u) >= DEAD_POWER && Math.abs(angleDeg - deadAngle) < DEAD_DEG) {
            if (deadSinceNs == 0) deadSinceNs = now;
            if ((now - deadSinceNs) / 1e6 >= DEAD_MS) {
                fault(String.format("encoderul nu se misca (putere %.2f, ticks %d): cablul de encoder al lui motorTurela?",
                        u, ticks));
                setRawPower(0);
                return;
            }
        } else {
            deadAngle = angleDeg;
            deadSinceNs = 0;
        }

        // ---- blocare ----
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

    public double readAngleDeg() {
        readSensor();
        return angleDeg;
    }

    public void setRawPower(double u) {
        power = Range.clip(u, -1.0, 1.0);
        motorTurela.setPower(power * MOTOR_DIR);
    }

    /** Encoderul incremental nu are limita de viteza la citire. */
    public double safeTurretSpeedDegS() { return Double.POSITIVE_INFINITY; }

    // ================= INTERN =================

    /** Citeste ticks-urile encoderului motorului (din hub) si calculeaza unghiul + viteza turelei. */
    private void readSensor() {
        long now = System.nanoTime();
        ticks = motorTurela.getCurrentPosition();
        if (!sensorStarted) {
            sensorStarted = true;
            zeroTicks = ticks; // numaratoarea hub-ului nu se reseteaza intre OpMode-uri: 0-ul e offset
            velWinNs = now;
            velWinDeg = 0;
            turretVelDegS = 0;
        }
        encDeg = (ticks - zeroTicks) * 360.0 / MOTOR_CPR;
        rotatii = (int) (ENCODER_DIR * encDeg / 360.0);
        angleDeg = ENCODER_DIR * encDeg / RAPORT;

        double winS = (now - velWinNs) / 1e9;
        if (winS * 1000.0 >= VEL_WINDOW_MS) {
            double vNew = (angleDeg - velWinDeg) / winS;
            double maxDv = MAX_ACCEL_DPS2 * winS;
            vNew = Range.clip(vNew, turretVelDegS - maxDv, turretVelDegS + maxDv);
            turretVelDegS += VEL_FILTER * (vNew - turretVelDegS);
            velWinNs = now;
            velWinDeg = angleDeg;
        }
    }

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
                boolean vizStabila = viz && (now - vizValidSinceNs) / 1e6 >= VIZIUNE_CONFIRM_MS;
                if (vizStabila || (viz && Double.isNaN(aimOdoDeg))) {
                    sursaActiva = "AUTO: viziune";
                    return aimVizDeg;
                }
                sursaActiva = Double.isNaN(aimOdoDeg) ? "AUTO: nicio sursa" : "AUTO: odometrie";
                return aimOdoDeg;
        }
    }

    private double visionAimRelDeg() {
        if (vision == null || !vision.isValid()) return Double.NaN;
        double b = vision.getBearingDeg();
        if (Double.isNaN(b)) return Double.NaN;
        if (vision.isCameraPeTurela()) b += angleAtNs(vision.getCaptureNs());
        return wrap180(b);
    }

    private double angleAtNs(long t) {
        if (istCount == 0) return angleDeg;
        int newest = (istHead - 1 + ISTORIC) % ISTORIC;
        if (t >= istNs[newest]) return istDeg[newest];
        for (int k = 1; k < istCount; k++) {
            int i = (newest - k + ISTORIC) % ISTORIC;
            int j = (i + 1) % ISTORIC;
            if (t >= istNs[i]) {
                double span = istNs[j] - istNs[i];
                double f = span > 0 ? (t - istNs[i]) / span : 1.0;
                return istDeg[i] + f * (istDeg[j] - istDeg[i]);
            }
        }
        return istDeg[(newest - istCount + 1 + ISTORIC) % ISTORIC];
    }

    private double aimRelDeg(Pose p) {
        if (p == null || Double.isNaN(goalX) || Double.isNaN(goalY)) return Double.NaN;
        double x = FieldCoords.clampX(p.x());
        double y = FieldCoords.clampY(p.y());
        double headingDeg = Math.toDegrees(p.heading());
        double px = CalculateTargetRPM.shooterX(x, y, headingDeg);
        double py = CalculateTargetRPM.shooterY(x, y, headingDeg);
        aimFieldDeg = Math.toDegrees(Math.atan2(goalY - py, goalX - px));
        return wrap180(aimFieldDeg - headingDeg);
    }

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
        t.addLine("--- Turela Incremental ---");
        t.addData("Stare", stare);
        if (stare == Stare.FAULT) {
            t.addLine("!!! TURELA OPRITA: " + faultReason);
            t.addLine("!!! Pune turela DREPT IN FATA si apasa OPTIONS (re-zero)");
        }
        t.addData("kP / kI / kD / kS / kFF / kBias", "%.4f / %.3f / %.5f / %.3f / %.6f / %.3f", kP, kI, kD, kS, kFF, kBias);
        t.addData("Franari la apropiere", approachHits);
        t.addData("Eroare la oprire / I_MAX", "%.2f deg / %.2f", settledErrorDeg, I_MAX);
        t.addData("Encoder motor ticks / zero / grade motor / rotatii motor", "%d / %d / %.1f / %d", ticks, zeroTicks, encDeg, rotatii);
        t.addData("Turela unghi / tinta / eroare", "%.1f / %.1f / %.1f deg", angleDeg, targetDeg, errorDeg);
        t.addData("Putere / viteza", "%.2f / %.0f deg/s", power, turretVelDegS);
        t.addData("Franari la limite", softLimitHits);
        t.addData("Loop principal", "%.1f ms", loopMs);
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
