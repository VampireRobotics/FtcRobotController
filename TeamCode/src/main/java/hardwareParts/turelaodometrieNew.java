package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import autotune.GainStore;
import util.SharedAutoData;

/**
 * Turela cu motor (6000 rpm) + encoder absolut.
 *
 * Unghiul turelei fata de robot (0 = drept in fata, pozitiv = trigonometric / spre stanga)
 * este citit de pe encoderul absolut. Odometria da unghiul absolut spre target; din el si din
 * heading-ul robotului rezulta unghiul dorit al turelei fata de robot. Un PD + feedforward pe
 * viteza de rotatie a robotului muta motorul pana cand encoderul confirma pozitia, deci erorile
 * (joc, alunecare, rotirea sasiului) sunt corectate continuu din encoder.
 *
 * API-ul public ramane compatibil cu varianta pe servo.
 */
@Config
@Configurable
public class turelaodometrieNew {

    // ===== Provider optional (Pose: x,y,heading) =====
    public interface PoseProvider {
        boolean isReady();
        double getHeadingRad();
        double getX();
        double getY();
    }

    private PoseProvider poseProvider = null;

    public void setPoseProvider(PoseProvider provider) {
        this.poseProvider = provider;
    }

    // ===== CALCULATE TARGET POWER =====
    private CalculateTargetPower targetPower = null;

    public void setCalculateTargetPower(CalculateTargetPower calc) {
        this.targetPower = calc;
    }

    // ===== Telemetry (optional) =====
    private Telemetry telemetry = null;

    public void setTelemetry(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    private void telLine(String s) {
        if (telemetry != null) telemetry.addLine(s);
    }

    private void telData(String k, String fmt, Object... args) {
        if (telemetry != null) telemetry.addData(k, fmt, args);
    }

    private void telData(String k, Object v) {
        if (telemetry != null) telemetry.addData(k, v);
    }

    // ===== last valid (guard) =====
    private double lastHeadingDeg = 0.0;
    private double lastX = 0.0;
    private double lastY = 0.0;

    private double readHeadingDegRaw() {
        if (poseProvider != null && poseProvider.isReady()) {
            lastHeadingDeg = Math.toDegrees(poseProvider.getHeadingRad());
            return lastHeadingDeg;
        }
        return lastHeadingDeg;
    }

    private double readX() {
        if (poseProvider != null && poseProvider.isReady()) {
            lastX = poseProvider.getX();
            return lastX;
        }
        return lastX;
    }

    private double readY() {
        if (poseProvider != null && poseProvider.isReady()) {
            lastY = poseProvider.getY();
            return lastY;
        }
        return lastY;
    }

    // ===== Math helpers =====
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

    public static double headingToTargetDeg(
            double currentx, double currenty,
            double targetx, double targety) {

        double dx = targetx - currentx;
        double dy = targety - currenty;
        return wrap360(Math.toDegrees(Math.atan2(dy, dx)));
    }

    // ================= TUNING (Dashboard) =================
    /** +1 / -1: sensul in care creste unghiul encoderului fata de sensul pozitiv al turelei (trigonometric). */
    public static double ENCODER_DIR = 1.0;//1
    /** Daca motorul fuge de tinta in loc sa mearga spre ea, pune -1. */
    public static double MOTOR_DIR = 1.0;//1

    /**
     * Limitele mecanice (grade fata de robot) ca sa nu se rasuceasca cablurile.
     * Cursa totala: 360 grade, adica 180 de fiecare parte fata de pozitia drept in fata.
     * LIMIT_BUFFER_DEG: motorul se opreste cu atata grade inainte de limita fizica (pentru inerție).
     */
    public static double MIN_REL_DEG = -100.0;
    public static double MAX_REL_DEG = 100.0;
    public static double LIMIT_BUFFER_DEG = 3.0;

    /**
     * Unghiul encoderului absolut (0..360) cand turela e dreapta in fata robotului.
     * Setat o singura data cu saveHomeHere() si salvat in biobuzz_gains.json.
     * NaN = necalibrat (foloseste pozitia curenta drept zero, comportamentul vechi).
     */
    public static double ENCODER_HOME_DEG = Double.NaN;

    /**
     * false = ignora gain-urile salvate de autotune (biobuzz_gains.json) si foloseste valorile de mai jos.
     * Pune true dupa un AutoTune Turret care a dat PASS si care tine bine pozitia.
     */
    public static boolean USE_SAVED_GAINS = false;

    public static double kP = 0.0513626;
    public static double kD = 0.00311297;
    /** Feedforward pe viteza de rotatie a robotului (putere per grad/secunda). */
    public static double kFF = 1.6e-4; // teoretic: 1 / (6000rpm/RAPORT*360/60 = ~6000 deg/s turela). Aplicat pe viteza tintei (rotatie robot + translatie). 0 = fara FF
    /** Putere minima pentru a invinge frecarea cand e in afara zonei moarte. */
    /**
     * Termen integral limitat: creste incet cat timp turela sta departe de tinta (in afara zonei moarte) si e sub
     * pragul de miscare, ca sa invinga frecarea cand kP/kS sunt mici. Se reseteaza la hold, la schimbare de semn si
     * la schimbare de mod. 0 = oprit.
     */
    public static double kI = 0.02;
    public static double I_MAX = 0.15;
    public static double I_ZONE_DEG = 8.0;
    private double integ = 0.0;

    /**
     * Controler simplu (implicit): zona moarta cu histerezis, apoi putere = SIMPLE_KS + SIMPLE_KP * eroare, plafonata.
     * Fara integrala, derivata sau frana de apropiere; BRAKE opreste turela. false = controlerul vechi.
     */
    public static boolean SIMPLE_CONTROL = true;
    public static double SIMPLE_KS = 0.16;
    public static double SIMPLE_KP = 0.008;
    public static double SIMPLE_MAX_POWER = 0.35;
    public static double SIMPLE_DEADBAND_DEG = 1.5;
    public static double SIMPLE_RESTART_DEG = 2.5;

    public static double kS = 0.122785; // ~0.8 x breakaway masurat (0.17) 0.122785
    /**
     * kS se reduce liniar spre 0 pana la aceasta eroare (grade).
     * Elimina overshoot-ul cauzat de rasturnarea brusca a kS cand eroarea trece prin 0.
     * Pune 0 ca sa dezactivezi taper-ul (comportament vechi).
     */
    public static double kS_TAPER_DEG = 3.0;///3
    /**
     * Plafon de putere. Viteza turelei peste breakaway (~0.17) creste cu (putere - 0.17), deci un plafon aproape de
     * breakaway limiteaza viteza indiferent de motor si opreste depasirea/oscilatia. Prea lenta? ridica spre 0.3.
     * Se hunteaza / depaseste? coboara spre 0.2.
     */
    public static double MAX_POWER = 0.45;

    /**
     * Limita de viteza de apropiere: turela nu are voie sa se apropie de tinta mai repede de
     * APPROACH_MIN_DPS + APPROACH_GAIN * |eroare| (grade/s, relativ la tinta). Peste asta puterea se taie (BRAKE),
     * deci turela ajunge la tinta in impulsuri mici in loc sa depaseasca si sa oscileze stanga-dreapta
     * (motor rapid + frecare statica mare). Nu depinde de castiguri.
     */
    public static boolean APPROACH_CONTROL = false;
    public static double APPROACH_GAIN = 6.0;
    public static double APPROACH_MIN_DPS = 10.0;
    /** Scaleaza puterea cu 12V/baterie, ca aceleasi castiguri sa mearga la orice tensiune. */
    public static boolean VOLTAGE_COMP = true;

    /** Sub eroarea asta (grade) motorul sta; porneste din nou doar peste RESTART_ERROR_DEG. */
    public static double TOLERANCE_DEG = 1.5;
    public static double RESTART_ERROR_DEG = 3.0;

    /**
     * Raportul turelei: 175/30 (aprox. 5.83:1).
     * Encoderul AndyMark e pe arborele motorului, deci face aprox. 5.83 rotatii la o rotatie a turelei.
     */
    public static double RAPORT_TURELA = 175.0 / 30.0;
    /**
     * Motorul e bar (6000 rpm), deci arborele cu encoderul absolut poate face peste o rotatie intre
     * doua loop-uri. Rotatiile se numara din encoderul incremental al motorului (cablul de encoder
     * in portul lui motorTurela), iar encoderul absolut da unghiul fin in interiorul rotatiei.
     * false = fara cablu de encoder: rotatiile se numara din diferenta citirilor absolute, ceea ce
     * merge doar daca arborele face sub o jumatate de rotatie pe loop (turela lenta).
     */
    public static boolean FOLOSESTE_ENCODER_MOTOR = false;
    /** Encoderul motorului bar goBILDA: 28 de pasi pe rotatie. */
    public static double TICKS_MOTOR_PE_ROTATIE = 28.0;
    /** +1 / -1: sensul encoderului motorului fata de encoderul absolut (vezi "Nepotrivire encodere"). */
    public static double QUAD_DIR = 1.0;
    /** Peste diferenta asta (grade de arbore) intre cele doua encodere numaram o eroare. */
    public static double SALT_SUSPECT_DEG = 120.0;

    /**
     * Limita de viteza ca encoderul absolut sa tina pasul. Rotatiile arborelui se numara din diferenta intre doua
     * citiri (vezi FOLOSESTE_ENCODER_MOTOR=false): peste o jumatate de rotatie (180 grade de arbore) intre doua
     * iteratii numaratoarea se pierde. Limita = MAX_SHAFT_DEG_PER_LOOP grade de arbore pe iteratie, la cea mai
     * lenta iteratie asteptata (max(WORST_LOOP_S, 2 * iteratia medie masurata)), convertita in grade de turela.
     * Peste SPEED_SOFT_FRAC din limita puterea in sensul miscarii scade liniar la 0 la limita.
     * Nu se aplica daca FOLOSESTE_ENCODER_MOTOR = true (rotatiile vin din encoderul motorului).
     */
    public static boolean SPEED_GOVERNOR = true;
    public static double MAX_SHAFT_DEG_PER_LOOP = 100.0;
    public static double WORST_LOOP_S = 0.05;
    public static double SPEED_SOFT_FRAC = 0.8;

    /** Filtru pe unghiul turelei (0..1, mai mic = mai neted dar mai lent). */
    public static double ENCODER_FILTER = 1.0; // 1.0 = fara filtru (filtrul adauga intarziere si destabilizeaza bucla); autotune-ul foloseste valoarea asta
    /** Filtru pe derivata (0..1, mai mic = mai neted). */
    public static double D_FILTER = 0.2;
    /** dt minim folosit la derivata (s), ca un loop foarte scurt sa nu dea spike. */
    public static double D_MIN_DT = 0.005;
    /** Feedforward activ doar peste aceasta viteza de rotatie a robotului (grade/s); sub ea e zgomot de odometrie. */
    public static double FF_MIN_RATE_DEG_S = 5.0;
    /** Filtru pe viteza robotului. */
    public static double RATE_FILTER = 0.3;
    /** Filtru pe viteza unghiulara a tintei folosita la feedforward. */
    public static double FF_RATE_FILTER = 0.3;

    /** In urmarire histerezis mai mic, ca sa nu intre in ciclul limita (zona moarta -> salt de putere -> depasire). */
    public static double TRACK_TOLERANCE_DEG = 0.5;
    public static double TRACK_RESTART_DEG = 1.0;

    /** Trim manual: grade per apasare. */
    public static double TRIM_STEP_DEG = 1.0;
    public static double TRIM_MAX_DEG = 20.0;

    /** Pozitia (grade fata de robot) pentru modul EMERGENCY FIX. */
    public static double FIXA_REL_DEG = 0.0;

    /**
     * Rata maxima de schimbare a tintei PD (grade/secunda).
     * Evita saltul brusc la activarea urmarire (apasare X):
     * slewedDesiredDeg porneste din pozitia curenta si urca lin spre tinta reala.
     * 180 deg/s = 0.5 s pentru a parcurge 90 grade.
     */
    public static double DESIRED_SLEW_RATE = 180.0;
    // slew-ul se aplica doar la activare/schimbare de mod; apoi tinta e urmarita direct (altfel ramane in urma la rotiri rapide)
    /** Daca tinta sare cu mai mult de atat intr-o iteratie, se reia slew-ul (nu mai sare instant). */
    public static double JUMP_RESLEW_DEG = 20.0;
    private boolean slewing = true;
    private int lastMode = -1;
    private double lastErrForRate = Double.NaN;
    private double targetRateFilt = 0.0;

    // ================= HARDWARE =================
    public final DcMotor motorTurela;
    public final absoluteEncoder encoder;
    private VoltageSensor batterySensor = null;

    // ================= CONTROL =================
    public boolean turelaStart = false;

    /**
     * Motorul turelei nu primeste putere pana nu apelezi permiteMotor() dupa START.
     * loop() poate fi chemat si in INIT (citeste encoderul, calculeaza tinta), dar turela sta.
     */
    private boolean motorPermis = false;

    /** Cheama dupa START (waitForStart / start()). De aici turela se poate misca. */
    public void permiteMotor() {
        motorPermis = true;
    }

    public boolean isMotorPermis() {
        return motorPermis;
    }

    // ================= TARGET =================
    public double targetx = 0.0;
    public double targety = 0.0;

    public void setTarget(double x, double y) {
        targetx = x;
        targety = y;
    }

    // ================= STATE =================
    public double currentx = 0.0;
    public double currenty = 0.0;

    public double headingRawDeg = 0.0;
    public double headingCopyDeg = 0.0;
    public double headingWrappedDeg = 0.0;

    public double targetHeadingDeg = 0.0;
    /** Eroarea de directie fata de target (field), pentru telemetrie / compatibilitate. */
    public double errorDeg = 0.0;

    public double startangle = 0.0;

    /** Unghiul dorit al turelei fata de robot. */
    public double desiredRelDeg = 0.0;
    /** Unghiul real al turelei fata de robot (din encoder, filtrat). */
    public double currentRelDeg = 0.0;
    /** Eroarea de pozitie a turelei (desired - current). */
    public double turretErrorDeg = 0.0;
    public double power = 0.0;

    private double lastTargetHeadingDeg = 0.0;
    /** Unghiul encoderului (0..360) cand turela e drept in fata; citit la init. */
    private double encoderZeroDeg = 0.0;
    /** Unghiul turelei nefiltrat (inainte de ENCODER_FILTER); folosit pentru protectia la limite. */
    public double rawRelDeg = 0.0;
    private double filteredEnc = Double.NaN;
    /** Ultima citire bruta a encoderului si unghiul total (multi-tura) fata de zero. */
    private double lastRawEnc = Double.NaN;
    private double encTotalDeg = 0.0;
    private int quad0 = 0;
    private double arboreStartDeg = 0.0;
    public double nepotrivireDeg = 0.0;
    public int SALTURI_SUSPECTE = 0;
    private double lastTurretError = 0.0;
    private double lastCurrentForD = Double.NaN;
    private double derivFilt = 0.0;
    // viteza turelei (din unghiul nefiltrat) si limitatorul de viteza
    private double lastRawRelForSpeed = Double.NaN;
    private double dtEma = 0.02;
    private double lastSlewedForRate = Double.NaN;
    private double targetSpeedFilt = 0.0;
    private volatile boolean encoderJump = false;
    private double glitchRaw = Double.NaN;
    // diagnostic salturi: ultimul salt (grade arbore), tensiunile, si min/max tensiune vazute vreodata
    public double lastJumpDeltaDeg = 0, lastJumpV = 0, lastJumpFromV = 0;
    public double vMaxSeen = -99, vMinSeen = 99;
    // protectie blocaj mecanic
    public static boolean STALL_PROTECT = true;
    public static double STALL_POWER = 0.15, STALL_SPEED_DPS = 3.0, STALL_ERR_DEG = 5.0, STALL_TIME_S = 0.4, STALL_PAUSE_S = 1.0;
    private double stallT = 0.0, stallPauseT = 0.0;
    public boolean stalled = false;
    /** Viteza turelei masurata (grade/s, + = unghiul creste). */
    public double turretSpeedDegPerS = 0.0;
    /** Limita curenta de viteza (grade/s de turela), 0 = limitator oprit. */
    public double speedLimitDegPerS = 0.0;
    /** De cate ori a redus limitatorul puterea (pentru autotune / telemetrie). */
    public int speedLimitHits = 0;
    // diagnostic zgomot tensiune encoder (fereastra 1 s)
    private long vWinStartMs = 0;
    private double vWinMin = 99, vWinMax = -99;
    public double vNoiseV = 0.0;
    private double lastHeadingForRate = Double.NaN;
    private double headingRateDegPerSec = 0.0;
    private long lastNanos = 0;
    private boolean holding = false;
    /** Tinta interpolata (slew rate limiter pe desiredRelDeg). */
    private double slewedDesiredDeg = 0.0;

    // ===== MANUAL TRIM (peste odometrie, grade) =====
    private double manualTrim = 0.0;

    public void trimLeft() {
        manualTrim = Range.clip(manualTrim + TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
    }

    public void trimRight() {
        manualTrim = Range.clip(manualTrim - TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
    }

    public void resetTrim() {
        manualTrim = 0.0;
    }

    public double getManualTrim() {
        return manualTrim;
    }

    // ===== EMERGENCY / FIX MODE =====
    private boolean turelaFixaActive = false;

    public boolean isTurelaFixaActive() {
        return turelaFixaActive;
    }

    /** Blocheaza turela la FIXA_REL_DEG fara sa strice update-ul de pose/power */
    /** true = fixa merge mereu la 0 (pozitia home a encoderului), ignorand FIXA_REL_DEG (setat de autotune). */
    private boolean fixaLaHome = false;

    /**
     * DPAD DOWN: turela se duce la pozitia home a encoderului (0 grade = fata robot, cea din INIT),
     * se opreste acolo si o tine permanent. Ignora FIXA_REL_DEG, care ramane pentru autotune.
     */
    public void enableTurelaHome() {
        enableTurelaFixa();
        fixaLaHome = true;
    }

    public void enableTurelaFixa() {
        fixaLaHome = false;
        turelaFixaActive = true;
        turelaStart = false;   // opreste cautarea / urmarirea cosului
        manualTrim = 0.0;
        integ = 0.0;
        holding = false;       // porneste din nou controlul spre 0 si apoi tine pozitia permanent
        slewing = true;
    }

    /** Compatibilitate cu codul vechi */
    public void turelaFixa() {
        enableTurelaFixa();
    }

    /** Iesi din emergency/fix */
    public void disableTurelaFixa() {
        turelaFixaActive = false;
    }

    public turelaodometrieNew(HardwareMap hw) {
        motorTurela = hw.get(DcMotor.class, "motorTurela");
        motorTurela.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurela.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTurela.setDirection(DcMotorSimple.Direction.REVERSE);
        encoder = new absoluteEncoder(hw);
        for (VoltageSensor vs : hw.getAll(VoltageSensor.class)) { batterySensor = vs; break; }
        GainStore.applyTurret();     // gainurile salvate de AutoTuneTurret
        GainStore.applyTurretHome(); // calibrarea "fata robot" salvata cu saveHomeHere()

        // prioritate: 1) calibrarea salvata cu TRIANGLE  2) zero din autonomie  3) pozitia curenta
        if (!Double.isNaN(ENCODER_HOME_DEG)) {
            encoder.update();
            encoderZeroDeg = ENCODER_HOME_DEG;
            filteredEnc = Double.NaN;
            lastRawEnc = Double.NaN;
        } else if (SharedAutoData.hasTurretZero) {
            encoderZeroDeg = SharedAutoData.turretZeroDeg;
        } else {
            setZeroAici();
        }
    }

    /** Pozitia curenta a turelei devine 0 (drept in fata). Turela trebuie sa fie dreapta. */
    public void setZeroAici() {
        encoder.update();
        encoderZeroDeg = wrap360(encoder.angle);
        filteredEnc = Double.NaN;
        lastRawEnc = Double.NaN;
    }

    /**
     * Salveaza pozitia curenta ca "fata robotului" (0 grade) in biobuzz_gains.json.
     * Apeleaza o singura data, cu turela pozitionata drept in fata.
     * De atunci inainte, la fiecare pornire turela se intoarce automat la aceasta pozitie in INIT.
     */
    public void saveHomeHere() {
        encoder.update();
        double homeDeg = wrap360(encoder.angle);
        ENCODER_HOME_DEG = homeDeg;
        savedTotalDeg = Double.NaN; // turela e acum in fata: numaratoarea porneste de la 0
        encoderZeroDeg = homeDeg;
        SharedAutoData.hasTurretZero = false; // calibrarea noua are prioritate fata de zero-ul din autonomie
        filteredEnc = Double.NaN;
        lastRawEnc = Double.NaN;
        GainStore.saveTurretHome(homeDeg);
    }

    /**
     * Permite motorului sa se miste spre 0 grade (fata robotului) inca din INIT.
     * Apeleaza inainte de init loop in TeleOp. Functioneaza corect doar dupa saveHomeHere().
     */
    public void permiteMotorInit() {
        motorPermis = true;
        turelaFixaActive = false;
        turelaStart = false;
    }

    public double getEncoderZeroDeg() {
        return encoderZeroDeg;
    }

    public void init() {
        manualTrim = 0.0;
        turelaFixaActive = false;
        turelaStart = false;
        holding = false;
        filteredEnc = Double.NaN;
        lastHeadingForRate = Double.NaN;
        lastNanos = 0;
        lastTurretError = 0.0;
        derivFilt = 0.0; lastCurrentForD = Double.NaN;
        lastRawRelForSpeed = Double.NaN;
        turretSpeedDegPerS = 0.0;
        slewedDesiredDeg = currentRelDeg;
        motorTurela.setPower(0);
    }

    /**
     * Re-achizitie dupa resetul de pozitie (Circle): reia tinta de la zero (filtre, derivata, feedforward, slew,
     * hold, protectia la blocaj) si repune encoderul la citire curata. Pastreaza modul curent: daca urmarea,
     * continua sa urmareasca noua tinta; daca era fixa, ramane fixa. Nu schimba numaratoarea rotatiilor.
     */
    public synchronized void recalibrate() {
        holding = false;
        slewing = true;
        lastMode = -1;
        lastHeadingForRate = Double.NaN;
        headingRateDegPerSec = 0.0;
        lastErrForRate = Double.NaN;
        targetRateFilt = 0.0;
        lastTurretError = 0.0;
        derivFilt = 0.0;
        lastCurrentForD = Double.NaN;
        lastSlewedForRate = Double.NaN;
        targetSpeedFilt = 0.0;
        lastRawRelForSpeed = Double.NaN;
        turretSpeedDegPerS = 0.0;
        stallT = 0.0;
        stallPauseT = 0.0;
        glitchRaw = Double.NaN;
        filteredEnc = Double.NaN;
        lastTargetHeadingDeg = 0.0;
        lastNanos = 0;
        slewedDesiredDeg = currentRelDeg;
    }

    public void enableSearchOdometrie() {
        turelaFixaActive = false;
        turelaStart = true;
    }

    /** Opreste urmarirea si readuce turela drept in fata (controlul ramane activ in loop()). */
    public void disableSearchOdometrie() {
        turelaStart = false;
        manualTrim = 0.0;
    }

    // ================= ENCODER =================
    /** Citeste encoderul pe un thread separat (~2 ms), ca rotatiile arborelui sa nu se piarda cand bucla principala e lenta. */
    public static boolean USE_SAMPLER_THREAD = true;
    /** Cea mai lenta perioada de esantionare asteptata cand ruleaza thread-ul (pentru limitatorul de viteza). */
    public static double SAMPLER_WORST_S = 0.03;
    /** Perioada de esantionare a thread-ului (ms). Prea mica incarca bus-ul hub-ului si incetineste bucla. */
    public static double SAMPLER_PERIOD_MS = 5.0;
    /** Media citirilor facute intre doua iteratii ale buclei principale (reduce zgomotul encoderului). */
    public static boolean AVERAGE_SAMPLES = true;
    // ultima pozitie numarata, pastrata intre opmode-uri (cat timp aplicatia ramane pornita)
    private static volatile double savedTotalDeg = Double.NaN;
    private static volatile double savedZeroDeg = Double.NaN;
    private double avgSum = 0.0;
    private int avgN = 0;
    private volatile long lastMainNanos = 0;
    private Thread samplerThread = null;
    private volatile boolean samplerRunning = false;

    private void ensureSampler() {
        lastMainNanos = System.nanoTime();
        if (!USE_SAMPLER_THREAD || (samplerThread != null && samplerThread.isAlive())) return;
        samplerRunning = true;
        samplerThread = new Thread(() -> {
            try {
                while (USE_SAMPLER_THREAD && (System.nanoTime() - lastMainNanos) < 500_000_000L) {
                    sampleEncoder();
                    Thread.sleep((long) Math.max(1, SAMPLER_PERIOD_MS));
                }
            } catch (Exception ignored) {
            } finally {
                samplerRunning = false;
            }
        }, "turela-encoder");
        samplerThread.setDaemon(true);
        samplerThread.start();
    }

    private double readTurretRelDeg() {
        ensureSampler();
        double turela;
        synchronized (this) {
            sampleEncoder();
            // media citirilor din thread de la ultima iteratie (reduce zgomotul de ~0.5 grade al encoderului)
            double tot = (AVERAGE_SAMPLES && avgN > 0) ? avgSum / avgN : encTotalDeg;
            avgSum = 0.0; avgN = 0;
            turela = ENCODER_DIR * tot / RAPORT_TURELA;
            rawRelDeg = ENCODER_DIR * encTotalDeg / RAPORT_TURELA; // ultima citire: pentru protectia la limite
        }
        if (Double.isNaN(filteredEnc)) filteredEnc = turela;
        filteredEnc += ENCODER_FILTER * (turela - filteredEnc);
        return filteredEnc;
    }

    private synchronized void sampleEncoder() {
        encoder.update();
        double raw = wrap360(encoder.angle);

        long nowMs = System.currentTimeMillis();
        vMaxSeen = Math.max(vMaxSeen, encoder.voltage);
        vMinSeen = Math.min(vMinSeen, encoder.voltage);
        vWinMin = Math.min(vWinMin, encoder.voltage);
        vWinMax = Math.max(vWinMax, encoder.voltage);
        if (nowMs - vWinStartMs > 1000) {
            vNoiseV = vWinMax - vWinMin;
            vWinMin = 99; vWinMax = -99; vWinStartMs = nowMs;
        }

        double absRel = wrap180(raw - encoderZeroDeg);

        // prima citire: presupunem turela la cel mult +/- 180/RAPORT_TURELA (30) grade de zero
        if (Double.isNaN(lastRawEnc)) {
            lastRawEnc = raw;
            encTotalDeg = absRel;
            // daca stim unde era turela la opmode-ul anterior (acelasi zero), alegem rotatia cea mai apropiata
            if (!Double.isNaN(savedTotalDeg) && Math.abs(wrap180(savedZeroDeg - encoderZeroDeg)) < 0.01) {
                encTotalDeg = absRel + 360.0 * Math.round((savedTotalDeg - absRel) / 360.0);
            }
            arboreStartDeg = encTotalDeg;
            quad0 = motorTurela.getCurrentPosition();
        }

        if (FOLOSESTE_ENCODER_MOTOR) {
            // rotatia aproximativa din encoderul motorului, unghiul exact din cel absolut
            double estimat = arboreStartDeg
                    + QUAD_DIR * (motorTurela.getCurrentPosition() - quad0) * 360.0 / TICKS_MOTOR_PE_ROTATIE;
            long rotatii = Math.round((estimat - absRel) / 360.0);
            encTotalDeg = rotatii * 360.0 + absRel;
            nepotrivireDeg = estimat - encTotalDeg;
            if (Math.abs(nepotrivireDeg) > SALT_SUSPECT_DEG) SALTURI_SUSPECTE++;
        } else {
            double delta = wrap180(raw - lastRawEnc);
            if (Math.abs(delta) > SALT_SUSPECT_DEG) {
                SALTURI_SUSPECTE++;
                encoderJump = true;
                lastJumpDeltaDeg = delta;
                lastJumpV = encoder.voltage;
                lastJumpFromV = lastRawEnc / 360.0 * (3.3 / 3.125);
                // prima citire-salt e tratata ca zgomot: o ignoram. Daca urmatoarea o confirma (aproape de ea), e miscare reala.
                boolean confirmat = !Double.isNaN(glitchRaw) && Math.abs(wrap180(raw - glitchRaw)) < SALT_SUSPECT_DEG / 2.0;
                if (!confirmat) {
                    glitchRaw = raw;
                    delta = 0.0;
                    raw = lastRawEnc;   // pastram baza veche
                } else {
                    glitchRaw = Double.NaN;
                }
            } else {
                glitchRaw = Double.NaN;
            }
            encTotalDeg += delta;
        }
        lastRawEnc = raw;
        savedTotalDeg = encTotalDeg;
        savedZeroDeg = encoderZeroDeg;
        avgSum += encTotalDeg;
        avgN++;
    }

    /** 12V / tensiunea bateriei (1.0 daca VOLTAGE_COMP e oprit sau senzorul nu citeste). */
    public double voltageScale() {
        if (!VOLTAGE_COMP || batterySensor == null) return 1.0;
        double v = batterySensor.getVoltage();
        return v > 1.0 ? 12.0 / v : 1.0;
    }

    // ================= ACCES PENTRU AUTO-TUNE =================
    /** Unghiul turelei fata de robot (grade), acelasi pe care il foloseste controlerul. */
    public double readAngleDeg() {
        currentRelDeg = readTurretRelDeg();
        return currentRelDeg;
    }

    /** Putere directa (pozitiv = unghiul creste); ocoleste controlerul. Doar pentru auto-tune. */
    public void setRawPower(double u) {
        power = Range.clip(u, -1.0, 1.0);
        motorTurela.setPower(power * MOTOR_DIR);
    }

    // ================= LOOP =================
    public void loop() {

        // ===== dt =====
        long now = System.nanoTime();
        double dt = (lastNanos == 0) ? 0.02 : (now - lastNanos) / 1e9;
        lastNanos = now;
        if (dt < 1e-3) dt = 1e-3;
        if (dt > 0.2) dt = 0.2;

        // ===== Citeste mereu pose-ul robotului =====
        double robotX = readX();
        double robotY = readY();

        headingRawDeg = readHeadingDegRaw();
        headingCopyDeg = headingRawDeg + startangle;
        headingWrappedDeg = wrap360(headingCopyDeg);

        // pozitia axei turelei / punctului de iesire (offset fata de centrul robotului)
        currentx = CalculateTargetRPM.shooterX(robotX, robotY, headingWrappedDeg);
        currenty = CalculateTargetRPM.shooterY(robotX, robotY, headingWrappedDeg);

        // viteza de rotatie a robotului (filtrata) pentru feedforward
        if (!Double.isNaN(lastHeadingForRate)) {
            double rate = wrap180(headingWrappedDeg - lastHeadingForRate) / dt;
            headingRateDegPerSec += RATE_FILTER * (rate - headingRateDegPerSec);
        }
        lastHeadingForRate = headingWrappedDeg;

        // ===== Update live pentru CalculateTargetPower MEREU =====
        if (targetPower != null) {
            targetPower.updateFromTurela(currentx, currenty, headingWrappedDeg);
            targetPower.updateTarget(targetx, targety);
        }

        // ===== Unghi dorit al turelei fata de robot =====
        double dx = targetx - currentx;
        double dy = targety - currenty;
        if (Math.abs(dx) > 1e-6 || Math.abs(dy) > 1e-6) {
            lastTargetHeadingDeg = headingToTargetDeg(currentx, currenty, targetx, targety);
        }
        targetHeadingDeg = lastTargetHeadingDeg;
        errorDeg = wrap180(targetHeadingDeg - headingWrappedDeg);

        boolean tracking = turelaStart && !turelaFixaActive;
        boolean controlActiv = tracking || turelaFixaActive;
        double ff = 0.0;

        if (turelaFixaActive) {
            desiredRelDeg = fixaLaHome ? 0.0 : FIXA_REL_DEG;
        } else if (tracking) {
            desiredRelDeg = errorDeg + manualTrim;
            // viteza unghiulara a tintei fata de robot (rotatie robot + translatie), cu semn corect automat
            if (!Double.isNaN(lastErrForRate)) {
                targetRateFilt += FF_RATE_FILTER * (wrap180(errorDeg - lastErrForRate) / dt - targetRateFilt);
            }
            lastErrForRate = errorDeg;
            if (Math.abs(targetRateFilt) > FF_MIN_RATE_DEG_S) ff = targetRateFilt * kFF;
        } else {
            desiredRelDeg = 0.0;               // doar pentru telemetrie
        }
        if (!tracking) { lastErrForRate = Double.NaN; targetRateFilt = 0.0; }
        if (tracking) {
            // alege echivalentul (+-360) din limite cel mai aproape de turela; in zona moarta din spate ramane pe limita curenta
            double best = 0.0, bestCost = Double.MAX_VALUE;
            for (int k = -1; k <= 1; k++) {
                double raw = desiredRelDeg + 360.0 * k;
                double c = Range.clip(raw, MIN_REL_DEG, MAX_REL_DEG);
                double cost = Math.abs(c - currentRelDeg) + Math.abs(c - raw) * 1000.0; // in limite = penalizare 0
                if (cost < bestCost) { bestCost = cost; best = c; }
            }
            if (Math.abs(best - (desiredRelDeg + 360.0 * Math.round((best - desiredRelDeg) / 360.0))) > 1e-9) ff = 0.0; // in zona moarta: fara FF
            desiredRelDeg = best;
        }
        desiredRelDeg = Range.clip(desiredRelDeg, MIN_REL_DEG, MAX_REL_DEG);

        // ===== Controller pe encoderul absolut =====
        encoderJump = false;
        currentRelDeg = readTurretRelDeg();

        // viteza turelei din unghiul nefiltrat + limita de viteza (encoderul absolut trebuie sa tina pasul)
        dtEma += 0.1 * (dt - dtEma);
        if (!Double.isNaN(lastRawRelForSpeed)) {
            turretSpeedDegPerS += 0.5 * ((rawRelDeg - lastRawRelForSpeed) / dt - turretSpeedDegPerS);
        }
        lastRawRelForSpeed = rawRelDeg;
        speedLimitDegPerS = (SPEED_GOVERNOR && !FOLOSESTE_ENCODER_MOTOR)
                ? MAX_SHAFT_DEG_PER_LOOP / (samplerRunning ? SAMPLER_WORST_S : Math.max(WORST_LOOP_S, 2.0 * dtEma)) / RAPORT_TURELA
                : 0.0;

        // Slew rate limiter: cand e inactiv urmareste pozitia curenta → la activare porneste lin
        int mode = turelaFixaActive ? 2 : (tracking ? 1 : 0);
        if (mode != lastMode) { slewing = true; lastMode = mode; }
        if (!controlActiv) {
            slewedDesiredDeg = currentRelDeg;
            slewing = true;
        } else if (slewing) {
            double maxSlew = DESIRED_SLEW_RATE * dt;
            double diff = desiredRelDeg - slewedDesiredDeg;
            slewedDesiredDeg += Range.clip(diff, -maxSlew, maxSlew);
            if (Math.abs(diff) <= maxSlew) slewing = false; // a ajuns din urma: de aici urmarire directa
        } else {
            if (Math.abs(desiredRelDeg - slewedDesiredDeg) > JUMP_RESLEW_DEG) slewing = true; // salt (trecere prin spate): limiteaza viteza
            else slewedDesiredDeg = desiredRelDeg;
        }
        turretErrorDeg = slewedDesiredDeg - currentRelDeg;

        double absErr = Math.abs(turretErrorDeg);
        // controlerul simplu are histerezis mai larg decat zgomotul encoderului (~0.5 grade)
        double tol = SIMPLE_CONTROL ? SIMPLE_DEADBAND_DEG : (controlActiv ? TRACK_TOLERANCE_DEG : TOLERANCE_DEG);
        double restart = SIMPLE_CONTROL ? SIMPLE_RESTART_DEG : (controlActiv ? TRACK_RESTART_DEG : RESTART_ERROR_DEG);
        if (absErr <= tol) { holding = true; integ = 0.0; }
        else if (absErr > restart) holding = false;

        // derivata pe pozitia masurata (nu pe eroare): zgomotul tintei nu mai intra in kD, iar feedforward-ul se ocupa de miscarea tintei
        double deriv = Double.isNaN(lastCurrentForD) ? 0.0 : -(currentRelDeg - lastCurrentForD) / Math.max(dt, D_MIN_DT);
        lastCurrentForD = currentRelDeg;
        lastTurretError = turretErrorDeg;
        derivFilt += D_FILTER * (deriv - derivFilt);

        double ksScale = (kS_TAPER_DEG > 0)
                ? Math.min(1.0, Math.abs(turretErrorDeg) / kS_TAPER_DEG)
                : 1.0;
        double p = 0.0;
        if (controlActiv) {
            if (!holding) {
                if (kI > 0 && absErr < I_ZONE_DEG && Math.abs(turretSpeedDegPerS) < STALL_SPEED_DPS * 3) {
                    integ = Range.clip(integ + kI * turretErrorDeg * dt, -I_MAX, I_MAX);
                } else if (absErr >= I_ZONE_DEG) {
                    integ = 0.0;
                }
                if (integ * turretErrorDeg < 0) integ = 0.0;   // a trecut de tinta: nu mai impinge
                p = kP * turretErrorDeg + kD * derivFilt + ff + integ + kS * Math.signum(turretErrorDeg) * ksScale;
            } else if (tracking) {
                integ = 0.0;
                p = ff; // mentine feedforward-ul cat timp robotul se roteste
            }
        }

        if (SIMPLE_CONTROL) {
            p = 0.0;
            if (controlActiv && !holding) {
                p = Math.signum(turretErrorDeg) * (SIMPLE_KS + SIMPLE_KP * absErr) + ff;
                p = Range.clip(p, -SIMPLE_MAX_POWER, SIMPLE_MAX_POWER);
            }
        }

        // viteza tintei (slewed) pentru viteza de apropiere relativa
        if (!Double.isNaN(lastSlewedForRate)) {
            targetSpeedFilt += 0.5 * ((slewedDesiredDeg - lastSlewedForRate) / dt - targetSpeedFilt);
        }
        lastSlewedForRate = slewedDesiredDeg;
        // limita de apropiere: daca turela se apropie prea repede de tinta, taie puterea (frana)
        if (!SIMPLE_CONTROL && APPROACH_CONTROL && controlActiv && !holding) {
            double closing = (turretSpeedDegPerS - targetSpeedFilt) * Math.signum(turretErrorDeg);
            if (closing > APPROACH_MIN_DPS + APPROACH_GAIN * Math.abs(turretErrorDeg)) p = 0.0;
        }
        // p=0 cand !controlActiv → frana pasiva BRAKE, fara jitter de la kS
        p *= voltageScale();
        p = Range.clip(p, -MAX_POWER, MAX_POWER) * MOTOR_DIR;

        // protectie la limite: folosim rawRelDeg (nefiltrat) ca sa prindem depasirea imediat
        double softMax = MAX_REL_DEG - LIMIT_BUFFER_DEG;
        double softMin = MIN_REL_DEG + LIMIT_BUFFER_DEG;
        boolean beyondMax = rawRelDeg >= softMax && (p * MOTOR_DIR) > 0;
        boolean beyondMin = rawRelDeg <= softMin && (p * MOTOR_DIR) < 0;
        if (beyondMax || beyondMin) p = 0.0;

        // limitator de viteza: nu accelera mai departe in sensul miscarii aproape de limita encoderului absolut
        if (speedLimitDegPerS > 0) {
            double vAbs = Math.abs(turretSpeedDegPerS);
            double start = SPEED_SOFT_FRAC * speedLimitDegPerS;
            if (vAbs > start && (p * MOTOR_DIR) * turretSpeedDegPerS > 0) {
                p *= Math.max(0.0, 1.0 - (vAbs - start) / Math.max(speedLimitDegPerS - start, 1e-6));
                speedLimitHits++;
            }
        }
        // salt suspect al encoderului: numaratoarea poate fi pierduta, nu mai impinge in aceasta iteratie
        if (encoderJump) p = 0.0;

        // blocaj mecanic: putere mare, nu se misca, eroare mare => taie puterea o perioada (nu forta motorul in limita)
        if (STALL_PROTECT) {
            if (stallPauseT > 0) {
                stallPauseT -= dt;
                p = 0.0;
                stalled = true;
            } else {
                stalled = false;
                if (Math.abs(p) > STALL_POWER && Math.abs(turretSpeedDegPerS) < STALL_SPEED_DPS && absErr > STALL_ERR_DEG) stallT += dt;
                else stallT = 0.0;
                if (stallT > STALL_TIME_S) { stallPauseT = STALL_PAUSE_S; stallT = 0.0; p = 0.0; }
            }
        }

        if (!motorPermis) p = 0.0;   // in INIT turela nu se misca

        power = p;
        motorTurela.setPower(power);

        // ===== Telemetrie =====
        telLine(turelaFixaActive ? "=== TURELA EMERGENCY FIX ===" : "=== TURELA ODOMETRIE + ENCODER ===");
        telData("Current X", "%.2f", currentx);
        telData("Current Y", "%.2f", currenty);
        telData("Heading WRAPPED (deg)", "%.2f", headingWrappedDeg);
        telData("Target X", "%.2f", targetx);
        telData("Target Y", "%.2f", targety);
        telData("Target Heading (deg)", "%.2f", targetHeadingDeg);
        telData("Error field (deg)", "%.2f", errorDeg);
        telData("Encoder total (deg)", "%.1f", encTotalDeg);
        telData("Salturi suspecte encoder", SALTURI_SUSPECTE);
        telData("Encoder V acum / zgomot 1s (V)", "%.4f / %.4f", encoder.voltage, vNoiseV);
        telData("Ultimul salt: delta(deg arbore) / V inainte / V dupa", "%.0f / %.3f / %.3f", lastJumpDeltaDeg, lastJumpFromV, lastJumpV);
        telData("V encoder min / max vazut (asteptat 0 / 1.056)", "%.3f / %.3f", vMinSeen, vMaxSeen);
        telData("Nepotrivire encodere (deg arbore)", "%.1f", nepotrivireDeg);
        telData("Turela desired rel", "%.2f", desiredRelDeg);
        telData("Turela slewed target", "%.2f", slewedDesiredDeg);
        telData("Turela current rel (filt)", "%.2f", currentRelDeg);
        telData("Turela raw rel", "%.2f", rawRelDeg);
        telData("Turela error", "%.2f", turretErrorDeg);
        telData("Home calibrat", !Double.isNaN(ENCODER_HOME_DEG));
        telData("Viteza turela / limita (deg/s)", "%.0f / %.0f", turretSpeedDegPerS, speedLimitDegPerS);
        telData("Limitator viteza activari", speedLimitHits);
        telData("Thread encoder activ", samplerRunning);
        telData("Robot rate (deg/s)", "%.1f", headingRateDegPerSec);
        telData("ManualTrim (deg)", "%.2f", manualTrim);
        telData("Power", "%.3f", power);
        telData("Holding", holding);
        telData("Blocaj mecanic (pauza)", stalled);
        telData("Mod fix / home / tracking", turelaFixaActive + " / " + fixaLaHome + " / " + turelaStart);
        telData("Integrala", "%.3f", integ);
        telData("Motor permis (dupa START)", motorPermis);

        if (targetPower != null) {
            telData("Dist (in)", "%.2f", targetPower.getDistance());
            telData("Shooter Power RAW", "%.3f", targetPower.getPowerRaw());
            telData("Shooter Power FILT", "%.3f", targetPower.getPower());
        }
    }
}
