package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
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
    public static double ENCODER_DIR = -1.0;
    /** Daca motorul fuge de tinta in loc sa mearga spre ea, pune -1. */
    public static double MOTOR_DIR = -1.0;

    /**
     * Limitele mecanice (grade fata de robot) ca sa nu se rasuceasca cablurile.
     * Cursa totala: 360 grade, adica 180 de fiecare parte fata de pozitia drept in fata.
     * LIMIT_BUFFER_DEG: motorul se opreste cu atata grade inainte de limita fizica (pentru inerție).
     */
    public static double MIN_REL_DEG = -160.0;
    public static double MAX_REL_DEG = 160.0;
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

    public static double kP = 0.01;
    public static double kD = 0.0002;
    /** Feedforward pe viteza de rotatie a robotului (putere per grad/secunda). */
    public static double kFF = 0.0; // 0 = fara feedforward (valoarea veche 0.0009578 era ghicita de autotune, nu masurata)
    /** Putere minima pentru a invinge frecarea cand e in afara zonei moarte. */
    public static double kS = 0.14; // ~0.8 x breakaway masurat (0.17)
    /**
     * kS se reduce liniar spre 0 pana la aceasta eroare (grade).
     * Elimina overshoot-ul cauzat de rasturnarea brusca a kS cand eroarea trece prin 0.
     * Pune 0 ca sa dezactivezi taper-ul (comportament vechi).
     */
    public static double kS_TAPER_DEG = 3.0;
    /**
     * Plafon de putere. Viteza turelei peste breakaway (~0.17) creste cu (putere - 0.17), deci un plafon aproape de
     * breakaway limiteaza viteza indiferent de motor si opreste depasirea/oscilatia. Prea lenta? ridica spre 0.3.
     * Se hunteaza / depaseste? coboara spre 0.2.
     */
    public static double MAX_POWER = 0.22;

    /**
     * Limita de viteza de apropiere: turela nu are voie sa se apropie de tinta mai repede de
     * APPROACH_MIN_DPS + APPROACH_GAIN * |eroare| (grade/s, relativ la tinta). Peste asta puterea se taie (BRAKE),
     * deci turela ajunge la tinta in impulsuri mici in loc sa depaseasca si sa oscileze stanga-dreapta
     * (motor rapid + frecare statica mare). Nu depinde de castiguri.
     */
    public static boolean APPROACH_CONTROL = true;
    public static double APPROACH_GAIN = 6.0;
    public static double APPROACH_MIN_DPS = 10.0;
    /** Scaleaza puterea cu 12V/baterie, ca aceleasi castiguri sa mearga la orice tensiune. */
    public static boolean VOLTAGE_COMP = true;

    /** Sub eroarea asta (grade) motorul sta; porneste din nou doar peste RESTART_ERROR_DEG. */
    public static double TOLERANCE_DEG = 1.5;
    public static double RESTART_ERROR_DEG = 3.0;

    /**
     * Raportul turelei din CAD: fulie GT2 30T pe motor -> curea -> GT2 180T pe turela = 6:1.
     * Encoderul AndyMark e pe arborele motorului, deci face 6 rotatii la o rotatie a turelei.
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
    public static double D_FILTER = 0.3;
    /** dt minim folosit la derivata (s), ca un loop foarte scurt sa nu dea spike. */
    public static double D_MIN_DT = 0.005;
    /** Feedforward activ doar peste aceasta viteza de rotatie a robotului (grade/s); sub ea e zgomot de odometrie. */
    public static double FF_MIN_RATE_DEG_S = 5.0;
    /** Filtru pe viteza robotului. */
    public static double RATE_FILTER = 0.3;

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
    private double derivFilt = 0.0;
    // viteza turelei (din unghiul nefiltrat) si limitatorul de viteza
    private double lastRawRelForSpeed = Double.NaN;
    private double dtEma = 0.02;
    private double lastSlewedForRate = Double.NaN;
    private double targetSpeedFilt = 0.0;
    private boolean encoderJump = false;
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
    public void enableTurelaFixa() {
        turelaFixaActive = true;
        turelaStart = false;
        manualTrim = 0.0;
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

        // prioritate: 1) zero din autonomie  2) calibrare salvata  3) pozitia curenta
        if (SharedAutoData.hasTurretZero) {
            encoderZeroDeg = SharedAutoData.turretZeroDeg;
        } else if (!Double.isNaN(ENCODER_HOME_DEG)) {
            encoder.update();
            encoderZeroDeg = ENCODER_HOME_DEG;
            filteredEnc = Double.NaN;
            lastRawEnc = Double.NaN;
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
        derivFilt = 0.0;
        lastRawRelForSpeed = Double.NaN;
        turretSpeedDegPerS = 0.0;
        slewedDesiredDeg = currentRelDeg;
        motorTurela.setPower(0);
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
    private double readTurretRelDeg() {
        encoder.update();
        double raw = wrap360(encoder.angle);

        long nowMs = System.currentTimeMillis();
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
            arboreStartDeg = absRel;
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
            if (Math.abs(delta) > SALT_SUSPECT_DEG) { SALTURI_SUSPECTE++; encoderJump = true; }
            encTotalDeg += delta;
        }
        lastRawEnc = raw;

        double turela = ENCODER_DIR * encTotalDeg / RAPORT_TURELA;
        rawRelDeg = turela; // nefiltrat — folosit pentru protectia la limite
        if (Double.isNaN(filteredEnc)) filteredEnc = turela;
        filteredEnc += ENCODER_FILTER * (turela - filteredEnc);
        return filteredEnc;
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
            desiredRelDeg = FIXA_REL_DEG;
        } else if (tracking) {
            desiredRelDeg = errorDeg + manualTrim;
            if (Math.abs(headingRateDegPerSec) > FF_MIN_RATE_DEG_S) {
                ff = -headingRateDegPerSec * kFF;  // robotul se roteste => turela compenseaza
            }
        } else {
            desiredRelDeg = 0.0;               // doar pentru telemetrie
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
                ? MAX_SHAFT_DEG_PER_LOOP / Math.max(WORST_LOOP_S, 2.0 * dtEma) / RAPORT_TURELA
                : 0.0;

        // Slew rate limiter: cand e inactiv urmareste pozitia curenta → la activare porneste lin
        if (!controlActiv) {
            slewedDesiredDeg = currentRelDeg;
        } else {
            double maxSlew = DESIRED_SLEW_RATE * dt;
            slewedDesiredDeg += Range.clip(desiredRelDeg - slewedDesiredDeg, -maxSlew, maxSlew);
        }
        turretErrorDeg = slewedDesiredDeg - currentRelDeg;

        double absErr = Math.abs(turretErrorDeg);
        if (absErr <= TOLERANCE_DEG) holding = true;
        else if (absErr > RESTART_ERROR_DEG) holding = false;

        double deriv = (turretErrorDeg - lastTurretError) / Math.max(dt, D_MIN_DT);
        lastTurretError = turretErrorDeg;
        derivFilt += D_FILTER * (deriv - derivFilt);

        double ksScale = (kS_TAPER_DEG > 0)
                ? Math.min(1.0, Math.abs(turretErrorDeg) / kS_TAPER_DEG)
                : 1.0;
        double p = 0.0;
        if (controlActiv) {
            if (!holding) {
                p = kP * turretErrorDeg + kD * derivFilt + ff + kS * Math.signum(turretErrorDeg) * ksScale;
            } else if (tracking) {
                p = ff; // mentine feedforward-ul cat timp robotul se roteste
            }
        }

        // viteza tintei (slewed) pentru viteza de apropiere relativa
        if (!Double.isNaN(lastSlewedForRate)) {
            targetSpeedFilt += 0.5 * ((slewedDesiredDeg - lastSlewedForRate) / dt - targetSpeedFilt);
        }
        lastSlewedForRate = slewedDesiredDeg;
        // limita de apropiere: daca turela se apropie prea repede de tinta, taie puterea (frana)
        if (APPROACH_CONTROL && controlActiv && !holding) {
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
        telData("Nepotrivire encodere (deg arbore)", "%.1f", nepotrivireDeg);
        telData("Turela desired rel", "%.2f", desiredRelDeg);
        telData("Turela slewed target", "%.2f", slewedDesiredDeg);
        telData("Turela current rel (filt)", "%.2f", currentRelDeg);
        telData("Turela raw rel", "%.2f", rawRelDeg);
        telData("Turela error", "%.2f", turretErrorDeg);
        telData("Home calibrat", !Double.isNaN(ENCODER_HOME_DEG));
        telData("Viteza turela / limita (deg/s)", "%.0f / %.0f", turretSpeedDegPerS, speedLimitDegPerS);
        telData("Limitator viteza activari", speedLimitHits);
        telData("Robot rate (deg/s)", "%.1f", headingRateDegPerSec);
        telData("ManualTrim (deg)", "%.2f", manualTrim);
        telData("Power", "%.3f", power);
        telData("Holding", holding);
        telData("Motor permis (dupa START)", motorPermis);

        if (targetPower != null) {
            telData("Dist (in)", "%.2f", targetPower.getDistance());
            telData("Shooter Power RAW", "%.3f", targetPower.getPowerRaw());
            telData("Shooter Power FILT", "%.3f", targetPower.getPower());
        }
    }
}
