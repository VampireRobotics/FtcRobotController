package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import util.FieldCoords;

/**
 * Turela 360 pe doua servouri (servoTurela1 + servoTurela2, aceeasi pozitie la ambele).
 *
 * Unghiul turelei: grade fata de fata robotului, pozitiv = trigonometric (spre stanga robotului), 0 = drept in fata.
 * Servourile nu trimit pozitia inapoi: unghiul "comandat" e ce le cerem, nu o masuratoare.
 * ATENTIE: init() duce turela pe zero cu viteza maxima a servourilor (nu stim de unde pleaca).
 */
@Config
@Configurable
public class TurelaDouaServo {

    public enum Stare { HOLD, TRACKING }
    /** ODOMETRIE / VIZIUNE / AUTO (viziune cand vede cosul, altfel odometrie). */
    public enum SursaTinta { AUTO, ODOMETRIE, VIZIUNE }

    // ================= SERVO =================
    /** Pozitia servo la care turela e drept in fata. */
    public static double POZ_ZERO = 0.5;
    /** Cate grade face TURELA cand servoul merge de la 0 la 1. De masurat cu TestTurelaDouaServo! */
    public static double GRADE_CURSA = 360.0;
    /** +1 / -1: daca un unghi pozitiv duce turela spre DREAPTA robotului, pune -1. De verificat pe robot! */
    public static double SERVO_DIR = 1.0;

    // ================= MISCARE =================
    /** MAX_DEG = stanga, MIN_DEG = dreapta. */
    public static double MIN_DEG = -180.0;
    public static double MAX_DEG = 180.0;
    /** Viteza maxima a comenzii (grade / s). */
    public static double VITEZA = 360.0;
    /** Cand tinta trece de capatul cursei, turela sta la capat inca atatea grade inainte sa faca turul pe partea cealalta. */
    public static double CAPAT_HYST_DEG = 10.0;
    /** Schimbarile de tinta mai mici de atat sunt ignorate in TRACKING (zgomot de odometrie / viziune). */
    public static double TINTA_DEADBAND_DEG = 0.5;

    // ================= TINTA =================
    public static double TRIM_STEP_DEG = 2.0;
    public static double TRIM_MAX_DEG = 15.0;
    public static SursaTinta SURSA = SursaTinta.AUTO;
    /** In AUTO, viziunea preia tinta doar dupa ce e valida continuu atatea ms. */
    public static double VIZIUNE_CONFIRM_MS = 100.0;

    private final Servo servo1, servo2;
    private HiveVision vision = null;

    private Stare stare = Stare.HOLD;
    private double tintaDeg = 0;
    private double comandaDeg = 0;
    private double trimDeg = 0;
    private double goalX = Double.NaN, goalY = Double.NaN;
    private double aimOdoDeg = Double.NaN, aimVizDeg = Double.NaN;
    private String sursaActiva = "-";
    private long vizValidSinceNs = 0;
    private long lastUpdateNs = 0;

    /** Nu misca turela; miscarea incepe la init(). */
    public TurelaDouaServo(HardwareMap hw) {
        servo1 = hw.get(Servo.class, "servoTurela1");
        servo2 = hw.get(Servo.class, "servoTurela2");
    }

    /** Duce turela pe zero si o tine acolo. */
    public void init() {
        stare = Stare.HOLD;
        tintaDeg = 0;
        comandaDeg = 0;
        trimDeg = 0;
        lastUpdateNs = 0;
        scrie();
    }

    // ================= COMENZI =================

    public void startTracking() { stare = Stare.TRACKING; }

    /** Turela ramane la unghiul comandat acum. */
    public void stopTracking() { holdAt(comandaDeg); }

    public void returnToZero() { holdAt(0.0); }

    public void holdAt(double deg) {
        stare = Stare.HOLD;
        tintaDeg = Range.clip(deg, MIN_DEG, MAX_DEG);
    }

    public void trimLeft()  { trim(+TRIM_STEP_DEG); }
    public void trimRight() { trim(-TRIM_STEP_DEG); }
    public void resetTrim() { trimDeg = 0; }

    /** TRACKING: corectie peste unghiul spre cos (tinuta minte). HOLD: muta direct turela. */
    private void trim(double pas) {
        if (stare == Stare.HOLD) holdAt(tintaDeg + pas);
        else trimDeg = Range.clip(trimDeg + pas, -TRIM_MAX_DEG, TRIM_MAX_DEG);
    }

    /** Pozitia cosului pe teren (FieldCoords, inch). */
    public void setTarget(double x, double y) {
        goalX = x;
        goalY = y;
    }

    public void setVision(HiveVision v) { vision = v; }

    public void nextSursa() {
        SursaTinta[] s = SursaTinta.values();
        SURSA = s[(SURSA.ordinal() + 1) % s.length];
    }

    public Stare getStare() { return stare; }
    public double getComandaDeg() { return comandaDeg; }

    // ================= LOOP =================

    /** Cheama o data pe loop. robotPose: FieldCoords, heading in radiani; null daca localizarea lipseste. */
    public void update(Pose robotPose) {
        long now = System.nanoTime();
        double dt = lastUpdateNs == 0 ? 0.0 : Math.min((now - lastUpdateNs) / 1e9, 0.1);
        lastUpdateNs = now;

        aimOdoDeg = aimOdometrie(robotPose);
        aimVizDeg = aimViziune();
        double aim = alegeAim(now);

        // fara nicio sursa, tinta ramane ultima
        if (stare == Stare.TRACKING && !Double.isNaN(aim)) {
            double noua = alegeUnghi(aim + trimDeg);
            if (Math.abs(noua - tintaDeg) > TINTA_DEADBAND_DEG) tintaDeg = noua;
        }

        double pasMax = Math.abs(VITEZA) * dt;
        comandaDeg += Range.clip(tintaDeg - comandaDeg, -pasMax, pasMax);
        scrie();
    }

    // ================= INTERN =================

    private void scrie() {
        double poz = pozitie(comandaDeg);
        servo1.setPosition(poz);
        servo2.setPosition(poz);
    }

    /** Grade turela -> pozitie servo (0..1). */
    private static double pozitie(double grade) {
        return Range.clip(POZ_ZERO + SERVO_DIR * grade / GRADE_CURSA, 0.0, 1.0);
    }

    /**
     * Acelasi unghi pe teren se poate atinge ca a sau a +/- 360. Se ia cel mai apropiat de tinta de acum, daca iese
     * din cursa cu cel mult CAPAT_HYST_DEG (turela sta la capat); altfel cel care iese cel mai putin din cursa.
     */
    private double alegeUnghi(double aim) {
        double a = TurelaBioBuzz.wrap180(aim);
        double b = a > 0 ? a - 360.0 : a + 360.0;
        double aproape = Math.abs(a - tintaDeg) <= Math.abs(b - tintaDeg) ? a : b;
        double departe = aproape == a ? b : a;
        double ales = inAfara(aproape) <= CAPAT_HYST_DEG || inAfara(aproape) <= inAfara(departe) ? aproape : departe;
        return Range.clip(ales, MIN_DEG, MAX_DEG);
    }

    private static double inAfara(double deg) {
        return Math.abs(deg - Range.clip(deg, MIN_DEG, MAX_DEG));
    }

    private double alegeAim(long now) {
        boolean viz = !Double.isNaN(aimVizDeg);
        boolean odo = !Double.isNaN(aimOdoDeg);
        if (!viz) vizValidSinceNs = 0;
        else if (vizValidSinceNs == 0) vizValidSinceNs = now;

        switch (SURSA) {
            case ODOMETRIE:
                sursaActiva = odo ? "odometrie" : "odometrie (lipsa)";
                return aimOdoDeg;
            case VIZIUNE:
                sursaActiva = viz ? "viziune" : "viziune (nu vede cosul)";
                return aimVizDeg;
            default:
                if (viz && (!odo || (now - vizValidSinceNs) / 1e6 >= VIZIUNE_CONFIRM_MS)) {
                    sursaActiva = "AUTO: viziune";
                    return aimVizDeg;
                }
                sursaActiva = odo ? "AUTO: odometrie" : "AUTO: nicio sursa";
                return aimOdoDeg;
        }
    }

    /** Unghiul spre cos fata de fata robotului, din pozitia pe teren. */
    private double aimOdometrie(Pose p) {
        if (p == null || Double.isNaN(goalX) || Double.isNaN(goalY)) return Double.NaN;
        double headingDeg = Math.toDegrees(p.heading());
        double x = FieldCoords.clampX(p.x());
        double y = FieldCoords.clampY(p.y());
        double dx = goalX - CalculateTargetRPM.shooterX(x, y, headingDeg);
        double dy = goalY - CalculateTargetRPM.shooterY(x, y, headingDeg);
        return TurelaBioBuzz.wrap180(Math.toDegrees(Math.atan2(dy, dx)) - headingDeg);
    }

    /** Unghiul spre cos din Limelight. Cu camera pe turela se aduna unghiul comandat (fara compensare de latenta). */
    private double aimViziune() {
        if (vision == null || !vision.isValid()) return Double.NaN;
        double b = vision.getBearingDeg();
        if (vision.isCameraPeTurela()) b += comandaDeg;
        return TurelaBioBuzz.wrap180(b);
    }

    public void addTelemetry(Telemetry t) {
        t.addLine("--- Turela doua servouri ---");
        t.addData("Stare", stare);
        t.addData("Turela comanda / tinta", "%.1f / %.1f deg", comandaDeg, tintaDeg);
        t.addData("Pozitie servo", "%.3f", pozitie(comandaDeg));
        t.addData("SHARE = sursa tinta / activa", "%s / %s", SURSA, sursaActiva);
        t.addData("Tinta odometrie / viziune", "%.1f / %.1f deg", aimOdoDeg, aimVizDeg);
        t.addData("Trim", "%.1f deg", trimDeg);
    }
}
