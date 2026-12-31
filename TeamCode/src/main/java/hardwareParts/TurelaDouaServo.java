package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import util.FieldCoords;

@Config
@Configurable
public class TurelaDouaServo {

    public enum Stare { HOLD, TRACKING }
    public enum SursaTinta { AUTO, ODOMETRIE, VIZIUNE }

    // ================= SERVO =================
    public static double GRADE_CURSA = 360.0;
    public static double SERVO_DIR = -1.0;

    // ================= MISCARE =================
    public static double MIN_DEG = -180.0;
    public static double MAX_DEG = 180.0;
    public static double VITEZA = 360.0;
    public static double CAPAT_HYST_DEG = 10.0;
    public static double TINTA_DEADBAND_DEG = 0.5;

    // ================= TINTA =================
    public static double TRIM_STEP_DEG = 2.0;
    public static double TRIM_MAX_DEG = 15.0;
    public static SursaTinta SURSA = SursaTinta.AUTO;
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

    public TurelaDouaServo(HardwareMap hw) {
        servo1 = hw.get(Servo.class, "servoTurela1");
        servo2 = hw.get(Servo.class, "servoTurela2");
    }
    public void init() {
        stare = Stare.HOLD;
        tintaDeg = unghiZero();
        comandaDeg = tintaDeg;
        trimDeg = 0;
        lastUpdateNs = 0;
        scrie();
    }

    // ================= COMENZI =================

    public void startTracking() { stare = Stare.TRACKING; }

    public void stopTracking() { holdAt(comandaDeg); }

    public void returnToZero() { holdAt(unghiZero()); }

    public void holdAt(double deg) {
        stare = Stare.HOLD;
        tintaDeg = Range.clip(deg, MIN_DEG, MAX_DEG);
    }

    public void trimLeft()  { trim(+TRIM_STEP_DEG); }
    public void trimRight() { trim(-TRIM_STEP_DEG); }
    public void resetTrim() { trimDeg = 0; }

    private void trim(double pas) {
        if (stare == Stare.HOLD) holdAt(tintaDeg + pas);
        else trimDeg = Range.clip(trimDeg + pas, -TRIM_MAX_DEG, TRIM_MAX_DEG);
    }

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
    public void update(Pose robotPose) {
        long now = System.nanoTime();
        double dt = lastUpdateNs == 0 ? 0.0 : Math.min((now - lastUpdateNs) / 1e9, 0.1);
        lastUpdateNs = now;

        aimOdoDeg = aimOdometrie(robotPose);
        aimVizDeg = aimViziune();
        double aim = alegeAim(now);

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

    private static double unghiZero() { return SERVO_DIR < 0 ? MAX_DEG : MIN_DEG; }

    private static double pozitie(double grade) {
        return Range.clip(SERVO_DIR * (grade - unghiZero()) / GRADE_CURSA, 0.0, 1.0);
    }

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

    private double aimOdometrie(Pose p) {
        if (p == null || Double.isNaN(goalX) || Double.isNaN(goalY)) return Double.NaN;
        double headingDeg = Math.toDegrees(p.heading());
        double x = FieldCoords.clampX(p.x());
        double y = FieldCoords.clampY(p.y());
        double dx = goalX - CalculateTargetRPM.shooterX(x, y, headingDeg);
        double dy = goalY - CalculateTargetRPM.shooterY(x, y, headingDeg);
        return TurelaBioBuzz.wrap180(Math.toDegrees(Math.atan2(dy, dx)) - headingDeg);
    }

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
