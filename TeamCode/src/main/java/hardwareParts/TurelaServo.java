package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class TurelaServo {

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

    private CalculateTargetPower targetPower = null;

    public void setCalculateTargetPower(CalculateTargetPower calc) {
        this.targetPower = calc;
    }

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

    private double lastHeadingDeg = 0.0;
    private double lastX = 0.0;
    private double lastY = 0.0;

    private double readHeadingDegRaw() {
        if (poseProvider == null || !poseProvider.isReady()) return lastHeadingDeg;
        lastHeadingDeg = Math.toDegrees(poseProvider.getHeadingRad());
        return lastHeadingDeg;
    }

    private double readX() {
        if (poseProvider == null || !poseProvider.isReady()) return lastX;
        lastX = poseProvider.getX();
        return lastX;
    }

    private double readY() {
        if (poseProvider == null || !poseProvider.isReady()) return lastY;
        lastY = poseProvider.getY();
        return lastY;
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

    public static double headingToTargetDeg(
            double currentx, double currenty,
            double targetx, double targety) {

        double dx = targetx - currentx;
        double dy = targety - currenty;
        return wrap360(Math.toDegrees(Math.atan2(dy, dx)));
    }

    public final Servo servoTurela;
    public final Servo servoTurela2;
    public boolean turelaStart = false;
    public double targetx = 0.0;
    public double targety = 0.0;

    public void setTarget(double x, double y, double deg) {
        targetx = x;
        targety = y;
    }

    public double currentx = 0.0;
    public double currenty = 0.0;

    public double headingRawDeg = 0.0;
    public double headingCopyDeg = 0.0;
    public double headingWrappedDeg = 0.0;

    public double targetHeadingDeg = 0.0;
    public double errorDeg = 0.0;
    public double turretAngleDeg = 0.0;

    public double precizie = 2.0;
    public static double startangle = 0.0;

    //pozitii netestate trebuie calibrate pt servourile noi
    public static double SERVO_CENTER       = 0.5;
    public static double DEG_TO_SERVO_RIGHT = 0.32 / 90.0;   // panta spre 0.82
    public static double DEG_TO_SERVO_LEFT  = 0.50 / 100.0;  // panta spre 0.0
    public static boolean POSITIVE_ANGLE_DECREASES_SERVO = true;

    //Min si max netesteate
    public double minServo = 0.1;//0.15
    public double maxServo = 0.82;

    public static double HOME_POS = 0.5;
    public double servoposition = 0.5;
    public double servoStep = 0.01;
    private double lastTargetHeadingDeg = 0.0;
    public boolean servoSaturat = false;
    public double servoNeclipat = 0.5;
    private double manualTrim = 0.0;
    public double manualTrimMax = 0.50;

    public static double TRIM_CONTINUOUS_STEP = 0.01;

    public void trimLeft() {
        manualTrim += servoStep;
        manualTrim = Range.clip(manualTrim, -manualTrimMax, manualTrimMax);
    }

    public void trimRight() {
        manualTrim -= servoStep;
        manualTrim = Range.clip(manualTrim, -manualTrimMax, manualTrimMax);
    }

    public void trimLeftContinuous() {
        manualTrim += TRIM_CONTINUOUS_STEP;
        manualTrim = Range.clip(manualTrim, -manualTrimMax, manualTrimMax);
    }

    public void trimRightContinuous() {
        manualTrim -= TRIM_CONTINUOUS_STEP;
        manualTrim = Range.clip(manualTrim, -manualTrimMax, manualTrimMax);
    }

    public void resetTrim() {
        manualTrim = 0.0;
    }

    public double getManualTrim() {
        return manualTrim;
    }
    private void setServos(double pos) {
        servoTurela.setPosition(pos);
        servoTurela2.setPosition(pos);
    }

    private boolean turelaFixaActive = false;
    public double fixaPos = 0.5;
    public boolean isTurelaFixaActive() {
        return turelaFixaActive;
    }
    public void enableTurelaFixa() {
        turelaFixaActive = true;
        turelaStart = false;
        manualTrim = 0.0;

        servoposition = Range.clip(fixaPos, minServo, maxServo);
        setServos(servoposition);
    }

    public void turelaFixa() {
        enableTurelaFixa();
    }

    public void disableTurelaFixa() {
        turelaFixaActive = false;
    }

    public TurelaServo(HardwareMap hw) {
        servoTurela = hw.get(Servo.class, "servoTurela");
        servoTurela2 = hw.get(Servo.class, "servoTurela2");
    }

    public void init() {
        servoposition = HOME_POS;
        manualTrim = 0.0;
        turelaFixaActive = false;
        turelaStart = false;
        setServos(servoposition);
    }

    public void enableSearchOdometrie() {
        turelaFixaActive = false;
        turelaStart = true;
    }

    public void disableSearchOdometrie() {
        turelaStart = false;
        servoposition = HOME_POS;
        manualTrim = 0.0;
        setServos(servoposition);
    }

    public void setServoPosition(double pos) {
        servoTurela.setPosition(pos);
        servoTurela2.setPosition(pos);
    }

    private double angleToServo(double angleDeg) {
        boolean angleSidePositive = angleDeg > 0;

        boolean goesToLowServo = POSITIVE_ANGLE_DECREASES_SERVO == angleSidePositive;

        double slope = goesToLowServo ? DEG_TO_SERVO_LEFT : DEG_TO_SERVO_RIGHT;
        double signedStep = Math.abs(angleDeg) * slope;

        return goesToLowServo ? (SERVO_CENTER - signedStep)
                : (SERVO_CENTER + signedStep);
    }

    public void loop() {

        currentx = readX();
        currenty = readY();

        headingRawDeg = readHeadingDegRaw();
        headingCopyDeg = headingRawDeg + startangle;
        headingWrappedDeg = wrap360(headingCopyDeg);

        if (targetPower != null) {
            targetPower.updateFromTurela(currentx, currenty, headingWrappedDeg);
            targetPower.updateTarget(targetx, targety);
        }

        if (turelaFixaActive) {
            servoposition = Range.clip(fixaPos, minServo, maxServo);
            setServos(servoposition);

            telLine("=== TURELA EMERGENCY FIX ===");
            telData("FixPos", "%.3f", fixaPos);
            telData("Servo Pos", "%.3f", servoposition);
            telData("Current X", "%.2f", currentx);
            telData("Current Y", "%.2f", currenty);
            telData("Heading WRAPPED (deg)", "%.2f", headingWrappedDeg);

            if (targetPower != null) {
                telData("Dist (in)", "%.2f", targetPower.getDistance());
                telData("Shooter Power RAW", "%.3f", targetPower.getPowerRaw());
                telData("Shooter Power FILT", "%.3f", targetPower.getPower());
            }
            return;
        }

        if (!turelaStart) return;

        double dx = targetx - currentx;
        double dy = targety - currenty;

        if (Math.abs(dx) > 1e-6 || Math.abs(dy) > 1e-6) {
            lastTargetHeadingDeg =
                    headingToTargetDeg(currentx, currenty, targetx, targety);
        }

        targetHeadingDeg = lastTargetHeadingDeg;
        errorDeg = wrap180(targetHeadingDeg - headingWrappedDeg);

        turretAngleDeg = errorDeg;

        double baseServo;
        if (Math.abs(turretAngleDeg) < precizie) {
            baseServo = SERVO_CENTER;
        } else {
            baseServo = angleToServo(turretAngleDeg);
        }

        servoposition = baseServo + manualTrim;

        servoNeclipat = servoposition;
        servoposition = Range.clip(servoposition, minServo, maxServo);
        servoSaturat = Math.abs(servoNeclipat - servoposition) > 1e-4;

        setServos(servoposition);

        telLine("=== TURELA ODOMETRIE (2 SERVO) ===");
        telData("Current X", "%.2f", currentx);
        telData("Current Y", "%.2f", currenty);
        telData("Heading RAW (deg)", "%.2f", headingRawDeg);
        telData("Heading COPY (deg)", "%.2f", headingCopyDeg);
        telData("Heading WRAPPED (deg)", "%.2f", headingWrappedDeg);
        telData("Target X", "%.2f", targetx);
        telData("Target Y", "%.2f", targety);
        telData("Target Heading (deg)", "%.2f", targetHeadingDeg);
        telData("Error (deg)", "%.2f", errorDeg);
        telData("Turret Angle (deg)", "%.2f", turretAngleDeg);

        telData("BaseServo", "%.3f", baseServo);
        telData("ManualTrim", "%.3f", manualTrim);
        telData("Servo Neclipat", "%.3f", servoNeclipat);
        telData("Servo Pos", "%.3f", servoposition);
        telData(">>> SERVO SATURAT?", servoSaturat);
        telData("In Precision?", Math.abs(errorDeg) < precizie);

        if (targetPower != null) {
            telData("Dist (in)", "%.2f", targetPower.getDistance());
            telData("Shooter Power RAW", "%.3f", targetPower.getPowerRaw());
            telData("Shooter Power FILT", "%.3f", targetPower.getPower());
        }
    }
}