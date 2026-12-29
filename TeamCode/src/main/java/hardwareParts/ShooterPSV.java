package hardwareParts;

import static androidx.core.math.MathUtils.clamp;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Iterator;

import autotune.GainStore;

@Config
@Configurable
public class ShooterPSV {

    public final DcMotorEx motorShooterMaster;
    public final DcMotorEx motorShooter;
    public final Servo unghi;
    public final Telemetry telemetry;
    private final CalculateTargetRPM rpmCalc;

    private VoltageSensor batterySensor;
    public double batteryVoltage = 0.0;

    public static double MOTOR_TICKS_PER_REV = 28;
    public static double MOTOR_MAX_RPM = 6000;
    public static double MOTOR_GEAR_RATIO = 1.0;

    public static double kS = 0;  // offset static (putere minima la pornire)
    public static double kV = 1.21555;   // feedforward: kS + kV*(RPM/MAX_RPM) = putere motor 1.22009
    public static double kP = 3.647;   // proportional: corecteaza eroarea reziduala 3.66028
    public static double kI = 0;   // integral (0 = oprit); setat de AutoTuneShooter doar daca e nevoie
    public static double I_MAX = 0.15; // limita contributiei integrale (putere)

    public static boolean VOLTAGE_COMP = true;

    public static double MIN_CMD = 0.05;

    public static double VEL_ALPHA = 0.306601; // filtru EMA pe RPM (setat de AutoTuneShooter) 0.297762
    public static final double COAST_POWER = 0.8;
    public static double maxRPM = 4994; // MAX RPM TARGET
    public static double ANGLE_ADJUST = 0.05;        // nefolosit acum (compensarea in banda MID a fost scoasa)
    public static double angleAdjustCircle = 0.030;

    public static boolean USE_ANGLE_TABLE = true;

    public static double[] angDist = {24, 46, 48, 60, 72, 84};
    public static double[] angVal  = {0.15, 0.2, 0.25, 0.3, 0.35, 0.4};

    public static double DIST_FILTER = 0.2;

    public static boolean RPM_ANGLE_COMPENSATION = false;

    public static boolean BURST_ANGLE_DROP = true;

    public static double ANGLE_NEAR_MAX_DIST = 36.0; // sub asta -> ANGLE_NEAR
    public static double ANGLE_FAR_MIN_DIST  = 72.0; // de la asta in sus -> ANGLE_FAR
    public static double ANGLE_HYST_IN       = 4.0;  // histerezis la praguri (inch)
    public static double ANGLE_NEAR     = 0.15;
    public static double ANGLE_MID      = 0.3;
    public static double ANGLE_MID_MAX  = 0.35;      // nefolosit acum
    public static double ANGLE_FAR      = 0.4;

    private final double thresholdRPM = 100; // RPM THRESHOLD

    public boolean enabled = true;
    public boolean on = false;

    public double rawVelocityRPM = 0;
    public double wheelVelocityRPM = 0;

    public double targetRPM = 500;
    public double targetAngle = 0;   // ce se trimite la servo (baseAngle + eventual drop)
    public static double startanglecicle = 0;
    public double POWER = 0;
    public double TARGET = 0; // target RPM

    public static double SERVO_STEP = 0.05;
    public static final double SERVO_MIN = 0.35;
    public static final double SERVO_MIN_HIGH = 0.2;
    public static final double SERVO_MAX = 0.9;

    private boolean autoEnabled = false;
    private boolean autoCircleAngle = false;
    private double servoPos = SERVO_MIN;
    private double baseAngle = 0.0;      // unghiul "adevarat", fara drop

    private double distFilt = Double.NaN;
    private int zone = -1;
    public double dbg_distFilt = 0;

    public int selectedMode = 0;
    public boolean locked = false;

    public int pipeline = 0;
    public int targetID = 20;
    private boolean dpadLeftPrev = false, dpadRightPrev = false, aPrev = false;

    public double dbg_ty = 0;
    public double dbg_angle = 0;
    public double dbg_distRaw = 0;
    public double dbg_dist = 0;
    public double dbg_servoTarget = 0;
    public boolean dbg_hasTag = false;
    public boolean dbg_sweep = false;

    public double distance = 0.0;

    private int shotCount = 0;
    public static double DROP_AFTER_2 = 0.03;

    private boolean burstActive = false;
    private boolean droppedThisBurst = false;
    private double burstHomeAngle = 0;

    public static double V_MIN = 12;
    public static double V_MAX = 14.4;
    public static double DROP_MAX_AT_130 = 0;
    public static double DIST_MAX_FOR_DROP = 140.0;

    private boolean prevInBand = false;
    private double integral = 0.0;
    private long lastUpdateNs = 0;
    private long dropUntilMs = 0;
    private long lastDropMs = 0;

    public static long DROP_TIME_MS = 85;
    public static long DROP_COOLDOWN_MS = 1;
    public static double DROP_AMOUNT = 0.03;
    public static double DROP_THRESHOLD = 100.0; // RPM threshold
    public static double DROP_MIN_TARGET_RPM = 200;

    public static int DROP_SIGN = +1;

    public ShooterPSV(HardwareMap hw, Telemetry tel, CalculateTargetRPM calc) {
        telemetry = tel;
        rpmCalc = calc;

        motorShooterMaster = hw.get(DcMotorEx.class, "motorShooter");
        motorShooter = hw.get(DcMotorEx.class, "motorShooter2");
        unghi = hw.get(Servo.class, "unghi");

        motorShooterMaster.setDirection(DcMotorSimple.Direction.FORWARD);
        motorShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        motorShooterMaster.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorShooterMaster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorShooterMaster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Iterator<VoltageSensor> it = hw.voltageSensor.iterator();
        batterySensor = it.hasNext() ? it.next() : null;

        setUnghi(servoPos);

        GainStore.applyShooter(); // castigurile salvate de AutoTuneShooter (daca exista)
    }

    public boolean ready() { return ready(thresholdRPM); }

    public boolean ready(double threshold) {
        return Math.abs(this.TARGET - wheelVelocityRPM) < threshold;
    }

    public void read() {
        double ticksPerSec = getTicksPerSec(); // media celor doua encodere, ticks/sec
        rawVelocityRPM = ticksPerSec / MOTOR_TICKS_PER_REV * 60.0 / MOTOR_GEAR_RATIO;
        wheelVelocityRPM += VEL_ALPHA * (rawVelocityRPM - wheelVelocityRPM);
    }

    public void enableAutoAngle(boolean en) { autoEnabled = en; }
    public void autocircleAngle(boolean en) { autoCircleAngle = en; }

    public void beginShootingBurst() {
        if (burstActive) return;
        burstActive = true;

        droppedThisBurst = false;
        shotCount = 0;

        burstHomeAngle = getUnghi();
    }

    public void endShootingBurst() {
        if (!burstActive) return;

        setUnghi(burstHomeAngle);

        shotCount = 0;
        droppedThisBurst = false;
        burstActive = false;
    }

    public void registerShotInBurst() {
        if (!burstActive) beginShootingBurst();

        shotCount++;

        if (BURST_ANGLE_DROP && !droppedThisBurst && shotCount >= 2) {
            setUnghi(burstHomeAngle + SERVO_STEP);
            droppedThisBurst = true;
        }
    }

    public void resetShotCounter() {
        shotCount = 0;
        droppedThisBurst = false;
    }

    private double readBatteryVoltage() {
        if (batterySensor == null) return 0.0;
        double v = batterySensor.getVoltage();
        if (v < 1.0) return 0.0;
        return v;
    }

    private double computeVoltageDrop() {
        double tV = (batteryVoltage - V_MIN) / (V_MAX - V_MIN);
        tV = Range.clip(tV, 0.0, 1.0);

        double tD = (DIST_MAX_FOR_DROP <= 0.0) ? 0.0 : (distance / DIST_MAX_FOR_DROP);
        tD = Range.clip(tD, 0.0, 1.0);

        return DROP_MAX_AT_130 * tV * tD;
    }

    private double angleFromTable(double d) {
        int n = Math.min(angDist.length, angVal.length);
        if (n == 0) return baseAngle;
        if (d <= angDist[0]) return angVal[0];
        if (d >= angDist[n - 1]) return angVal[n - 1];
        for (int i = 0; i < n - 1; i++) {
            if (d <= angDist[i + 1]) {
                double t = (d - angDist[i]) / (angDist[i + 1] - angDist[i]);
                return angVal[i] + t * (angVal[i + 1] - angVal[i]);
            }
        }
        return angVal[n - 1];
    }

    private double angleFromZones(double d) {
        double h = ANGLE_HYST_IN;
        if (zone == -1) {
            zone = d < ANGLE_NEAR_MAX_DIST ? 0 : (d < ANGLE_FAR_MIN_DIST ? 1 : 2);
        } else if (zone == 0 && d > ANGLE_NEAR_MAX_DIST + h) {
            zone = 1;
        } else if (zone == 1 && d < ANGLE_NEAR_MAX_DIST - h) {
            zone = 0;
        } else if (zone == 1 && d > ANGLE_FAR_MIN_DIST + h) {
            zone = 2;
        } else if (zone == 2 && d < ANGLE_FAR_MIN_DIST - h) {
            zone = 1;
        }
        return zone == 0 ? ANGLE_NEAR : (zone == 1 ? ANGLE_MID : ANGLE_FAR);
    }

    private void updateAutoAngle() {
        if (!autoEnabled) return;
        distFilt = Double.isNaN(distFilt) ? distance : distFilt + DIST_FILTER * (distance - distFilt);
        dbg_distFilt = distFilt;
        double a = USE_ANGLE_TABLE ? angleFromTable(distFilt) : angleFromZones(distFilt);
        baseAngle = clamp(a, SERVO_MIN, SERVO_MAX);
    }

    public void updateFromPose(double x, double y, double headingDeg, boolean setRPM) {
        if (rpmCalc == null) return;

        rpmCalc.updateFromPose(x, y, headingDeg);
        distance = rpmCalc.getDistance();

        if (setRPM) setTargetRPM(rpmCalc.getRPM());
    }

    public void update() {
        if (!enabled) return;

        distance = (rpmCalc != null) ? rpmCalc.getDistance() : 0.0;

        // unghiul se calculeaza mereu (si cu shooterul oprit)
        updateAutoAngle();

        if (!on) {
            prevInBand = false;
            dropUntilMs = 0;
            targetAngle = baseAngle;

            motorShooterMaster.setPower(0);
            motorShooter.setPower(0);
            return;
        }

        batteryVoltage = readBatteryVoltage();

        this.TARGET = targetRPM;
        double error = TARGET - wheelVelocityRPM;
        double errorNorm = error / MOTOR_MAX_RPM;

        double ff = kS + kV * (TARGET / MOTOR_MAX_RPM);

        double fb = kP * errorNorm;

        long nowNs = System.nanoTime();
        double dt = (lastUpdateNs == 0) ? 0.0 : Math.min((nowNs - lastUpdateNs) / 1e9, 0.1);
        lastUpdateNs = nowNs;
        double iTerm = 0.0;
        if (kI > 0) {
            double candidate = integral + errorNorm * dt;
            double unsat = ff + fb + kI * candidate;
            if (unsat > 0 && unsat < 1.0) integral = candidate;
            iTerm = Range.clip(kI * integral, -I_MAX, I_MAX);
        } else {
            integral = 0.0;
        }

        double cmd = ff + fb + iTerm;
        if (VOLTAGE_COMP && batteryVoltage > 1.0) cmd *= 12.0 / batteryVoltage;
        this.POWER = Range.clip(cmd, 0, 1.0);

        if (targetRPM < DROP_MIN_TARGET_RPM) {
            prevInBand = false;
        } else {
            long now = System.currentTimeMillis();

            double errSmooth = TARGET - wheelVelocityRPM;
            double errFast = TARGET - rawVelocityRPM;

            boolean wasInBand = Math.abs(errSmooth) < DROP_THRESHOLD;
            boolean fastOut = Math.abs(errFast) > DROP_THRESHOLD;

            if (wasInBand && fastOut && (now - lastDropMs) > DROP_COOLDOWN_MS) {
                dropUntilMs = now + DROP_TIME_MS;
                lastDropMs = now;
            }

            prevInBand = wasInBand;
        }

        if (autoCircleAngle) {
            double errAngle = TARGET - wheelVelocityRPM;

            if (Math.abs(errAngle) < thresholdRPM) {
                baseAngle = startanglecicle;
            } else {
                baseAngle = clamp(
                        baseAngle + errAngle * angleAdjustCircle / 100.0,
                        SERVO_MIN,
                        SERVO_MAX
                );
            }
        }

        if (RPM_ANGLE_COMPENSATION && System.currentTimeMillis() < dropUntilMs) {
            double signed = (DROP_SIGN >= 0) ? DROP_AMOUNT : -DROP_AMOUNT;
            targetAngle = clamp(baseAngle + signed, SERVO_MIN, SERVO_MAX);
        } else {
            targetAngle = baseAngle;
        }
    }

    public void write() {
        if (!enabled) return;

        unghi.setPosition(targetAngle);
        servoPos = targetAngle;

        if (!on) {
            motorShooterMaster.setPower(0);
            motorShooter.setPower(0);
            return;
        }

        double outPower = POWER - computeVoltageDrop();
        outPower = Range.clip(outPower, MIN_CMD, 1.0);

        motorShooterMaster.setPower(outPower);
        motorShooter.setPower(outPower);
    }

    public void on() {
        motorShooterMaster.setMotorEnable();
        motorShooter.setMotorEnable();
        enabled = true;
        on = true;

        motorShooterMaster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        prevInBand = ready(DROP_THRESHOLD);
        integral = 0.0;
        lastUpdateNs = 0;

        dropUntilMs = 0;
        lastDropMs = 0;
    }

    public void off() {
        on = false;
        motorShooterMaster.setPower(0);
        motorShooter.setPower(0);

        motorShooterMaster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        targetRPM = 0.0;
        POWER = 0.0;
        integral = 0.0;
        lastUpdateNs = 0;

        prevInBand = false;
        dropUntilMs = 0;
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (enabled) return;

        motorShooterMaster.setMotorDisable();
        motorShooter.setMotorDisable();
    }

    public void setTargetRPM(double rpm) {
        targetRPM = clamp(rpm, 0.0, maxRPM);
    }

    public void setMotorPower(double power) {
        motorShooterMaster.setPower(power);
        motorShooter.setPower(power);
    }

    public double getTicksPerSec() {
        return motorShooterMaster.getVelocity();
    }

    public double getRPM() {
        return ((getTicksPerSec() / MOTOR_TICKS_PER_REV) * 60) / MOTOR_GEAR_RATIO;
    }

    public void setTargetAngle(double angle01) {
        targetAngle = clamp(angle01, SERVO_MIN, SERVO_MAX);
        baseAngle = targetAngle;
    }

    public void setUnghi(double pos) {
        servoPos = Range.clip(pos, SERVO_MIN, SERVO_MAX);
        unghi.setPosition(servoPos);
        targetAngle = servoPos;
        baseAngle = targetAngle;
    }

    public double getUnghi() { return servoPos; }

    public void unghi_sus() { setUnghi(getUnghi() - SERVO_STEP); }
    public void unghi_jos() { setUnghi(getUnghi() + SERVO_STEP); }
    public void poz0() { setUnghi(SERVO_MIN); }

    public void init() {
        setUnghi(servoPos);
        telemetry.addLine("Init:  select BLUE/RED (DPAD) + LOCK (CROSS).");
        setTargetRPM(0.0);
        on = false;

        burstActive = false;
        droppedThisBurst = false;
        shotCount = 0;
        burstHomeAngle = getUnghi();

        distFilt = Double.NaN;
        zone = -1;

        prevInBand = false;
        dropUntilMs = 0;
        lastDropMs = 0;
    }

    public void printTelemetry() {
        telemetry.addData("[ShooterPSV] On", on);
        telemetry.addData("[ShooterPSV] TargetRPM", "%.0f", TARGET);
        telemetry.addData("[ShooterPSV] ActualRPM", "%.0f", wheelVelocityRPM);
        telemetry.addData("[ShooterPSV] Error", "%.0f", TARGET - wheelVelocityRPM);
        telemetry.addData("[ShooterPSV] Ticks/s Master", "%.0f", motorShooterMaster.getVelocity());
        telemetry.addData("[ShooterPSV] Power", "%.3f", POWER);
        telemetry.addData("[ShooterPSV] Angle", "%.3f", targetAngle);
        telemetry.addData("[ShooterPSV] Distance / filtrata", "%.1f / %.1f", distance, dbg_distFilt);
        telemetry.addData("[ShooterPSV] Battery", "%.2f", batteryVoltage);
    }
}