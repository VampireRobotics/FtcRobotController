package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.matrices.OpenGLMatrix;

import autotune.GainStore;

@Config
@Configurable
public class Sasiu {

    // ===== Calibrare (setate de AutoTuneDrive; valorile implicite = comportamentul vechi) =====
    /** Putere minima ca roata sa porneasca (se adauga peste orice comanda nenula). */
    public static double DRIVE_KS = 0.0824295; // vechi: 0.073
    /** Echilibru stanga/dreapta: stanga *= (1 - B), dreapta *= (1 + B), ca robotul sa mearga drept. */
    public static double DRIVE_BALANCE = 0.0152481; // vechi: 0.0037

    /** Heading lock: cand stick-ul de rotire e lasat, robotul tine directia (IMU din Control Hub). */
    public static boolean HEADING_LOCK = false;
    public static double HEADING_KP = 0.0501878;   // putere per grad (vechi: 0.108)
    public static double HEADING_KD = 0.00913363;   // putere per grad/s (vechi: 0.017)
    /** Semnul vitezei de yaw cand turn > 0 (masurat de AutoTuneDrive). */
    public static double TURN_YAW_SIGN = -1.0;
    public static double HEADING_DEADBAND = 0.05;
    public static double HEADING_MAX_POWER = 0.6;
    /** Directia retinuta se ia abia dupa ce robotul aproape s-a oprit din rotit (grade/s). */
    public static double HEADING_CAPTURE_RATE = 30.0;

    /** Montarea Control Hub-ului pe robot (pentru IMU). */
    public static RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
    public static RevHubOrientationOnRobot.UsbFacingDirection IMU_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ===== Velocity mode (SDK RUN_USING_ENCODER per wheel; set by AutoTuneDriveVel) =====
    /** Switch: true = wheels follow a target speed (needs a saved AutoTuneDriveVel); false = raw power (old behaviour).
     *  OFF: the drive motors' encoder ports hold the ODOMETRY PODS, not the motor encoders, so a hub velocity loop
     *  would regulate on pod ticks (or on nothing, for the port with no pod) -> runaway / wrong speeds. */
    public static boolean VELOCITY_MODE = false;
    /** Wheel speed (ticks/s) that a full stick command maps to. 0 = never tuned -> velocity mode is ignored. */
    public static double DRIVE_MAX_TPS = 0.0;
    /** Per-wheel hub F (= 32767 / that wheel's max ticks/s), order lf, lr, rf, rr. */
    public static double VEL_F_LF = 0.0, VEL_F_LR = 0.0, VEL_F_RF = 0.0, VEL_F_RR = 0.0;
    /** P = VEL_P_FRAC * F, I = VEL_I_FRAC * P. */
    public static double VEL_P_FRAC = 0.1;
    public static double VEL_I_FRAC = 0.1;

    private boolean velApplied = false;
    private double appliedPFrac = Double.NaN, appliedIFrac = Double.NaN;
    private double appliedF0 = Double.NaN, appliedF1 = Double.NaN, appliedF2 = Double.NaN, appliedF3 = Double.NaN;

    private double speed = 0.85;// 1.75
    public Telemetry telemetry;
    public HardwareMap hardwaremap;

    public DcMotor rightFront;
    public DcMotor rightRear;
    public DcMotor leftFront;
    public DcMotor leftRear;

    public IMU imu = null;
    private boolean holdValid = false;
    private double holdHeadingDeg = 0.0;

    //   public Servo pinionLeft;
    //   public Servo pinionRight;

    public Sasiu(HardwareMap hardwaremap, Telemetry telemetry) {
        this.hardwaremap = hardwaremap;
        this.telemetry = telemetry;

        rightFront = hardwaremap.get(DcMotor.class,"rightFront");
        rightRear  = hardwaremap.get(DcMotor.class,"rightRear");
        leftFront  = hardwaremap.get(DcMotor.class,"leftFront");
        leftRear   = hardwaremap.get(DcMotor.class,"leftRear");


        // Aceleasi directii ca in pedro/Constants.java. Fara ele, cand Pedro NU e creat (ex. AutoTune),
        // partea stanga ramane FORWARD si "rotire pe loc" devine mers in spate.
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        GainStore.applyDrive(); // calibrarea salvata de AutoTuneDrive (daca exista)
        GainStore.applyDriveVel(); // PIDF de viteza salvat de AutoTuneDriveVel (daca exista)

       /*pinionLeft = hardwaremap.get(Servo.class, "pinionLeft");
       pinionRight = hardwaremap.get(Servo.class, "pinionRight");*/
    }

    public double getSpeed() {
        return speed;
    }

    // ===== IMU =====
    /**
     * Hub-ul e montat inclinat (pitch) pe axa stanga-dreapta. Pornim de la orientarea
     * IMU_LOGO / IMU_USB (logo spre fata, USB sus) si o rotim cu IMU_PITCH_DEG in jurul axei X
     * (dreapta) a robotului. +45 = logo spre fata si in sus, USB sus si spre spate.
     * Daca yaw-ul iese cu semn gresit sau nu e +90 la o rotatie de 90 grade spre stanga, schimba semnul.
     */
    public static boolean IMU_TILTED = true;
    public static double IMU_PITCH_DEG = 45.0;

    private static RevHubOrientationOnRobot buildHubOrientation() {
        if (!IMU_TILTED) return new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB);

        OpenGLMatrix base = RevHubOrientationOnRobot.xyzOrientation(90, 180, 0).getRotationMatrix();
        OpenGLMatrix tilt = new Orientation(AxesReference.EXTRINSIC, AxesOrder.XYZ,
                AngleUnit.DEGREES, (float) IMU_PITCH_DEG, 0f, 0f, 0L).getRotationMatrix();
        return new RevHubOrientationOnRobot(Quaternion.fromMatrix(tilt.multiplied(base), 0L));
    }

    /** Porneste IMU-ul din Control Hub (numele "imu" din configuratie). Returneaza false daca lipseste. */
    public boolean initImu() {
        if (imu != null) return true;
        try {
            IMU candidate = hardwaremap.get(IMU.class, "imu");
            candidate.initialize(new IMU.Parameters(buildHubOrientation()));
            candidate.resetYaw();
            imu = candidate;
            return true;
        } catch (Exception e) {
            imu = null;
            return false;
        }
    }

    /** Directia robotului (grade, trigonometric pozitiv, -180..180). */
    public double getHeadingDeg() {
        return imu == null ? 0.0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Viteza de rotatie (grade/s, trigonometric pozitiv). */
    public double getYawRateDps() {
        return imu == null ? 0.0 : imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
    }

    /** Fixeaza directia pe care o tine heading lock-ul. */
    public void holdHeading(double headingDeg) {
        holdHeadingDeg = headingDeg;
        holdValid = true;
    }

    /** Comanda de rotire (unitatea lui "turn" fara scalarea cu speed) care duce robotul spre targetDeg. */
    public double headingTurnPower(double targetDeg) {
        double err = TurelaBioBuzz.wrap180(targetDeg - getHeadingDeg());
        double ccw = HEADING_KP * err - HEADING_KD * getYawRateDps();
        ccw = Range.clip(ccw, -HEADING_MAX_POWER, HEADING_MAX_POWER);
        return TURN_YAW_SIGN * ccw;
    }

    private double headingLockTurn(double turn) {
        if (Math.abs(turn) > HEADING_DEADBAND) {
            holdValid = false;
            return turn;
        }
        if (imu == null && !initImu()) return turn;
        if (!holdValid) {
            if (Math.abs(getYawRateDps()) > HEADING_CAPTURE_RATE) return 0.0; // lasa-l sa se opreasca
            holdHeading(getHeadingDeg());
        }
        return headingTurnPower(holdHeadingDeg) / speed;
    }

    /** kS + echilibru; pastreaza 0 = 0 si limiteaza la +/-1. */
    private static double shape(double p, double sideScale) {
        p *= sideScale;
        if (Math.abs(p) < 1e-3) return 0.0;
        double mag = Math.min(1.0, Math.abs(p));
        return Math.signum(p) * (DRIVE_KS + (1.0 - DRIVE_KS) * mag);
    }

    /** Puteri direct pe roti (dupa kS si echilibru); folosit si de AutoTuneDrive. */
    public void setWheelPowers(double lf, double lr, double rf, double rr) {
        if (velApplied) leaveVelocityMode();
        double left = 1.0 - DRIVE_BALANCE, right = 1.0 + DRIVE_BALANCE;
        leftFront.setPower(shape(lf, left));
        leftRear.setPower(shape(lr, left));
        rightFront.setPower(shape(rf, right));
        rightRear.setPower(shape(rr, right));
    }

    public void Drive(double forward, double strafe, double turn) {

        if (HEADING_LOCK) turn = headingLockTurn(turn);

        double denominator = Math.max(1,
                Math.abs(forward) + Math.abs(strafe) + Math.abs(turn)
        );

        double lf = (forward + strafe + turn) / denominator * speed;
        double lr = (forward - strafe + turn) / denominator * speed;
        double rf = (forward - strafe - turn) / denominator * speed;
        double rr = (forward + strafe - turn) / denominator * speed;

        if (velocityActive()) setWheelVelocities(lf, lr, rf, rr);
        else {
            if (velApplied) leaveVelocityMode();
            setWheelPowers(lf, lr, rf, rr);
        }
    }

    /** True only when the switch is on AND a tuned velocity calibration exists (otherwise stay on raw power). */
    public static boolean velocityActive() {
        return VELOCITY_MODE && DRIVE_MAX_TPS > 100
                && VEL_F_LF > 0 && VEL_F_LR > 0 && VEL_F_RF > 0 && VEL_F_RR > 0;
    }

    private DcMotorEx[] wheelsEx() {
        return new DcMotorEx[]{(DcMotorEx) leftFront, (DcMotorEx) leftRear, (DcMotorEx) rightFront, (DcMotorEx) rightRear};
    }

    /** Writes the tuned velocity PIDF to the four wheels (only when a value changed). */
    private void applyVelocityPidf() {
        if (appliedPFrac == VEL_P_FRAC && appliedIFrac == VEL_I_FRAC && appliedF0 == VEL_F_LF
                && appliedF1 == VEL_F_LR && appliedF2 == VEL_F_RF && appliedF3 == VEL_F_RR) return;
        double[] f = {VEL_F_LF, VEL_F_LR, VEL_F_RF, VEL_F_RR};
        DcMotorEx[] w = wheelsEx();
        for (int k = 0; k < 4; k++) {
            double p = VEL_P_FRAC * f[k];
            w[k].setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, VEL_I_FRAC * p, 0, f[k]));
        }
        appliedPFrac = VEL_P_FRAC; appliedIFrac = VEL_I_FRAC;
        appliedF0 = VEL_F_LF; appliedF1 = VEL_F_LR; appliedF2 = VEL_F_RF; appliedF3 = VEL_F_RR;
    }

    /** Wheel commands in -1..1 (same meaning as power) -> target speed through the hub velocity loop. */
    public void setWheelVelocities(double lf, double lr, double rf, double rr) {
        if (!velApplied) {
            for (DcMotorEx m : wheelsEx()) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            velApplied = true;
        }
        applyVelocityPidf();
        double[] cmd = {lf, lr, rf, rr};
        DcMotorEx[] w = wheelsEx();
        for (int k = 0; k < 4; k++) {
            double c = Range.clip(cmd[k], -1.0, 1.0);
            w[k].setVelocity(c * DRIVE_MAX_TPS);
        }
    }

    private void leaveVelocityMode() {
        for (DcMotorEx m : wheelsEx()) {
            m.setVelocity(0);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        velApplied = false;
    }

}
