package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import autotune.GainStore;

@Config
public class Sasiu {

    // ===== Calibrare (setate de AutoTuneDrive; valorile implicite = comportamentul vechi) =====
    /** Putere minima ca roata sa porneasca (se adauga peste orice comanda nenula). */
    public static double DRIVE_KS = 0.0;
    /** Echilibru stanga/dreapta: stanga *= (1 - B), dreapta *= (1 + B), ca robotul sa mearga drept. */
    public static double DRIVE_BALANCE = 0.0;

    /** Heading lock: cand stick-ul de rotire e lasat, robotul tine directia (IMU din Control Hub). */
    public static boolean HEADING_LOCK = false;
    public static double HEADING_KP = 0.0;   // putere per grad
    public static double HEADING_KD = 0.0;   // putere per grad/s
    /** Semnul vitezei de yaw cand turn > 0 (masurat de AutoTuneDrive). */
    public static double TURN_YAW_SIGN = -1.0;
    public static double HEADING_DEADBAND = 0.05;
    public static double HEADING_MAX_POWER = 0.6;
    /** Directia retinuta se ia abia dupa ce robotul aproape s-a oprit din rotit (grade/s). */
    public static double HEADING_CAPTURE_RATE = 30.0;

    /** Montarea Control Hub-ului pe robot (pentru IMU). */
    public static RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
    public static RevHubOrientationOnRobot.UsbFacingDirection IMU_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;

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


        leftRear.setDirection(DcMotor.Direction.REVERSE);
        leftFront.setDirection(DcMotor.Direction.REVERSE);

        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        GainStore.applyDrive(); // calibrarea salvata de AutoTuneDrive (daca exista)

       /*pinionLeft = hardwaremap.get(Servo.class, "pinionLeft");
       pinionRight = hardwaremap.get(Servo.class, "pinionRight");*/
    }

    public double getSpeed() {
        return speed;
    }

    // ===== IMU =====
    /** Porneste IMU-ul din Control Hub (numele "imu" din configuratie). Returneaza false daca lipseste. */
    public boolean initImu() {
        if (imu != null) return true;
        try {
            IMU candidate = hardwaremap.get(IMU.class, "imu");
            candidate.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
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
        double err = turelaodometrieNew.wrap180(targetDeg - getHeadingDeg());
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

        setWheelPowers(lf, lr, rf, rr);
    }

}
