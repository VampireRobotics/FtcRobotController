package hardwareParts;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import autotune.GainStore;
import senzori.RGB_indicator;
import senzori.SenzorCuloare;

@Config
public class  IntakeBiobuzz {

    private boolean lastHadBall = false;

    private final ElapsedTime ballTimer = new ElapsedTime();
    public static double MIN_BALL_INTERVAL = 0.1;

    private boolean waitingForClear = false;

    public int intakenBallsCount = 0;
    private boolean isAutoShooting = false;
    private final ElapsedTime shootTimer = new ElapsedTime();
    public static double AUTO_SHOOT_DURATION = 1.5; // Duration of the automatic shooting sequence

    // in loc de sleep(100) la FULL
    private final ElapsedTime fullBlinkTimer = new ElapsedTime();
    private boolean fullBlinkDone = false;
    public DcMotorEx motorIntake;
    public DcMotorEx motorTransfer;
    public Telemetry telemetry;
    public Servo pinionLeft;
    public Servo pinionRight;
    public Servo stopper;
    public Servo servoll;
    public SenzorCuloare senzorCuloare;
    public RGB_indicator RGB_indicator;
    public TouchSensor Touch;

    public static final double TICKS_PER_REV = 28;
    public static final double GEAR_RATIO = 1;
    /** PIDF de viteza pentru transfer (RUN_USING_ENCODER). Toate 0 = ramane PIDF-ul implicit al SDK. Setat de AutoTuneTransfer. */
    public static PIDFCoefficients transferPID = new PIDFCoefficients(0, 0, 0, 0);

    FtcDashboard dashboard;
    Telemetry dashboardTelemetry;

    public double targetIntakeRPM = 0.0;
    public double targetTransferRPM = 0.0;

    public IntakeBiobuzz(HardwareMap hardwaremap, Telemetry telemetry) {
        this.telemetry = telemetry;

        motorIntake = hardwaremap.get(DcMotorEx.class, "motorIntake");
        motorTransfer = hardwaremap.get(DcMotorEx.class, "motorTransfer");
        pinionLeft = hardwaremap.get(Servo.class, "pinionLeft");
        pinionRight = hardwaremap.get(Servo.class, "pinionRight");
        stopper = hardwaremap.get(Servo.class, "stopper");
        Touch = hardwaremap.get(TouchSensor.class, "senzorTouch");
        senzorCuloare = new SenzorCuloare(hardwaremap, telemetry);
        RGB_indicator = new RGB_indicator(hardwaremap);

        motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        motorTransfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // transferul merge in viteza (ticks/s) cu PIDF-ul de pe hub
        motorTransfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        GainStore.applyTransfer();
        applyTransferPIDF();
     telemetry.update();
    }

    public void setIntakeRPM(double rpmOut) {
        targetIntakeRPM = rpmOut;
        double rpmMotor = rpmOut / GEAR_RATIO;
        double ticksPerSec = (rpmMotor / 60.0) * TICKS_PER_REV;
        motorIntake.setPower(1);
        motorIntake.setVelocity(ticksPerSec);
    }

    /** Trimite transferPID pe hub (doar daca a fost setat; altfel ramane cel implicit). */
    public void applyTransferPIDF() {
        PIDFCoefficients c = transferPID;
        if (c.p == 0 && c.i == 0 && c.d == 0 && c.f == 0) return;
        motorTransfer.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(c.p, c.i, c.d, c.f));
    }

    /** Viteza reala a transferului (RPM la arborele motorului, 28 ticks/rot), cu PIDF de viteza. */
    public void setTransferRPM(double rpmOut) {
        targetTransferRPM = rpmOut;
        double ticksPerSec = (rpmOut / GEAR_RATIO / 60.0) * TICKS_PER_REV;
        motorTransfer.setVelocity(ticksPerSec);
    }

    public double getTransferRPM() {
        return motorTransfer.getVelocity() / TICKS_PER_REV * 60.0 * GEAR_RATIO;
    }

    public void stop() {
        targetIntakeRPM = 0;
        motorIntake.setPower(0);
    }

    public void stopTransfer() {
        targetTransferRPM = 0;
        motorTransfer.setPower(0);
    }

    public void intake_reverse(double rpm) {
        setIntakeRPM(-Math.abs(rpm));
    }

    public void update() {
        double intakeTicks = (targetIntakeRPM / 60.0) * TICKS_PER_REV;
        double transferTicks = (targetTransferRPM / 60.0) * TICKS_PER_REV;
        motorIntake.setVelocity(intakeTicks);
        motorTransfer.setVelocity(transferTicks);
    }

    public void intakeupdate() {
        motorIntake.setPower(1);
    }

    public void intakeupdateReverse() {
        motorIntake.setPower(-1);
    }

    public void shoot() {
        setTransferRPM(6000);
        intake_reverse(1000);
        stopper.setPosition(0);
        pinionLeft.setPosition(1);
        pinionRight.setPosition(1);
    }

    public void afterShoot() {
        setIntakeRPM(0);
        setTransferRPM(0);
        stopper.setPosition(0.25);
        pinionLeft.setPosition(0);
        pinionRight.setPosition(0);
    }

    /**
     * Call this repeatedly in the main TeleOp loop (while opModeIsActive).
     * It counts incoming balls using the color sensor, triggers shoot() automatically 
     * upon reaching 4 balls, and calls afterShoot() after AUTO_SHOOT_DURATION seconds.
     */
    public void manageIntakeAndShooting() {
        if (isAutoShooting) {
            if (shootTimer.seconds() >= AUTO_SHOOT_DURATION) {
                isAutoShooting = false;
                intakenBallsCount = 0;
                afterShoot();
            }
            // While shooting, ignore any incoming balls
            return; 
        }

        SenzorCuloare.CuloareArtefact detectedColor = senzorCuloare.detecteazaCuloare();
        boolean hasBall = (detectedColor != SenzorCuloare.CuloareArtefact.NONE);

        // Detect "rising edge" (the moment a ball newly enters the sensor)
        if (hasBall && !lastHadBall) {
            // Debounce check to prevent double-counting a single ball
            if (ballTimer.seconds() > MIN_BALL_INTERVAL) {
                intakenBallsCount++;
                ballTimer.reset();

                if (intakenBallsCount >= 4) {
                    isAutoShooting = true;
                    shootTimer.reset();
                    shoot();
                }
            }
        }
        
        // Update previous state for the next check
        lastHadBall = hasBall;
    }

}