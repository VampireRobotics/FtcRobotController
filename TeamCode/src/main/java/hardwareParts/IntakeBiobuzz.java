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
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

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
    public Servo servoFlower;
    public SenzorCuloare senzorCuloare;
    public RGB_indicator RGB_indicator;
    public TouchSensor Touch;
    public static final double FLOWER_DOWN = 0.0;
    public static final double FLOWER_UP   = 0.35;

    private boolean flowerIsDown = false;

    public static final double TICKS_PER_REV = 28;
    public static final double GEAR_RATIO = 1;
    /** PIDF de viteza pentru intake (RUN_USING_ENCODER). Toate 0 = ramane PIDF-ul implicit al SDK. Setat de AutoTuneIntake. */
    public static PIDFCoefficients intakePID = new PIDFCoefficients(0, 0, 0, 0);
    /** PIDF de viteza pentru transfer (RUN_USING_ENCODER). Toate 0 = ramane PIDF-ul implicit al SDK. Setat de AutoTuneTransfer. */
    public static PIDFCoefficients transferPID = new PIDFCoefficients(0, 0, 0, 0);

    // ===== Detectie "robot plin" din curentul motorului de transfer =====
    public static double TRANSFER_FULL_AMPS = 4.0;
    public static long TRANSFER_HOLD_MS = 250;
    public static long TRANSFER_INRUSH_MS = 350;
    public static double TRANSFER_HYST_AMPS = 0.5;
    public static double TRANSFER_EMA_ALPHA = 0.35;
    public static double TRANSFER_FULL_REVERSE_RPM = 1000;
    private final IntakeCurrentDetector transferDetector = new IntakeCurrentDetector();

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
        servoFlower = hardwaremap.get(Servo.class, "servoFlower");
        Touch = hardwaremap.get(TouchSensor.class, "senzorTouch");
        senzorCuloare = new SenzorCuloare(hardwaremap, telemetry);
        RGB_indicator = new RGB_indicator(hardwaremap);

        motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        motorTransfer.setDirection(DcMotorSimple.Direction.REVERSE);

        motorIntake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorTransfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        GainStore.applyIntake();
        applyIntakePIDF();
        GainStore.applyTransfer();
        applyTransferPIDF();

        servoFlower.setPosition(FLOWER_UP);
        flowerIsDown = false;

        telemetry.update();
    }

    public void flowerDown() {
        servoFlower.setPosition(FLOWER_DOWN);
        flowerIsDown = true;
    }

    public void flowerUp() {
        servoFlower.setPosition(FLOWER_UP);
        flowerIsDown = false;
    }

    public void toggleFlower() {
        if (flowerIsDown) flowerUp();
        else flowerDown();
    }

    public void setIntakeRPM(double rpmOut) {
        targetIntakeRPM = rpmOut;
        double ticksPerSec = (rpmOut / GEAR_RATIO / 60.0) * TICKS_PER_REV;
        motorIntake.setVelocity(ticksPerSec);
    }

    public void applyIntakePIDF() {
        PIDFCoefficients c = intakePID;
        if (c.p == 0 && c.i == 0 && c.d == 0 && c.f == 0) return;
        motorIntake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(c.p, c.i, c.d, c.f));
    }

    public void applyTransferPIDF() {
        PIDFCoefficients c = transferPID;
        if (c.p == 0 && c.i == 0 && c.d == 0 && c.f == 0) return;
        motorTransfer.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(c.p, c.i, c.d, c.f));
    }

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
        motorIntake.setVelocity(0);
    }

    public void stopTransfer() {
        targetTransferRPM = 0;
        motorTransfer.setVelocity(0);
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
        //intake_reverse(1000);
        //stopper.setPosition(0);
        pinionLeft.setPosition(0.35);
        pinionRight.setPosition(0.35);
    }

    public void afterShoot() {
        setIntakeRPM(0);
        setTransferRPM(0);
        stopper.setPosition(0.17);
        pinionLeft.setPosition(0);
        pinionRight.setPosition(0);
    }

    /**
     * Citeste curentul motorului de transfer si actualizeaza detectorul.
     * Cand transferul detecteaza 4 bile (curent ridicat constant), porneste intake-ul in reverse.
     * Apeleaza in fiecare loop cat timp transferul merge inainte.
     *
     * @param transferActive true cat timp transferul merge in directie pozitiva
     * @return true cand s-au detectat 4 bile (ramane true pana la rearmTransferDetector())
     */
    public boolean updateTransferDetector(boolean transferActive) {
        transferDetector.fullAmps = TRANSFER_FULL_AMPS;
        transferDetector.holdMs = TRANSFER_HOLD_MS;
        transferDetector.inrushMs = TRANSFER_INRUSH_MS;
        transferDetector.hystAmps = TRANSFER_HYST_AMPS;
        transferDetector.emaAlpha = TRANSFER_EMA_ALPHA;

        double amps = motorTransfer.getCurrent(CurrentUnit.AMPS);
        transferDetector.update(amps, System.currentTimeMillis(), transferActive);

        if (transferDetector.isFull()) {
            intake_reverse(TRANSFER_FULL_REVERSE_RPM);
            RGB_indicator.light_red();
        }
        return transferDetector.isFull();
    }

    public double getTransferFilteredAmps() {
        return transferDetector.getFiltered();
    }

    public void rearmTransferDetector() {
        transferDetector.rearm();
        RGB_indicator.light_off();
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
            return; 
        }

        SenzorCuloare.CuloareArtefact detectedColor = senzorCuloare.detecteazaCuloare();
        boolean hasBall = (detectedColor != SenzorCuloare.CuloareArtefact.NONE);

        if (hasBall && !lastHadBall) {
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

        lastHadBall = hasBall;
    }

}