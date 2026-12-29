package hardwareParts;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import autotune.GainStore;

@Config
@Configurable
public class  IntakeBiobuzz {

    public DcMotorEx motorIntake;
    public DcMotorEx motorTransfer;
    public Telemetry telemetry;
    public Servo pinionLeft;
    public Servo pinionRight;
    public Servo stopper;
    public Servo servoll;
    /** true = Limelight inclinat spre AprilTag-urile HIVE-ului (Ll_apriltag), false = spre bile (LL_bile). */
    private boolean llPeTaguri = true;

    /** Muta servo-ul Limelight-ului intre cele doua pozitii: AprilTag <-> bile. */
    public void toggleLimelightServo() {
        llPeTaguri = !llPeTaguri;
        servoll.setPosition(llPeTaguri ? Ll_apriltag : LL_bile);
    }

    /** true = pozitia AprilTag (Ll_apriltag), false = pozitia bile (LL_bile). */
    public void setLimelightServo(boolean peTaguri) {
        llPeTaguri = peTaguri;
        servoll.setPosition(llPeTaguri ? Ll_apriltag : LL_bile);
    }

    public boolean isLimelightPeTaguri() { return llPeTaguri; }
    public Servo servoFlower;
    /** false = servoul de floare NU primeste nicio comanda (nici in init, nici in teleop). Pune true doar cand ansamblul e montat corect. */
    public static boolean FLOWER_ENABLED = true;
    public static final double FLOWER_DOWN = 0.38;
    public static final double FLOWER_UP   = 0.8;
    public static double STOPPER_BLOCAT  = 0.15; //0,175
    public static double STOPPER_DESCHIS = 0.011;
    public static double Ll_apriltag = 0.82;
    public static double LL_bile = 0.15;

    private boolean flowerIsDown = false;

    public static final double TICKS_PER_REV = 28;
    public static final double GEAR_RATIO_Transfer = 0.55; // aceeasi reductie ca intake-ul; RPM-urile de transfer sunt acum la iesire
    public static final double GEAR_RATIO_Intake = 0.96;

    /** PIDF de viteza pentru intake (RUN_USING_ENCODER). Toate 0 = ramane PIDF-ul implicit al SDK. Setat de AutoTuneIntake. */
    public static PIDFCoefficients intakePID = new PIDFCoefficients(28.1990, 2.81990, 0.0, 20.7842); // vechi: 26.5686, 2.65686, 0.0, 13.1203
    /** PIDF de viteza pentru transfer (RUN_USING_ENCODER). Toate 0 = ramane PIDF-ul implicit al SDK. Setat de AutoTuneTransfer. */
    public static PIDFCoefficients transferPID = new PIDFCoefficients(3.93583, 1.18075, 0.0, 14.6859); // vechi: 3.74469, 0.752682, 0.0, 13.9727

    // ===== Detectie "transfer plin" (4 bile ~7.25A) din curentul motorului de transfer =====
    public static double TRANSFER_FULL_AMPS = 8.5;
    public static long TRANSFER_HOLD_MS = 250;
    public static long TRANSFER_INRUSH_MS = 350;
    public static double TRANSFER_HYST_AMPS = 0.5;
    public static double TRANSFER_EMA_ALPHA = 0.35;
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
        servoll = hardwaremap.get(Servo.class, "servoll");

        motorIntake.setDirection(DcMotorSimple.Direction.FORWARD);
        motorTransfer.setDirection(DcMotorSimple.Direction.REVERSE);

        motorIntake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorTransfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        GainStore.applyIntake();
        applyIntakePIDF();
        GainStore.applyTransfer();
        applyTransferPIDF();

        if (FLOWER_ENABLED) servoFlower.setPosition(FLOWER_DOWN);
        servoll.setPosition(Ll_apriltag);
        llPeTaguri = true;
        flowerIsDown = false;

        stopper.setPosition(STOPPER_BLOCAT);
        pinionLeft.setPosition(0);
        pinionRight.setPosition(0);

        telemetry.update();
    }

    public void flowerDown() {
        if (!FLOWER_ENABLED) return;
        servoFlower.setPosition(FLOWER_DOWN);
        flowerIsDown = true;
    }

    public void flowerUp() {
        if (!FLOWER_ENABLED) return;
        servoFlower.setPosition(FLOWER_UP);
        flowerIsDown = false;
    }

    public void toggleFlower() {
        if (flowerIsDown) flowerUp();
        else flowerDown();
    }

    public void setIntakeRPM(double rpmOut) {
        targetIntakeRPM = rpmOut;
        double ticksPerSec = (rpmOut / GEAR_RATIO_Intake / 60.0) * TICKS_PER_REV;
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
        double ticksPerSec = (rpmOut / GEAR_RATIO_Transfer / 60.0) * TICKS_PER_REV;
        motorTransfer.setVelocity(ticksPerSec);
    }

    public double getTransferRPM() {
        return motorTransfer.getVelocity() / TICKS_PER_REV * 60.0 * GEAR_RATIO_Transfer;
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
        setTransferRPM(1625);//6000//2200//1900
        setIntakeRPM(800);//6000//825
        stopper.setPosition(STOPPER_DESCHIS);
        pinionLeft.setPosition(0.35);
        pinionRight.setPosition(0.35);
    }

    public void afterShoot() {
        setIntakeRPM(0);
        setTransferRPM(0);
        stopper.setPosition(STOPPER_BLOCAT);
        pinionLeft.setPosition(0);
        pinionRight.setPosition(0);
    }

    /**
     * Citeste curentul motorului de transfer si actualizeaza detectorul.
     * Detecteaza 4 bile (~8.5A) din curentul transferului (fara reverse).
     *
     * @param transferActive true cat timp transferul merge in directie pozitiva
     * @return true cand s-au detectat 4 bile (ramane true pana la rearmTransferDetector())
     */
    public boolean updateTransferDetector(boolean transferActive) {
        transferDetector.fullAmps = TRANSFER_FULL_AMPS;
        transferDetector.holdMs   = TRANSFER_HOLD_MS;
        transferDetector.inrushMs = TRANSFER_INRUSH_MS;
        transferDetector.hystAmps = TRANSFER_HYST_AMPS;
        transferDetector.emaAlpha = TRANSFER_EMA_ALPHA;

        transferDetector.update(motorTransfer.getCurrent(CurrentUnit.AMPS), System.currentTimeMillis(), transferActive);

        return transferDetector.isFull();
    }

    public double getTransferFilteredAmps() {
        return transferDetector.getFiltered();
    }

    public void rearmTransferDetector() {
        transferDetector.rearm();
    }

}