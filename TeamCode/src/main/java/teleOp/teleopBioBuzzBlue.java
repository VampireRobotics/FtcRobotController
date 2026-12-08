package teleOp;

import static hardwareParts.ShooterPSV.ANGLE_ADJUST;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import hardwareParts.CalculateTargetRPM;
import hardwareParts.IntakeBiobuzz;
import hardwareParts.PolenDetector;
import hardwareParts.PolenSource;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSVBlue;
import hardwareParts.limelightBB;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;

@Config
@TeleOp(name = "teleopBioBuzzBlue")
public class teleopBioBuzzBlue extends LinearOpMode {

    public Sasiu sasiu;
    public IntakeBiobuzz intake;
    public ShooterPSVBlue shooter;
    public turelaodometrieNew turela;
    public CalculateTargetRPM calcRPM;

    private Limelight3A limelightPose;
    private boolean limelightPoseStarted = false;

    private Follower follower;
    private PedroLocalization localization;

    private boolean useDynamicPower = false;

    public static double INTAKE_COLLECT_RPM  = 4000;
    public static double TRANSFER_COLLECT_RPM = 3025;

    long burstStartMs = 0;
    long lastShotMs   = 0;
    static final long SHOT_PERIOD_MS      = 50;
    static final long FIRST_SHOT_DELAY_MS = 100;

    // ===== Fallback de urgenta: apasa trigger-ul de N ori repede, tine-l apasat la ultima =====
    public static int    EMERG_TAPS      = 2;    // cate apasari
    public static long   EMERG_WINDOW_MS = 700;  // in cat timp (de la prima la ultima)
    public static double EMERG_INTAKE_RPM    = 4500;
    public static double EMERG_TRANSFER_RPM  = 3245;
    public static double EMERG_OUTTAKE_RPM   = -4500;
    public static double EMERG_OUTTRANSF_RPM = -3025;

    private boolean rtPrev = false, ltPrev = false;
    private int  rtTaps = 0, ltTaps = 0;
    private long rtFirstTapMs = 0, ltFirstTapMs = 0;
    private boolean emergIntake = false, emergOuttake = false;

    private PolenSource llBB;
    public static boolean USE_NEURAL_DETECTOR = false;
    private PolenSearchDrive driveToPolen;

    @Override
    public void runOpMode() throws InterruptedException {

        sasiu   = new Sasiu(hardwareMap, telemetry);
        intake  = new IntakeBiobuzz(hardwareMap, telemetry);
        calcRPM = new CalculateTargetRPM();
        shooter = new ShooterPSVBlue(hardwareMap, telemetry, calcRPM);
        turela  = new turelaodometrieNew(hardwareMap);
        turela.setTelemetry(telemetry);

        try {
            limelightPose = hardwareMap.get(Limelight3A.class, "limelight");
            limelightPose.setPollRateHz(100);
            limelightPose.start();
            limelightPose.pipelineSwitch(0);
            limelightPoseStarted = true;
        } catch (Exception e) {
            limelightPose = null;
            limelightPoseStarted = false;
        }

        try {
            follower = Constants.create(hardwareMap);
            follower.setPose(FieldCoords.dinStangaJos(130, 26, 0));
            localization = new PedroLocalization(follower);
        } catch (Exception e) {
            follower = null;
            localization = null;
        }

        if (localization != null) localization.setTelemetry(telemetry);

        turela.setPoseProvider(new turelaodometrieNew.PoseProvider() {
            @Override public boolean isReady() {
                return localization != null && localization.getPose() != null;
            }
            @Override public double getHeadingRad() { return localization.getHeadingRad(); }
            @Override public double getX() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return p != null ? p.x() : 0.0;
            }
            @Override public double getY() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return p != null ? p.y() : 0.0;
            }
        });

        shooter.init();
        turela.init();

        // Manuta de blocaj pe pozitia BLOCAT la init
        intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);

        // --- Init loop: turela citeste pose-ul dar nu se misca (motorPermis = false) ---
        while (!isStarted() && !isStopRequested()) {
            // tinuta pe BLOCAT tot init-ul (si urmareste STOPPER_BLOCAT daca il schimbi din Dashboard)
            intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);
            if (localization != null) {
                localization.update();
                updateShooterFromPose();
            }
            turela.loop();
            shooter.read();
            shooter.update();
            shooter.write();
            telemetry.addLine("=== INIT LOOP (BLUE) ===");
            telemetry.update();
        }

        waitForStart();

        shooter.enableAutoAngle(false);
        shooter.autocircleAngle(false);
        shooter.off();
        shooter.setTargetRPM(0.0);
        turela.permiteMotor();
        turela.disableSearchOdometrie();
        useDynamicPower = false;

        // ===================== MAIN LOOP =====================
        while (opModeIsActive()) {

            // --- Localizare ---
            if (localization != null) localization.update();
            if (limelightPoseStarted && limelightPose != null && localization != null) {
                limelightPose.updateRobotOrientation(localization.getHeadingDeg());
            }

            // --- CROSS: porneste shooter + urmarire turela + dynamic power ---
            if (gamepad1.crossWasPressed()) {
                useDynamicPower = true;
                shooter.on();
                shooter.enableAutoAngle(true);
                shooter.autocircleAngle(false);
                turela.enableSearchOdometrie();
            }

            // --- SQUARE: opreste shooter + turela reset ---
            if (gamepad1.squareWasPressed()) {
                useDynamicPower = false;
                shooter.enableAutoAngle(false);
                shooter.autocircleAngle(false);
                shooter.off();
                turela.disableSearchOdometrie();
                turela.init();
            }

            // --- CIRCLE: reset pozitie ---
            if (gamepad1.circleWasPressed()) {
                Pose circlePose = FieldCoords.dinStangaJos(104, 60, Math.toRadians(180));
                if (localization != null) localization.resetPose(circlePose);
                else if (follower != null) follower.setPose(circlePose);
            }

            // --- DPAD: trim turela / emergency fix ---
            if (gamepad1.dpadLeftWasPressed())  turela.trimLeft();
            if (gamepad1.dpadRightWasPressed()) turela.trimRight();
            if (gamepad1.dpadUpWasPressed())    turela.resetTrim();
            if (gamepad1.dpadDownWasPressed())  turela.enableTurelaFixa();

            // --- Shooter + turela loop ---
            if (localization != null) updateShooterFromPose();
            turela.loop();
            shooter.read();
            shooter.update();
            shooter.write();

            // --- PolenSearchDrive toggle (right stick button) ---
            if (gamepad1.rightStickButtonWasPressed()) {
                if (driveToPolen != null && driveToPolen.isActiv()) {
                    driveToPolen.disable();
                    if (llBB != null) llBB.modBlueTag();
                } else {
                    try {
                        if (llBB == null) {
                            llBB = USE_NEURAL_DETECTOR
                                    ? new PolenDetector(hardwareMap, telemetry)
                                    : new limelightBB(hardwareMap, telemetry);
                            driveToPolen = new PolenSearchDrive(llBB);
                            driveToPolen.setPoseProvider(() -> localization != null
                                    ? FieldCoords.inStangaJos(localization.getPose()) : null);
                        }
                        driveToPolen.enable();
                    } catch (Exception e) {
                        llBB = null;
                        driveToPolen = null;
                    }
                }
            }
            boolean polenActiv = driveToPolen != null && driveToPolen.isActiv();
            if (polenActiv) driveToPolen.update();

            // --- Detectie amperaj transfer (4 bile = intake in reverse) ---
            boolean transferFull = intake.updateTransferDetector(intake.targetTransferRPM > 0);

            // --- Control intake + transfer ---
            if (gamepad1.right_bumper) {
                // shooting — intake.shoot() a setat deja motoarele, nu suprascriem
            } else if (gamepad1.left_trigger > 0.1) {
                // outtake / desfundare — are prioritate si cand transferul e plin
                intake.setIntakeRPM(-3000);
                intake.setTransferRPM(-1650);
            } else if (transferFull) {
                // 4 bile detectate: intake in reverse (setat deja de updateTransferDetector)
                // transferul ramane la viteza curenta ca bile sa avanseze spre shooter
            } else if (gamepad1.right_trigger > 0.1) {
                intake.setIntakeRPM(4500);
                intake.setTransferRPM(3245);
            } else if (polenActiv && driveToPolen.vreaIntake()) {
                intake.setIntakeRPM(PolenSearchDrive.INTAKE_RPM);
                intake.setTransferRPM(TRANSFER_COLLECT_RPM);
            } else {
                intake.stop();
                intake.stopTransfer();
            }

            if (gamepad1.rightBumperWasPressed()) {
                intake.shoot();
                shooter.beginShootingBurst();
                burstStartMs = System.currentTimeMillis();
                lastShotMs   = burstStartMs;
            }

            if (gamepad1.right_bumper) {
                long now = System.currentTimeMillis();
                if ((now - burstStartMs) >= FIRST_SHOT_DELAY_MS
                        && (now - lastShotMs) >= SHOT_PERIOD_MS
                        && shooter.ready()) {
                    shooter.registerShotInBurst();
                    lastShotMs = now;
                }
            }

            if (gamepad1.rightBumperWasReleased()) {
                intake.afterShoot();
                intake.rearmTransferDetector();
                shooter.endShootingBurst();
            }

            if (gamepad1.leftBumperWasPressed()) {
                intake.toggleFlower();
            }

            // --- FALLBACK DE URGENTA: suprascrie TOT ce s-a setat mai sus pe intake/transfer ---
            updateEmergencyTaps();
            if (emergOuttake) {
                intake.setIntakeRPM(EMERG_OUTTAKE_RPM);
                intake.setTransferRPM(EMERG_OUTTRANSF_RPM);
            } else if (emergIntake) {
                intake.setIntakeRPM(EMERG_INTAKE_RPM);
                intake.setTransferRPM(EMERG_TRANSFER_RPM);
            }

            boolean stickMiscat = Math.abs(gamepad1.left_stick_x) > 0.1
                    || Math.abs(gamepad1.left_stick_y) > 0.1
                    || Math.abs(gamepad1.right_stick_x) > 0.1;

            if (polenActiv && driveToPolen.areComanda() && !stickMiscat) {
                sasiu.Drive(driveToPolen.getForward(), driveToPolen.getStrafe(), driveToPolen.getTurn());
            } else {
                sasiu.Drive(-gamepad1.left_stick_y, +gamepad1.left_stick_x, +gamepad1.right_stick_x);
            }

            // --- Telemetrie ---
            telemetry.addLine("=== TELEOP BLUE ===");
            telemetry.addData("Shooter ON / dynPower", shooter.on + " / " + useDynamicPower);
            telemetry.addData("ANGLE_ADJUST", ANGLE_ADJUST);
            telemetry.addData("TargetRPM (raw / filt)", "%.0f / %.0f", calcRPM.getRPMRaw(), calcRPM.getRPM());
            telemetry.addData("Dist (in)", "%.2f", calcRPM.getDistance());
            telemetry.addData("In fata cosului / dist OK", calcRPM.isInFataCosului() + " / " + calcRPM.isDistantaPosibila());
            if (emergIntake || emergOuttake) {
                telemetry.addLine("!!! OVERRIDE URGENTA: " + (emergOuttake ? "OUTTAKE" : "INTAKE") + " !!!");
            }
            telemetry.addData("Transfer A filtrat", "%.2f (plin: %b)", intake.getTransferFilteredAmps(), transferFull);
            telemetry.addData("Turela rel / eroare (deg)", "%.1f / %.1f", turela.currentRelDeg, turela.turretErrorDeg);
            telemetry.addData("Turela trim (deg)", "%.1f", turela.getManualTrim());
            telemetry.addData("Turela tracking / fix", turela.turelaStart + " / " + turela.isTurelaFixaActive());
            if (localization != null && localization.getPose() != null) {
                Pose p = localization.getPose();
                telemetry.addData("Pozitie X / Y", "%.1f / %.1f", p.x(), p.y());
                telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(p.heading()));
            } else {
                telemetry.addLine("LOCALIZARE LIPSA");
            }
            telemetry.addData("PolenSearchDrive", polenActiv);
            if (polenActiv) {
                telemetry.addData("Polen vizibil / comanda", driveToPolen.bilaVizibila() + " / " + driveToPolen.areComanda());
                telemetry.addData("Polen fwd/str/turn", "%.2f / %.2f / %.2f",
                        driveToPolen.getForward(), driveToPolen.getStrafe(), driveToPolen.getTurn());
                llBB.telemetrie();
            }
            telemetry.addData("LL pose started", limelightPoseStarted);
            telemetry.update();
        }
    }

    /**
     * Numara apasarile rapide pe trigger-e. La a EMERG_TAPS-a apasare in EMERG_WINDOW_MS
     * intra in override cat timp tii trigger-ul apasat; cand il lasi, override-ul se opreste.
     */
    private void updateEmergencyTaps() {
        long now = System.currentTimeMillis();

        boolean rt = gamepad1.right_trigger > 0.1;
        if (rt && !rtPrev) {
            if (rtTaps == 0 || now - rtFirstTapMs > EMERG_WINDOW_MS) {
                rtTaps = 1;
                rtFirstTapMs = now;
            } else {
                rtTaps++;
            }
            if (rtTaps >= EMERG_TAPS) emergIntake = true;
        }
        if (!rt) emergIntake = false;
        if (emergIntake) rtTaps = 0;
        rtPrev = rt;

        boolean lt = gamepad1.left_trigger > 0.1;
        if (lt && !ltPrev) {
            if (ltTaps == 0 || now - ltFirstTapMs > EMERG_WINDOW_MS) {
                ltTaps = 1;
                ltFirstTapMs = now;
            } else {
                ltTaps++;
            }
            if (ltTaps >= EMERG_TAPS) emergOuttake = true;
        }
        if (!lt) emergOuttake = false;
        if (emergOuttake) ltTaps = 0;
        ltPrev = lt;
    }

    private void updateShooterFromPose() {
        if (localization == null) return;
        Pose p = localization.getPose();
        if (p == null) return;
        shooter.updateFromPose(p.x(), p.y(), localization.getHeadingDeg(), useDynamicPower);
        turela.setTarget(calcRPM.getTargetX(), calcRPM.getTargetY());
    }
}
