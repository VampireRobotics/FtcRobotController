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
import hardwareParts.ShooterPSVRed;
import hardwareParts.limelightBB;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import senzori.Rgb_indicator;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;

@Config
@TeleOp(name = "teleopBioBuzzRed")
public class teleopBioBuzzRed extends LinearOpMode {

    public Sasiu sasiu;
    public IntakeBiobuzz intake;
    public ShooterPSVRed shooter;
    public Rgb_indicator rgb;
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
    private String polenEroare = "";

    @Override
    public void runOpMode() throws InterruptedException {

        sasiu   = new Sasiu(hardwareMap, telemetry);
        intake  = new IntakeBiobuzz(hardwareMap, telemetry);
        rgb     = new Rgb_indicator(hardwareMap);
        rgb.light_off();
        // fara valori custom: RPM doar din tabel, tinta doar din manual (FieldCoords)
        CalculateTargetRPM.RPM_MANUAL = 0.0;
        CalculateTargetRPM.RPM_OFFSET = 0.0;
        calcRPM = new CalculateTargetRPM();
        shooter = new ShooterPSVRed(hardwareMap, telemetry, calcRPM);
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
            follower.setPose(FieldCoords.dinStangaJos(13, 110, 0));
            localization = new PedroLocalization(follower);
        } catch (Exception e) {
            follower = null;
            localization = null;
            telemetry.addLine("!! Follower/localization init FAILED: " + e);
            telemetry.update();
        }

        if (localization != null) localization.setTelemetry(telemetry);

        turela.setPoseProvider(new turelaodometrieNew.PoseProvider() {
            @Override public boolean isReady() {
                return localization != null && localization.getPose() != null;
            }
            @Override public double getHeadingRad() { return localization.getHeadingRad(); }
            @Override public double getX() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return p != null ? FieldCoords.clampX(p.x()) : 0.0;
            }
            @Override public double getY() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return p != null ? FieldCoords.clampY(p.y()) : 0.0;
            }
        });

        shooter.init();
        turela.init();
        // Daca saveHomeHere() a fost chemat vreodata, turela se va intoarce la fata robotului in INIT.
        // Daca nu a fost calibrata inca, apasa TRIANGLE cu turela dreapta in fata pentru calibrare.
        turela.permiteMotorInit();
        turela.enableTurelaHome(); // merge activ la 0° in INIT (fata robot)

        // Manuta de blocaj pe pozitia BLOCAT la init
        intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);

        // --- Init loop: turela merge la 0 grade (fata robot) daca e calibrata ---
        while (!isStarted() && !isStopRequested()) {
            // tinuta pe BLOCAT tot init-ul (si urmareste STOPPER_BLOCAT daca il schimbi din Dashboard)
            intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);
            if (localization != null) {
                localization.update();
                updateShooterFromPose();
            }

            // --- TRIANGLE in INIT: calibreaza "fata robotului" ---
            if (gamepad1.triangleWasPressed()) {
                turela.saveHomeHere();
                telemetry.addLine(">> HOME SALVAT! Turela calibrata.");
            }

            turela.loop();
            shooter.read();
            shooter.update();
            shooter.write();
            telemetry.addLine("=== INIT LOOP (RED) ===");
            telemetry.addData("Turela home calibrat", !Double.isNaN(hardwareParts.turelaodometrieNew.ENCODER_HOME_DEG));
            if (Double.isNaN(hardwareParts.turelaodometrieNew.ENCODER_HOME_DEG)) {
                telemetry.addLine("!! Pozitioneaza turela DREPT INAINTE si apasa TRIANGLE !!");
            } else {
                telemetry.addData("Turela rel (merge la 0)", "%.1f deg", turela.currentRelDeg);
            }
            telemetry.update();
        }

        waitForStart();
        turela.disableSearchOdometrie();
        turela.enableTurelaHome(); // tine 0° (fata robot) pana apesi CROSS

        shooter.enableAutoAngle(false);
        shooter.autocircleAngle(false);
        shooter.off();
        shooter.setTargetRPM(0.0);
        turela.permiteMotor();
        useDynamicPower = false;

        // ===================== MAIN LOOP =====================
        while (opModeIsActive()) {

            // --- Localizare ---
            if (localization != null) localization.update();
            if (limelightPoseStarted && limelightPose != null && localization != null) {
                limelightPose.updateRobotOrientation(localization.getHeadingDeg());
            }

            // --- CROSS: porneste shooter ---
            if (gamepad1.crossWasPressed()) {
                shooter.registerShotInBurst();
                useDynamicPower = true;
                turela.disableTurelaFixa();
                turela.enableSearchOdometrie(); // turela urmareste cosul
                shooter.on();
                shooter.enableAutoAngle(true);
                shooter.autocircleAngle(false);
            }

            // --- SQUARE: opreste shooter + RESET turela (revine la 0°, fata robot) ---
            if (gamepad1.squareWasPressed()) {
                turela.disableSearchOdometrie();
                turela.init();
                turela.enableTurelaHome(); // dupa reset tine turela la 0° (fara fixa, controlul e oprit)
                useDynamicPower = false;
                shooter.enableAutoAngle(false);
                shooter.autocircleAngle(false);
                shooter.off();
            }

            // --- CIRCLE: reset pozitie localizare ---
            if (gamepad1.circleWasPressed()) {
                Pose circlePose = FieldCoords.dinStangaJos(40, 60, 0);
                if (localization != null) {
                    localization.resetPose(circlePose);
                } else if (follower != null) {
                    follower.setPose(circlePose);
                }
                // turela inapoi la 0 (fata robot); tracking-ul porneste din nou doar cu CROSS
                turela.disableSearchOdometrie();
                turela.enableTurelaHome();
            }

            // --- DPAD: trim turela stanga/dreapta, up = reset trim, down = turela fixa ---
            if (gamepad1.dpadLeftWasPressed())  turela.trimLeft();
            if (gamepad1.dpadRightWasPressed()) turela.trimRight();
            if (gamepad1.dpadUpWasPressed())    turela.resetTrim();
            // --- DPAD DOWN: turela FIXA la 0° (urgenta) ---
            if (gamepad1.dpadDownWasPressed())  turela.enableTurelaHome();

            // --- Shooter + turela loop ---
            if (localization != null) updateShooterFromPose();
            turela.loop();
            shooter.read();
            shooter.update();
            shooter.write();

            // --- L3 (apasare stick stang): servo Limelight AprilTag <-> bile ---
            if (gamepad1.leftStickButtonWasPressed()) intake.toggleLimelightServo();

            // --- R3 (apasare stick drept): DETECTIE BILE (PolenSearchDrive) pornit / oprit ---
            // pornit: servo Limelight pe bile + pipeline bile; oprit: servo pe AprilTag + pipeline tag-uri
            if (gamepad1.rightStickButtonWasPressed()) {
                if (driveToPolen != null && driveToPolen.isActiv()) {
                    driveToPolen.disable();
                    intake.setLimelightServo(true);
                    if (llBB != null) llBB.modRedTag();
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
                        intake.setLimelightServo(false);
                        driveToPolen.enable();
                        polenEroare = "";
                    } catch (Exception e) {
                        llBB = null;
                        driveToPolen = null;
                        intake.setLimelightServo(true);
                        polenEroare = e.toString();
                    }
                }
            }
            boolean polenActiv = driveToPolen != null && driveToPolen.isActiv();
            if (polenActiv) driveToPolen.update();

            // --- Detectie amperaj transfer (4 bile) ---
            boolean transferFull = intake.updateTransferDetector(intake.targetTransferRPM > 0);
            if (transferFull) rgb.light_purple(); else rgb.light_off();

            // --- Control intake + transfer ---
            if (gamepad1.right_bumper) {
                // shooting — intake.shoot() a setat deja motoarele, nu suprascriem
            } else if (gamepad1.left_trigger > 0.1) {
                // outtake / desfundare — are prioritate
                intake.setIntakeRPM(-4000);
                intake.setTransferRPM(-4000);
                intake.rearmTransferDetector(); // bilele au iesit: elibereaza starea "plin"
            } else if (transferFull) {
                // 4 bile detectate: oprim intake
                intake.stop();
            } else if (gamepad1.right_trigger > 0.1) {
                intake.setIntakeRPM(3500);
                intake.setTransferRPM(4500);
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
            if (gamepad1.right_bumper) {
                // shooting has priority: don't let the emergency override slow the burst
            } else if (emergOuttake) {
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
            telemetry.addLine("=== TELEOP RED ===");
            telemetry.addData("Shooter ON / dynPower", shooter.on + " / " + useDynamicPower);
            telemetry.addData("ANGLE_ADJUST", ANGLE_ADJUST);
            telemetry.addData("TargetRPM (raw / filt)", "%.0f / %.0f", calcRPM.getRPMRaw(), calcRPM.getRPM());
            telemetry.addData("PSV TARGET / roata RPM / raw", "%.0f / %.0f / %.0f", shooter.TARGET, shooter.wheelVelocityRPM, shooter.rawVelocityRPM);
            telemetry.addData("PSV POWER / baterie V", "%.2f / %.1f", shooter.POWER, shooter.batteryVoltage);
            telemetry.addData("Dist 3D flywheel (in)", "%.2f", calcRPM.getDistance());
            telemetry.addData("Dist orizontala (in)", "%.2f", calcRPM.getDistanceOrizontala());
            telemetry.addData("DEBUG punct iesire X / Y", "%.2f / %.2f", calcRPM.getX(), calcRPM.getY());
            telemetry.addData("DEBUG tinta X / Y / parteCos", "%.2f / %.2f / %d",
                    calcRPM.getTargetX(), calcRPM.getTargetY(), calcRPM.getParteCos());
            telemetry.addData("In fata cosului / dist OK", calcRPM.isInFataCosului() + " / " + calcRPM.isDistantaPosibila());
            if (emergIntake || emergOuttake) {
                telemetry.addLine("!!! OVERRIDE URGENTA: " + (emergOuttake ? "OUTTAKE" : "INTAKE") + " !!!");
            }
            telemetry.addData("Transfer A filtrat", "%.2f (plin: %b)", intake.getTransferFilteredAmps(), transferFull);
            telemetry.addData("Turela rel / raw / eroare", "%.1f / %.1f / %.1f deg",
                    turela.currentRelDeg, turela.rawRelDeg, turela.turretErrorDeg);
            telemetry.addData("Turela trim (deg)", "%.1f", turela.getManualTrim());
            telemetry.addData("Turela tracking / fix", turela.turelaStart + " / " + turela.isTurelaFixaActive());
            telemetry.addData("Turela home calibrat (TRIANGLE)", !Double.isNaN(hardwareParts.turelaodometrieNew.ENCODER_HOME_DEG));
            if (localization != null && localization.getPose() != null) {
                Pose p = localization.getPose();
                telemetry.addData("Pozitie custom X / Y", "%.1f / %.1f", p.x(), p.y());
                Pose pv = FieldCoords.inStangaJos(p);
                telemetry.addData("Pozitie visualizer X / Y", "%.1f / %.1f", pv.x(), pv.y());
                telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(p.heading()));
            } else {
                telemetry.addLine("LOCALIZARE LIPSA");
            }
            telemetry.addData("L3 = servo Limelight", intake.isLimelightPeTaguri() ? "AprilTag" : "bile");
            telemetry.addData("R3 = DETECTIE BILE", polenActiv ? "ACTIV" : "oprit");
            if (!polenEroare.isEmpty()) telemetry.addLine("!! Detectie bile nu a pornit: " + polenEroare);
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
        shooter.updateFromPose(FieldCoords.clampX(p.x()), FieldCoords.clampY(p.y()), localization.getHeadingDeg(), useDynamicPower);
        turela.setTarget(calcRPM.getTargetX(), calcRPM.getTargetY());
    }
}
