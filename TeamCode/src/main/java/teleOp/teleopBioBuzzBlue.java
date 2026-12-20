package teleOp;

import static hardwareParts.ShooterPSV.ANGLE_ADJUST;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import hardwareParts.CalculateTargetRPM;
import hardwareParts.HiveVision;
import hardwareParts.IntakeBiobuzz;
import hardwareParts.PolenDetector;
import hardwareParts.PolenSource;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSVBlue;
import hardwareParts.TurelaBioBuzz;
import hardwareParts.hbeBiobuzz;
import hardwareParts.limelightBB;
import hardwareParts.turelaIncremental;
import localization.PedroLocalization;
import senzori.Rgb_indicator;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;

@Config
@Configurable
@TeleOp(name = "teleopBioBuzzBlue ")
public class teleopBioBuzzBlue extends LinearOpMode {

    public Sasiu sasiu;
    public IntakeBiobuzz intake;
    public ShooterPSVBlue shooter;
    public Rgb_indicator rgb;
    public turelaIncremental turela;
    public CalculateTargetRPM calcRPM;
    /** HBE absolut (portul analog "absolutehbe"), doar ca senzor pentru 0-ul adevarat; null daca lipseste. */
    private hbeBiobuzz hbe;

    /** Limelight pe pipeline-ul de tag-uri BLUE: singurul care comanda Limelight-ul (si pentru PolenSearchDrive). */
    private limelightBB llTag;
    /** Tinta turelei din AprilTag-urile HIVE-ului albastru (38-45), independenta de odometrie. */
    private HiveVision hiveVision;

    private Follower follower;
    private PedroLocalization localization;

    private boolean useDynamicPower = false;

    // ===== Test integrator turela (TRIANGLE porneste / opreste kI) =====
    public static double TEST_TURELA_KI    = 0.2;
    public static double TEST_TURELA_I_MAX = 0.2;
    private boolean turelaKiTest = false;
    private double turelaKiOriginal, turelaIMaxOriginal;

    // ===== Zero cu HBE absolut (setarile din TurelaBioBuzz / hbeBiobuzz); motorul il comanda DOAR turelaIncremental =====
    private String zeroHbeRezultat = "-";

    public static double INTAKE_COLLECT_RPM  = 4000;
    public static double TRANSFER_COLLECT_RPM = 3025;

    long burstStartMs = 0;
    long lastShotMs   = 0;
    static final long SHOT_PERIOD_MS      = 50;
    static final long FIRST_SHOT_DELAY_MS = 100;

    // ===== Fallback de urgenta: apasa trigger-ul de N ori repede, tine-l apasat la ultima =====
    public static int    EMERG_TAPS      = 2;    // cate apasari
    public static long   EMERG_WINDOW_MS = 700;  // in cat timp (de la prima la ultima)
    public static double EMERG_INTAKE_RPM    = 2750; //4500
    public static double EMERG_TRANSFER_RPM  = 2750; //3245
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

        // telemetria merge si pe Driver Station si pe Panels (inainte de sasiu/intake, ca sa o primeasca)
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        sasiu   = new Sasiu(hardwareMap, telemetry);
        intake  = new IntakeBiobuzz(hardwareMap, telemetry);
        rgb     = new Rgb_indicator(hardwareMap);
        rgb.light_off();
        // fara valori custom: RPM doar din tabel, tinta doar din manual (FieldCoords)
        CalculateTargetRPM.RPM_MANUAL = 0.0;
        CalculateTargetRPM.RPM_OFFSET = 0.0;
        calcRPM = new CalculateTargetRPM();
        shooter = new ShooterPSVBlue(hardwareMap, telemetry, calcRPM);
        turela  = new turelaIncremental(hardwareMap);
        try {
            hbe = new hbeBiobuzz(hardwareMap);
            hbeBiobuzz.loadSavedZero(); // offset-ul din "Calibrare Zero HBE", daca e salvat pe hub
        } catch (Exception e) {
            hbe = null;
            telemetry.addLine("!! HBE absolut lipsa (zero = pozitia de la init): " + e);
        }

        // Viziune: daca Limelight-ul lipseste, turela merge doar pe odometrie (AUTO trece singur pe ea)
        hiveVision = new HiveVision(true);
        try {
            llTag = new limelightBB(hardwareMap, telemetry);
            llTag.modBlueTag();
            turela.setVision(hiveVision);
        } catch (Exception e) {
            llTag = null;
            telemetry.addLine("!! Limelight init FAILED (turela doar pe odometrie): " + e);
        }

        try {
            follower = Constants.create(hardwareMap);
            follower.setPose(FieldCoords.dinStangaJos(126, 35, Math.toRadians(180)));
            localization = new PedroLocalization(follower);
        } catch (Exception e) {
            follower = null;
            localization = null;
            telemetry.addLine("!! Follower/localization init FAILED: " + e);
            telemetry.update();
        }

        if (localization != null) localization.setTelemetry(telemetry);

        shooter.init();
        // Encoder incremental (fara absolut): turela TREBUIE pusa EXACT drept in fata la init; pozitia de acum = 0.
        // OPTIONS = re-zero (pune-o din nou exact in fata).
        turela.init();   // pozitia de acum = 0 aproximativ (turela pusa in fata)
        zeroCuHbe();     // HBE corecteaza 0-ul (max ~31 grade), turelaIncremental o duce la 0-ul adevarat
        turelaKiOriginal = turelaIncremental.kI;
        turelaIMaxOriginal = turelaIncremental.I_MAX;

        // Manuta de blocaj pe pozitia BLOCAT la init
        intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);

        // --- Init loop: turela tine 0 grade (pozitia de la init) cu PIDF ---
        while (!isStarted() && !isStopRequested()) {
            // tinuta pe BLOCAT tot init-ul (si urmareste STOPPER_BLOCAT daca il schimbi din Dashboard)
            intake.stopper.setPosition(IntakeBiobuzz.STOPPER_BLOCAT);
            if (localization != null) {
                localization.update();
                updateShooterFromPose();
            }

            if (gamepad1.triangleWasPressed()) toggleTurelaKiTest();
            if (gamepad1.optionsWasPressed()) turela.rezero(); // pozitia de acum = 0 (turela exact in fata)
            if (gamepad1.dpadDownWasPressed()) zeroCuHbe();    // refa zero-ul cu HBE
            if (gamepad1.shareWasPressed()) turela.nextSursa();
            updateVision(false);
            turela.update(currentPose());
            shooter.read();
            shooter.update();
            shooter.write();
            telemetry.addLine("=== INIT LOOP (BLUE) ===");
            addZeroTelemetry();
            telemetry.addLine("TEST TURELA: impinge turela 5-10 deg cu mana, da-i drumul, citeste 'Eroare la oprire'.");
            telemetry.addData("TRIANGLE = integrator kI", turelaKiTest
                    ? String.format("ON (kI=%.2f, I_MAX=%.2f)", TEST_TURELA_KI, TEST_TURELA_I_MAX) : "OFF");
            turela.addTelemetry(telemetry, currentPose());
            hiveVision.addTelemetry(telemetry);
            telemetry.update();
        }

        waitForStart();
        // turela ramane in HOLD la 0 pana apesi CROSS

        shooter.enableAutoAngle(false);
        shooter.autocircleAngle(false);
        shooter.off();
        shooter.setTargetRPM(0.0);
        useDynamicPower = false;

        // ===================== MAIN LOOP =====================
        while (opModeIsActive()) {

            // --- Localizare ---
            if (localization != null) localization.update();

            // --- CROSS: porneste shooter + tracking-ul cosului ---
            if (gamepad1.crossWasPressed()) {
                shooter.registerShotInBurst();
                useDynamicPower = true;
                turela.startTracking();
                shooter.on();
                shooter.enableAutoAngle(true);
                shooter.autocircleAngle(false);
            }

            //gamepad2
            if (gamepad2.crossWasPressed()) {
                shooter.registerShotInBurst();
                useDynamicPower = true;
                turela.startTracking();
                shooter.on();
                shooter.enableAutoAngle(true);
                shooter.autocircleAngle(false);
            }

            // --- SQUARE: opreste shooter + opreste tracking-ul (turela ramane pe loc, tinuta de PIDF) ---
            if (gamepad1.squareWasPressed()) {
                turela.stopTracking();
                useDynamicPower = false;
                shooter.enableAutoAngle(false);
                shooter.autocircleAngle(false);
                shooter.off();
            }

            // --- CIRCLE: reset pozitie localizare + turela inapoi la 0 (pozitia de la init) ---
            // Tracking-ul porneste din nou doar cu CROSS.
            if (gamepad1.circleWasPressed()) {
                Pose circlePose = FieldCoords.dinStangaJos(104, 60, Math.toRadians(180));
                if (localization != null) {
                    localization.resetPose(circlePose);
                } else if (follower != null) {
                    follower.setPose(circlePose);
                }
                turela.returnToZero();
            }

            // --- DPAD: trim turela stanga/dreapta (TRACKING: corectie peste cos; HOLD: muta turela), up = reset trim ---
            if (gamepad1.dpadLeftWasPressed())  turela.trimLeft();
            if (gamepad1.dpadRightWasPressed()) turela.trimRight();
            if (gamepad1.dpadUpWasPressed())    turela.resetTrim();

            // gamepad2
            if (gamepad2.dpadLeftWasPressed())  turela.trimLeft();
            if (gamepad2.dpadRightWasPressed()) turela.trimRight();
            if (gamepad2.dpadUpWasPressed())    turela.resetTrim();
            // --- OPTIONS: re-zero turela (pune-o inainte EXACT drept in fata), iese si din FAULT ---
            if (gamepad1.optionsWasPressed()) turela.rezero();

            //gamepad2
            if (gamepad2.optionsWasPressed()) turela.rezero();

            // --- SHARE: sursa tintei turelei AUTO -> ODOMETRIE -> VIZIUNE ---
            if (gamepad1.shareWasPressed()) turela.nextSursa();

            //gamepad2

            if (gamepad2.shareWasPressed()) turela.nextSursa();

            // --- TRIANGLE: test integrator turela (kI) on / off ---
            if (gamepad1.triangleWasPressed()) toggleTurelaKiTest();

            // --- DPAD DOWN: urgenta, opreste tracking-ul si duce turela la 0 ---
            // (0-ul corectat cu HBE, turelaIncremental o duce acolo si o tine; CROSS reia tracking-ul)
            if (gamepad1.dpadDownWasPressed())  zeroCuHbe();

            //gamepad2
            if (gamepad2.dpadDownWasPressed()) zeroCuHbe();
            // --- Shooter + turela loop (tinta setata in updateShooterFromPose, inainte de update) ---
            if (localization != null) updateShooterFromPose();
            updateVision(driveToPolen != null && driveToPolen.isActiv());
            turela.update(currentPose());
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
                    if (llBB != null) llBB.modBlueTag();
                    if (llTag != null) llTag.modBlueTag();
                } else {
                    try {
                        if (llBB == null) {
                            // fara detector neuronal: acelasi obiect ca pentru tag-uri (un singur proprietar al pipeline-ului)
                            llBB = USE_NEURAL_DETECTOR
                                    ? new PolenDetector(hardwareMap, telemetry)
                                    : (llTag != null ? llTag : new limelightBB(hardwareMap, telemetry));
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
                intake.setIntakeRPM(5500);
                intake.setTransferRPM(5000);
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
            telemetry.addLine("=== TELEOP BLUE ===");
            telemetry.addData("TRIANGLE = integrator kI (test)", turelaKiTest ? "ON" : "OFF");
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
            addZeroTelemetry();
            turela.addTelemetry(telemetry, currentPose());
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
            telemetry.addData("SHARE = sursa tinta turela", turelaIncremental.SURSA);
            hiveVision.addTelemetry(telemetry);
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

    /**
     * 0-ul adevarat din HBE absolut, fara ca TurelaBioBuzz sa comande motorul.
     * HBE e pe axul motorului (HBE_RAPORT = 175/30): se repeta la fiecare 360/5.83 = ~61.7 grade de turela, deci
     * da unghiul doar "modulo 61.7". Din cele ~6 variante alegem pe cea mai apropiata de unghiul din encoderul
     * motorului (turelaIncremental), care e bun la cateva grade. Corectia e deci mereu sub ~31 de grade:
     * turela nu mai poate pleca in spate. Apoi turelaIncremental o duce la 0 cu gain-urile ei.
     */
    private void zeroCuHbe() {
        if (hbe == null || !hbeBiobuzz.isCalibrated()) {
            zeroHbeRezultat = (hbe == null ? "HBE lipsa" : "HBE necalibrat") + ": 0 = pozitia de la init / OPTIONS";
            turela.returnToZero();
            return;
        }
        double raw = hbe.readAveragedRawDeg(10);                             // grade HBE din fabrica, 0..360
        double rel = hbeBiobuzz.wrap180(raw - hbeBiobuzz.ZERO_OFFSET_DEG);   // grade HBE de la 0-ul calibrat
        double perioada = 360.0 / TurelaBioBuzz.HBE_RAPORT;                  // ~61.7 grade de turela
        double hbeDeg = TurelaBioBuzz.ENCODER_DIR * rel / TurelaBioBuzz.HBE_RAPORT; // -30.9..30.9
        double estimat = turela.angleDeg;                                    // din encoderul motorului
        double k = Math.round((estimat - hbeDeg) / perioada);
        double real = hbeDeg + k * perioada;
        turela.setCurrentAngle(real);
        turela.returnToZero();
        zeroHbeRezultat = String.format("OK: unghi %.1f -> %.1f deg (corectie %.1f), apoi la 0",
                estimat, real, real - estimat);
    }

    private void addZeroTelemetry() {
        telemetry.addData("Zero HBE (DPAD DOWN)", zeroHbeRezultat);
    }

    /** Test: porneste / opreste integratorul turelei cu valorile TEST_TURELA_KI / TEST_TURELA_I_MAX. */
    private void toggleTurelaKiTest() {
        turelaKiTest = !turelaKiTest;
        if (turelaKiTest) {
            turelaIncremental.kI = TEST_TURELA_KI;
            turelaIncremental.I_MAX = TEST_TURELA_I_MAX;
        } else {
            turelaIncremental.kI = turelaKiOriginal;
            turelaIncremental.I_MAX = turelaIMaxOriginal;
        }
    }

    /**
     * Citeste tag-urile HIVE-ului din Limelight si actualizeaza tinta din viziune. In PolenSearchDrive Limelight-ul e
     * pe pipeline-ul de bile (si e citit de PolenSearchDrive): viziunea expira si turela trece pe odometrie.
     */
    private void updateVision(boolean polenActiv) {
        if (llTag == null) { hiveVision.update(null); return; }
        if (!polenActiv) llTag.update();
        hiveVision.update(polenActiv ? null : llTag.getRezultatTag());
    }

    /** Pozitia robotului (FieldCoords, inch, heading in radiani) sau null daca localizarea lipseste. */
    private Pose currentPose() {
        return localization != null ? localization.getPose() : null;
    }

    private void updateShooterFromPose() {
        if (localization == null) return;
        Pose p = localization.getPose();
        if (p == null) return;
        shooter.updateFromPose(FieldCoords.clampX(p.x()), FieldCoords.clampY(p.y()), localization.getHeadingDeg(), useDynamicPower);
        turela.setTarget(calcRPM.getTargetX(), calcRPM.getTargetY());
    }
}
