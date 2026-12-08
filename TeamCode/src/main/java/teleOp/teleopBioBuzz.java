//package teleOp;
//
//import static hardwareParts.ShooterPSV.ANGLE_ADJUST;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import hardwareParts.CalculateTargetRPM;
//import hardwareParts.IntakeBiobuzz;
//import hardwareParts.Sasiu;
//import hardwareParts.ShooterPSV;
//import hardwareParts.PolenDetector;
//import hardwareParts.PolenSource;
//import hardwareParts.limelightBB;
//import hardwareParts.turelaodometrieNew;
//
//import com.qualcomm.hardware.limelightvision.Limelight3A;
//
//@Config
//@TeleOp(name="teleopBioBuzz")
//
//public class teleopBioBuzz extends LinearOpMode {
//
//    public Sasiu sasiu;
//    public IntakeBiobuzz intake;
//    public ShooterPSV shooter;
//
//    public turelaodometrieNew turela;
//    public CalculateTargetRPM calcRPM;
//
//    private Limelight3A limelightPose;
//    private boolean limelightPoseStarted = false;
//
//    long burstStartMs = 0;
//    long lastShotMs = 0;
//
//    static final long SHOT_PERIOD_MS = 50;
//    static final long FIRST_SHOT_DELAY_MS = 100;
//
//    public static double INTAKE_COLLECT_RPM   = 5000;
//    public static double TRANSFER_COLLECT_RPM = 3300;
//
//    private boolean prevRightBumper = false;
//
//    private PolenSource llBB;
//    public static boolean USE_NEURAL_DETECTOR = false;
//    private PolenSearchDrive driveToPolen;
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//
//        // ===== Hardware init =====
//        sasiu   = new Sasiu(hardwareMap, telemetry);
//        intake  = new IntakeBiobuzz(hardwareMap, telemetry);
//        calcRPM = new CalculateTargetRPM();
//        shooter = new ShooterPSV(hardwareMap, telemetry, calcRPM);
//
//        turela = new turelaodometrieNew(hardwareMap);
//        turela.setTelemetry(telemetry);
//
//        // ===== Limelight =====
//        try {
//            limelightPose = hardwareMap.get(Limelight3A.class, "limelight");
//            limelightPose.setPollRateHz(100);
//            limelightPose.start();
//            limelightPose.pipelineSwitch(0);
//            limelightPoseStarted = true;
//        } catch (Exception e) {
//            limelightPose = null;
//            limelightPoseStarted = false;
//        }
//
//        turela.init();
//        shooter.init();
//        intake.stopper.setPosition(0.25);
//
//        // ===== INIT LOOP =====
//        while (!isStarted() && !isStopRequested()) {
//            turela.loop();
//            shooter.read();
//            shooter.update();
//            shooter.write();
//
//            telemetry.addLine("=== INIT LOOP (TBE) ===");
//            telemetry.update();
//        }
//
//        waitForStart();
//
//        shooter.enableAutoAngle(false);
//        shooter.autocircleAngle(false);
//        shooter.off();
//        shooter.setTargetRPM(0.0);
//
//        turela.disableSearchOdometrie();
//        turela.permiteMotor();
//
//        // ===== MAIN LOOP =====
//        while (opModeIsActive()) {
//
//            // ===== MODE BUTTONS =====
//
//            // CROSS = START shooter + turela tracking
//            if (gamepad1.crossWasPressed()) {
//                turela.disableTurelaFixa();
//                turela.enableSearchOdometrie();
//
//                shooter.on();
//                shooter.enableAutoAngle(true);
//                shooter.autocircleAngle(false);
//            }
//
//            // CIRCLE = reset trim + re-enable tracking
//            if (gamepad1.circleWasPressed()) {
//                turela.resetTrim();
//                turela.disableTurelaFixa();
//                turela.enableSearchOdometrie();
//            }
//
//            // SQUARE = STOP / reset
//            if (gamepad1.squareWasPressed()) {
//                turela.disableTurelaFixa();
//                turela.disableSearchOdometrie();
//                turela.init();
//
//                shooter.enableAutoAngle(false);
//                shooter.autocircleAngle(false);
//                shooter.off();
//            }
//
//            // manual turret trim
//            if (gamepad1.dpadLeftWasPressed())  turela.trimLeft();
//            if (gamepad1.dpadRightWasPressed()) turela.trimRight();
//            if (gamepad1.dpadUpWasPressed())    turela.resetTrim();
//
//            // DPAD DOWN = EMERGENCY turret fix
//            if (gamepad1.dpadDownWasPressed()) {
//                turela.enableTurelaFixa();
//            }
//
//            turela.loop();
//
//            // shooter PID
//            shooter.read();
//            shooter.update();
//            shooter.write();
//
//            // ===== DRIVE TO POLEN (toggle: right stick button) =====
//            if (gamepad1.rightStickButtonWasPressed()) {
//                if (driveToPolen != null && driveToPolen.isActiv()) {
//                    driveToPolen.disable();
//                    if (llBB != null) llBB.modBlueTag();
//                } else {
//                    try {
//                        if (llBB == null) {
//                            llBB = USE_NEURAL_DETECTOR
//                                    ? new PolenDetector(hardwareMap, telemetry)
//                                    : new limelightBB(hardwareMap, telemetry);
//                            driveToPolen = new PolenSearchDrive(llBB);
//                            driveToPolen.setPoseProvider(() -> null);
//                        }
//                        driveToPolen.enable();
//                    } catch (Exception e) {
//                        llBB = null;
//                        driveToPolen = null;
//                    }
//                }
//            }
//            boolean polenActiv = driveToPolen != null && driveToPolen.isActiv();
//            if (polenActiv) driveToPolen.update();
//
//            // ===== SASIU =====
//            boolean stickMiscat = Math.abs(gamepad1.left_stick_x) > 0.1
//                    || Math.abs(gamepad1.left_stick_y) > 0.1
//                    || Math.abs(gamepad1.right_stick_x) > 0.1;
//
//            if (polenActiv && driveToPolen.areComanda() && !stickMiscat) {
//                sasiu.Drive(driveToPolen.getForward(), driveToPolen.getStrafe(), driveToPolen.getTurn());
//            } else {
//                sasiu.Drive(-gamepad1.left_stick_y, +gamepad1.left_stick_x, +gamepad1.right_stick_x);
//            }
//
//            // ===== DETECTIE AMPERAJ TRANSFER =====
//            //boolean transferFull = intake.updateTransferDetector(intake.targetTransferRPM > 0);
//
//            // ===== INTAKE + TRANSFER =====
//            boolean rightBumperNow      = gamepad1.right_bumper;
//            boolean rightBumperEdge     = rightBumperNow && !prevRightBumper;
//            boolean rightBumperReleased = !rightBumperNow && prevRightBumper;
//            prevRightBumper = rightBumperNow;
//
//            if (rightBumperNow) {
//                // shooting — intake.shoot() a setat deja motoarele, nu suprascriem
//            } else if (transferFull) {
//                // 4 bile detectate: intake in reverse (setat deja de updateTransferDetector)
//            } else if (gamepad1.right_trigger > 0.1) {
//                intake.setIntakeRPM(INTAKE_COLLECT_RPM);
//                intake.setTransferRPM(TRANSFER_COLLECT_RPM);
//            } else if (gamepad1.left_trigger > 0.1) {
//                intake.setIntakeRPM(-INTAKE_COLLECT_RPM);
//                intake.setTransferRPM(-TRANSFER_COLLECT_RPM);
//            } else if (gamepad1.left_bumper) {
//                intake.setIntakeRPM(-4000);
//                intake.setTransferRPM(-3300);
//            } else if (polenActiv && driveToPolen.vreaIntake()) {
//                intake.setIntakeRPM(PolenSearchDrive.INTAKE_RPM);
//                intake.setTransferRPM(TRANSFER_COLLECT_RPM);
//            } else {
//                intake.stop();
//                intake.stopTransfer();
//            }
//
//            if (gamepad1.optionsWasPressed()) {
//                intake.stopper.setPosition(0);
//            }
//
//            // ===== BURST SHOOTING =====
//            if (rightBumperEdge) {
//                intake.shoot();
//                shooter.beginShootingBurst();
//                burstStartMs = System.currentTimeMillis();
//                lastShotMs   = burstStartMs;
//            }
//
//            if (rightBumperNow) {
//                long now = System.currentTimeMillis();
//                boolean debouncePassed = (now - burstStartMs) >= FIRST_SHOT_DELAY_MS;
//                boolean periodPassed   = (now - lastShotMs)   >= SHOT_PERIOD_MS;
//                if (debouncePassed && periodPassed && shooter.ready()) {
//                    shooter.registerShotInBurst();
//                    lastShotMs = now;
//                }
//            }
//
//            if (rightBumperReleased) {
//                intake.afterShoot();
//                intake.rearmTransferDetector();
//                shooter.endShootingBurst();
//            }
//
//            // ===== TELEMETRY =====
//            telemetry.addLine("=== TELEOP BIOBUZZ ===");
//            telemetry.addData("angle_adjust", ANGLE_ADJUST);
//            telemetry.addData("PolenSearchDrive", polenActiv);
//            if (polenActiv) {
//                telemetry.addData("Polen vizibil", driveToPolen.bilaVizibila());
//                telemetry.addData("Polen areComanda", driveToPolen.areComanda());
//                telemetry.addData("Polen se cauta", driveToPolen.seCauta());
//                telemetry.addData("Polen fwd/str/turn", "%.2f / %.2f / %.2f",
//                        driveToPolen.getForward(), driveToPolen.getStrafe(), driveToPolen.getTurn());
//                telemetry.addData("Polen stick override", stickMiscat);
//                llBB.telemetrie();
//            }
//
//            telemetry.addData("Turela rel / eroare (deg)", "%.1f / %.1f", turela.currentRelDeg, turela.turretErrorDeg);
//            telemetry.addData("Turela trim (deg)", "%.1f", turela.getManualTrim());
//            telemetry.addData("Turela tracking / fix", turela.turelaStart + " / " + turela.isTurelaFixaActive());
//            telemetry.addData("Transfer A filtrat", "%.2f (plin: %b)", intake.getTransferFilteredAmps(), transferFull);
//            telemetry.addData("Dist(in)", "%.2f", calcRPM.getDistance());
//            telemetry.addData("TargetRPM(raw)", "%.0f", calcRPM.getRPMRaw());
//            telemetry.addData("TargetRPM(filt)", "%.0f", calcRPM.getRPM());
//
//            telemetry.addData("LL started", limelightPoseStarted);
//            if (limelightPose != null && limelightPose.getStatus() != null) {
//                telemetry.addData("LL Pipeline", limelightPose.getStatus().getPipelineIndex());
//            }
//
//            telemetry.update();
//        }
//    }
//}
