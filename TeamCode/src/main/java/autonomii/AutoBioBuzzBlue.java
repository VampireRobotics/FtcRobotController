package autonomii;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.utils.Timer;

import static com.pedropathing.api.Paths.line;

import hardwareParts.CalculateTargetRPM;
import hardwareParts.IntakeBiobuzz;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSV;
import hardwareParts.limelightBB;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;
import util.SharedAutoData;

/**
 * Autonomie BIOBUZZ albastru:
 *  1. arunca cele 4 POLLEN pre-incarcate din pozitia de start,
 *  2. merge cu Pedro la GARDEN-ul albastru (coltul spate-dreapta, 4 POLLEN langa perete),
 *  3. strange POLLEN cu Limelight-ul (ColectorPolenAuto),
 *  4. se intoarce, arunca, apoi parcheaza in LOADING ZONE.
 * Un buget de timp garanteaza ca ajunge la parcare (AUTO = 30 s).
 */
@Config
@Autonomous(name="AutoBioBuzzBlue")
public class AutoBioBuzzBlue extends OpMode {

    public PedroLocalization pedroLocalizationteleop;

    public IntakeBiobuzz intake;
    public ShooterPSV shooter;
    public CalculateTargetRPM calcRPM;
    private PedroLocalization localization;

    public turelaodometrieNew turela;

    public Sasiu sasiu;

    private Follower follower;
    private Timer pathTimer, opModeTimer;

    public static double shootLow = 0.6;          // kept (not used for power now)
    public static double shootintermediar = 0.4;
    public static double offsetx = 0;
    public static double offsety = 0;

    // ===== Strangere polen =====
    public static boolean STRANGE_POLEN = true;
    /** Pozitia din care incepe cautarea (sistemul nou): in fata GARDEN-ului albastru, cu fata spre el. */
    public static double CAUTA_X = 126, CAUTA_Y = 50, CAUTA_HEADING_DEG = 90;

    // ===== Aruncare =====
    public static double ASTEAPTA_RPM_MAX_S = 1.2;   // cat asteptam shooter-ul sa ajunga la turatie
    public static double TIMP_ALIMENTARE_S = 1.3;    // cat tinem transferul pornit
    /** Pornim flywheel-ul abia cand mai avem atata pana la pozitia de aruncare (economie baterie). */
    public static double DIST_PORNIRE_SHOOTER_IN = 30;

    // ===== Buget de timp (AUTO = 30 s) =====
    public static double AUTO_S = 30.0;
    /** Pana cand putem strange; dupa, ne intoarcem sa aruncam si sa parcam. */
    public static double STRANGERE_PANA_LA_S = 19.0;
    /** Daca nu mai avem atata timp, sarim direct la parcare. */
    public static double REZERVA_PARCARE_S = 4.0;

    // ENTRY FLAG
    private boolean stateEntered = false;

    // save pose once
    private boolean savedPoseToShared = false;

    public enum PathState {
        PREPARE_SHOOTER,
        SHOOT_PRELOAD,
        DRIVE_TO_GARDEN,
        COLLECT_POLLEN,
        RETURN_TO_SHOOT,
        SHOOT_COLLECTED,
        PARKING,
        DONE,
    }

    PathState pathState;

    // ===== POSES: masurate din stanga jos, convertite in sistemul nou (FieldCoords) =====
    private final Pose startPose = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));//143
    private final Pose shootPreload = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));//143
    private final Pose parking = FieldCoords.dinStangaJos(130, 26, Math.toRadians(0));

    private Path driveShootPreload;

    private limelightBB limelight;
    /** STRANGE_POLEN si Limelight-ul a pornit. */
    private boolean strangePolen = false;
    private ColectorPolenAuto colector;

    // aruncare
    private boolean alimentare = false;
    private double alimentareStartS = 0;

    public void buildPaths() {
        driveShootPreload = line(startPose, shootPreload).linear(startPose, shootPreload);
    }

    /** Drum drept din pozitia curenta pana la `tinta`, cu heading interpolat liniar. */
    private Path drumSpre(Pose tinta) {
        Pose acum = pozitie();
        return line(acum, tinta).linear(acum, tinta);
    }

    private Pose pozitie() {
        Pose p = localization != null ? localization.getPose() : null;
        return p != null ? p : follower.pose();
    }

    private double timpRamas() {
        return AUTO_S - opModeTimer.seconds();
    }

    // ✅ save pose for TeleOp start (SharedAutoData)
    private void savePoseToSharedOnce() {
        if (savedPoseToShared) return;

        Pose p = (localization != null && localization.getPose() != null)
                ? localization.getPose()
                : (follower != null ? follower.pose() : null);

        if (p == null) return;

        SharedAutoData.lastX = p.x();
        SharedAutoData.lastY = p.y();
        SharedAutoData.lastHeadingRad = p.heading();
        SharedAutoData.hasPose = true;

        savedPoseToShared = true;
    }

    // RPM-ul si tinta turelei vin mereu din pozitia robotului (sistemul nou)
    private void updateShooterFromPose() {
        Pose p = localization.getPose();
        if (p == null) return;

        shooter.updateFromPose(p.x(), p.y(), localization.getHeadingDeg(), true);
        turela.setTarget(calcRPM.getTargetX(), calcRPM.getTargetY());
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
        stateEntered = false;
    }

    /** Asteapta turatia (cu limita), apoi alimenteaza TIMP_ALIMENTARE_S. true cand a terminat. */
    private boolean arunca() {
        if (!alimentare) {
            boolean gata = shooter.ready() || pathTimer.seconds() > ASTEAPTA_RPM_MAX_S;
            if (gata && !follower.isBusy()) {
                intake.shoot();
                alimentare = true;
                alimentareStartS = pathTimer.seconds();
            }
            return false;
        }
        if (pathTimer.seconds() - alimentareStartS < TIMP_ALIMENTARE_S) return false;

        intake.afterShoot();
        alimentare = false;
        return true;
    }

    private void pornesteShooter() {
        if (!shooter.on) shooter.on();
        turela.enableSearchOdometrie();
    }

    /** Flywheel-ul si turela nu consuma cat timp nu aruncam. */
    private void opresteShooter() {
        if (shooter.on) shooter.off();
        turela.disableSearchOdometrie();
    }

    private void mergiLaParcare() {
        if (colector != null) colector.stop();
        intake.stop();
        setPathState(PathState.PARKING);
    }

    public void statePathUpdate() {
        // oricand: daca timpul se termina, parcam (LEAVE + PARK = 8 puncte sigure)
        if (pathState != PathState.PARKING && pathState != PathState.DONE
                && timpRamas() < REZERVA_PARCARE_S) {
            if (alimentare) { intake.afterShoot(); alimentare = false; }
            mergiLaParcare();
        }

        switch (pathState) {

            case PREPARE_SHOOTER:
                pornesteShooter();
                follower.follow(driveShootPreload);
                setPathState(PathState.SHOOT_PRELOAD);
                break;

            case SHOOT_PRELOAD:
                if (arunca()) {
                    if (strangePolen) setPathState(PathState.DRIVE_TO_GARDEN);
                    else mergiLaParcare();
                }
                break;

            case DRIVE_TO_GARDEN:
                if (!stateEntered) {
                    opresteShooter();
                    follower.follow(drumSpre(new Pose(CAUTA_X, CAUTA_Y, Math.toRadians(CAUTA_HEADING_DEG))));
                    stateEntered = true;
                }
                if (!follower.isBusy()) setPathState(PathState.COLLECT_POLLEN);
                break;

            case COLLECT_POLLEN:
                if (!stateEntered) {
                    colector.start(pozitie(), 0);
                    stateEntered = true;
                }
                colector.update(pozitie());
                follower.manual(colector.getForward(), colector.getStrafe(), colector.getTurn());

                if (colector.vreaIntake()) intake.setIntakeRPM(ColectorPolenAuto.INTAKE_RPM);
                else intake.stop();

                if (colector.gata() || opModeTimer.seconds() > STRANGERE_PANA_LA_S) {
                    colector.stop();
                    intake.stop();
                    if (colector.getBilePrinse() > 0) setPathState(PathState.RETURN_TO_SHOOT);
                    else mergiLaParcare();
                }
                break;

            case RETURN_TO_SHOOT:
                if (!stateEntered) {
                    follower.follow(drumSpre(shootPreload));
                    stateEntered = true;
                }
                if (follower.remainingDistance() < DIST_PORNIRE_SHOOTER_IN) pornesteShooter();
                if (!follower.isBusy()) {
                    pornesteShooter();
                    setPathState(PathState.SHOOT_COLLECTED);
                }
                break;

            case SHOOT_COLLECTED:
                if (arunca()) mergiLaParcare();
                break;

            case PARKING:
                if (!stateEntered) {
                    opresteShooter();
                    follower.follow(drumSpre(parking));
                    stateEntered = true;
                }
                if (!follower.isBusy()) {
                    shooter.init();
                    turela.init();
                    savePoseToSharedOnce();
                    setPathState(PathState.DONE);
                }
                break;

            case DONE:
            default:
                break;
        }
    }

    @Override
    public void init() {

        pathState = PathState.PREPARE_SHOOTER;
        pathTimer = new Timer();
        opModeTimer = new Timer();

        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        follower.setPose(startPose);
        follower.update();

        localization = new PedroLocalization(follower);

        intake = new IntakeBiobuzz(hardwareMap, telemetry);

        calcRPM = new CalculateTargetRPM();
        CalculateTargetRPM.ALIANTA_ALBASTRA = true;
        shooter = new ShooterPSV(hardwareMap, telemetry, calcRPM);

        sasiu = new Sasiu(hardwareMap, telemetry);

        // turela + pose provider
        turela = new turelaodometrieNew(hardwareMap);
        // la initul autonomiei turela e drept in fata; zero-ul ramane valabil si in teleop
        turela.setZeroAici();
        SharedAutoData.turretZeroDeg = turela.getEncoderZeroDeg();
        SharedAutoData.hasTurretZero = true;

        turela.setPoseProvider(new turelaodometrieNew.PoseProvider() {
            @Override public boolean isReady() {
                return localization != null && localization.getPose() != null;
            }
            @Override public double getHeadingRad() {
                return localization.getHeadingRad();
            }
            @Override public double getX() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return (p != null) ? p.x() : 0.0;
            }
            @Override public double getY() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return (p != null) ? p.y() : 0.0;
            }
        });

        // Limelight pe pipeline-ul de bile inca de la init: nu pierdem timp cu schimbarea in meci
        strangePolen = STRANGE_POLEN;
        if (strangePolen) {
            try {
                limelight = new limelightBB(hardwareMap, telemetry);
                limelight.modBile();
                colector = new ColectorPolenAuto(limelight, true);
            } catch (Exception e) {
                limelight = null;
                colector = null;
                strangePolen = false;
            }
        }

        shooter.init();
        shooter.enableAutoAngle(true); // auto angle ON
        // shooter-ul porneste abia la START (nu se misca nimic in INIT)

        turela.init();

        buildPaths();

        stateEntered = false;
        savedPoseToShared = false;

        turela.disableSearchOdometrie();

        localization.update();
        updateShooterFromPose();

        telemetry.addLine("Auto init OK" + (strangePolen ? " + strangere polen" : " (fara Limelight)"));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // tine pipeline-ul de bile confirmat pana la START
        if (limelight != null) limelight.update();
    }

    @Override
    public void start() {
        turela.permiteMotor();
        opModeTimer.reset();
        pathTimer.reset();
        setPathState(pathState);
    }

    @Override
    public void loop() {

        follower.update();
        if (localization != null) localization.update();

        updateShooterFromPose();
        turela.loop();

        statePathUpdate();

        shooter.read();
        shooter.update();
        shooter.write();

        Pose p = pozitie();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("timp ramas", "%.1f", timpRamas());
        telemetry.addData("x / y / heading", "%.1f / %.1f / %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));

        telemetry.addData("cos tinta", "%.2f / %.2f", calcRPM.getTargetX(), calcRPM.getTargetY());
        telemetry.addData("calcDist", "%.2f", calcRPM.getDistance());
        telemetry.addData("targetRPM", "%.0f", calcRPM.getRPM());

        if (colector != null) {
            telemetry.addData("colector", colector.getStare());
            telemetry.addData("bile prinse / respinse", colector.getBilePrinse() + " / " + colector.getRespinse());
            if (colector.areTinta()) {
                telemetry.addData("bila tinta", "%.1f / %.1f", colector.getTintaX(), colector.getTintaY());
            }
            telemetry.addData("frana zona", colector.franaZona());
        }

        telemetry.addData("path time", "%.2f", pathTimer.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
        savePoseToSharedOnce();
    }
}
