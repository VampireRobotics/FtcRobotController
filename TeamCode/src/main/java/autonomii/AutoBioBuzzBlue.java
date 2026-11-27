package autonomii;

import android.graphics.Point;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.utils.Timer;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import hardwareParts.CalculateTargetRPM;
import hardwareParts.IntakeDecode;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSV;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;
import util.SharedAutoData;

@Config
@Autonomous(name="AutoBioBuzzBlue")
public class AutoBioBuzzBlue extends OpMode {

    public PedroLocalization pedroLocalizationteleop;

    public IntakeDecode intake;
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

    // ENTRY FLAG
    private boolean stateEntered = false;
    private boolean arrivedAtShoot = false;

    // save pose once
    private boolean savedPoseToShared = false;

    public enum PathState {
        PREPARE_SHOOTER,
        SHOOT_PRELOAD,
        COOL_DOWN_SHOOTER,
        PARKING,
    }

    PathState pathState;

    // ===== POSES: masurate din stanga jos, convertite in sistemul nou (FieldCoords) =====
    private final Pose startPose = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));//143
    private final Pose shootPreload = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));//143
    private final Pose parking = FieldCoords.dinStangaJos(130, 26, Math.toRadians(0));

    private Path driveShootPreload;
    private Path drivePark;

    public void buildPaths() {
        driveShootPreload = line(startPose, shootPreload).linear(startPose, shootPreload);

        //driveSpikePrimIntakePrim = curve(shootPreload, new Pose(58, 86), intakePrim).linear(shootPreload, intakePrim);

        drivePark = line(shootPreload, parking).linear(shootPreload, parking);
    }

    // TODO Pedro 3.0: Follower nu mai are setMaxPower. Valorile sunt pastrate aici, dar
    // momentan NU limiteaza viteza robotului.
    private void setMaxPower(double power) {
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
        arrivedAtShoot = false;
    }

    public void statePathUpdate() {
        shooter.enableAutoAngle(true);

        // (optional / harmless) dacă turelaodometrieNew nu are targetdegrees, șterge linia
        // turela.targetdegrees = 138;

        switch (pathState) {

            case PREPARE_SHOOTER:
                if (!stateEntered) {
                    turela.enableSearchOdometrie();
                    follower.follow(driveShootPreload);
                    stateEntered = true;
                    setPathState(PathState.SHOOT_PRELOAD);
                }
                break;

            case SHOOT_PRELOAD:
                if (pathTimer.seconds() > 1.7){ //1.7
                    setPathState(PathState.COOL_DOWN_SHOOTER);
                }
                break;

            case COOL_DOWN_SHOOTER:
                if (pathTimer.seconds() > 0.8) {//1
                    turela.disableSearchOdometrie();
                    if(pathTimer.seconds() > 0.9) {
                        setPathState(PathState.PARKING);
                    }
                }
                break;

//            case SPIKEMIJ:
//                if (!stateEntered) {
//                    setMaxPower(0.9);
//                    follower.follow(driveSpikeMij);
//                    stateEntered = true;
//                }
//                if (!follower.isBusy()) {
//                    setPathState(PathState.INTAKEMIJ);
//                }
//                break;

//            case INTAKEMIJ:
//                if (!stateEntered) {
//                    setMaxPower(0.8);
//                    intake.setIntakeRPM(1600);
//                    follower.follow(driveSpikeMijIntakeMij);
//                    stateEntered = true;
//                }
//
//                if (!follower.isBusy() && pathTimer.seconds() > 2.5) {//2
//                    setMaxPower(0.8);
//                    intake.setIntakeRPM(1600);
//                    setPathState(PathState.INTAKEMIJ_SHOOTPOS);
//                }
//                break;

//            case INTAKEMIJINTERMEDIAR:
//                if (!stateEntered) {
//                    intake.setIntakeRPM(1500);
//                    setMaxPower(1.0);
//                    follower.follow(driveIntakeMijIntermediar);
//                    stateEntered = true;
//                }
//                if (!follower.isBusy()) {
//                    setPathState(PathState.INTAKEMIJ_SHOOTPOS);
//                }
//                break;

//            case INTAKEMIJINTERMEDIAR2:
//                if (!stateEntered) {
//                    setMaxPower(0.9);
//                    follower.follow(driveIntakeMijIntermediar2);
//                    stateEntered = true;
//                }
//                if (!follower.isBusy()) {
//                    setPathState(PathState.INTAKEMIJ_SHOOTPOS);
//                }
//                break;

            case PARKING:
                if (!stateEntered) {
                    setMaxPower(1.0);
                    follower.follow(drivePark);
                    stateEntered = true;
                }

                if (stateEntered && !follower.isBusy()) {
                    shooter.init();
                    turela.init();
                    savePoseToSharedOnce();
                }
                break;

            default:
                telemetry.addLine("Nu merge:D");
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

        intake = new IntakeDecode(hardwareMap, telemetry);

        calcRPM = new CalculateTargetRPM();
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

        shooter.init();
        shooter.on();                  // keep ON
        shooter.enableAutoAngle(true); // auto angle ON

        turela.init();


        buildPaths();

        stateEntered = false;
        arrivedAtShoot = false;
        savedPoseToShared = false;

        // you can start with turret disabled; state machine enables it when needed
        turela.disableSearchOdometrie();

        localization.update();
        updateShooterFromPose();

        telemetry.addLine("Auto init OK (ODO turret + ODO RPM)");
        telemetry.update();
    }

    @Override
    public void start() {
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


        Pose p = (localization != null && localization.getPose() != null)
                ? localization.getPose()
                : follower.pose();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", "%.2f", p.x());
        telemetry.addData("y", "%.2f", p.y());
        telemetry.addData("heading(deg)", "%.2f", Math.toDegrees(p.heading()));

        telemetry.addData("cos tinta", "%.2f / %.2f", calcRPM.getTargetX(), calcRPM.getTargetY());
        telemetry.addData("calcDist", "%.2f", calcRPM.getDistance());
        telemetry.addData("targetRPM", "%.0f", calcRPM.getRPM());

        telemetry.addData("path time", "%.2f", pathTimer.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        savePoseToSharedOnce();
    }
}