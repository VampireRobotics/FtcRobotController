package autonomii;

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
import hardwareParts.IntakeBiobuzz;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSV;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import util.FieldCoords;
import util.SharedAutoData;

@Config
@Autonomous(name="AutoPreloadRed")
public class AutoPreloadRed extends OpMode {

    public PedroLocalization pedroLocalizationteleop;

    public IntakeBiobuzz intake;
    public ShooterPSV shooter;
    public CalculateTargetRPM calcRpm;
    private PedroLocalization localization;

    // ✅ NEW turret class (like high autos)
    public turelaodometrieNew turela;

    public Sasiu sasiu;

    private Follower follower;
    private Timer pathTimer, opModeTimer;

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
        INTERMEDIAR,
        PARKING,
    }

    PathState pathState;

    // ===== POSES (unchanged) =====
    private final Pose startPose = FieldCoords.dinStangaJos(57, 133, Math.toRadians(90));
    private final Pose shootPreload = FieldCoords.dinStangaJos(57, 133, Math.toRadians(90));
    private final Pose intermediar = FieldCoords.dinStangaJos(84,117,Math.toRadians(90));
    private final Pose parking = FieldCoords.dinStangaJos(13, 115, Math.toRadians(90));

    private Path driveShootPreload;
    private Path driveIntermediar;
    private Path drivePark;

    public void buildPaths() {
        driveShootPreload = line(startPose, shootPreload).linear(startPose, shootPreload);

        driveIntermediar = line(shootPreload, intermediar).linear(shootPreload,intermediar);

        drivePark = line(intermediar, parking).linear(intermediar, parking);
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

    // ✅ shooter power ALWAYS from odometry
    private void applyFixedRPM() {
        if (shooter != null) {
            shooter.setTargetRPM(3600);
        }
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
                        setPathState(PathState.INTERMEDIAR);
                    }
                }
                break;

            case INTERMEDIAR:
                if(!stateEntered) {
                    follower.follow(driveIntermediar);
                    if(pathTimer.seconds() > 0.7) {
                        setPathState(PathState.PARKING);
                    }
                    stateEntered = true;
                }

            case PARKING:
                if (!stateEntered) {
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

        intake = new IntakeBiobuzz(hardwareMap, telemetry);

        // ✅ calcRpm + shooter that uses it (like high)
        calcRpm = new CalculateTargetRPM();
        shooter = new ShooterPSV(hardwareMap, telemetry, calcRpm);

        sasiu = new Sasiu(hardwareMap, telemetry);

        // ✅ NEW turret + calcRpm link + pose provider
        turela = new turelaodometrieNew(hardwareMap);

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


        buildPaths();

        stateEntered = false;
        arrivedAtShoot = false;
        savedPoseToShared = false;

        // you can start with turret disabled; state machine enables it when needed
        turela.disableSearchOdometrie();

        telemetry.addLine("Auto init OK (ODO turret + ODO power)");
        telemetry.update();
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

        // ✅ turret updates calcRpm
        turela.loop();

        applyFixedRPM();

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

        telemetry.addData("calcDist", "%.2f", calcRpm.getDistance());

        telemetry.addData("path time", "%.2f", pathTimer.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        savePoseToSharedOnce();
    }
}