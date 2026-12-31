package autonomii;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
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
import hardwareParts.ShooterPSVBlue;
import hardwareParts.TurelaDouaServo;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import util.FieldCoords;
import util.SharedAutoData;

@Config
@Configurable
@Autonomous(name="AutoPreloadBlue")
public class AutoPreloadBlue extends OpMode {

    public PedroLocalization pedroLocalizationteleop;

    public IntakeBiobuzz intake;
    public ShooterPSVBlue shooter;
    public CalculateTargetRPM calcRpm;
    public TurelaDouaServo turela;
    private PedroLocalization localization;

    public Sasiu sasiu;

    private Follower follower;
    private Timer pathTimer, opModeTimer;

    public static double shootintermediar = 0.4;
    public static double offsetx = 0;
    public static double offsety = 0;

    /** Timp maxim pentru drumul pana la pozitia de tragere (s). */
    public static double DRIVE_TIMEOUT_S = 1.5;
    /** Cat urca pe secunda tinta shooterului la pornire (RPM/s): fara varf de curent. */
    public static double SPINUP_RPM_PER_S = 2500;
    /** Daca shooterul nu ajunge la tinta in atat timp, tragem oricum (s). */
    public static double SPINUP_TIMEOUT_S = 3.5;
    /** Cat tine burst-ul (s). */
    public static double BURST_S = 1.7;
    /** Cat mai merge shooterul dupa burst, pentru ultima minge (s). */
    public static double AFTER_BURST_S = 0.3;

    // ENTRY FLAG
    private boolean stateEntered = false;
    private boolean arrivedAtShoot = false;

    // save pose once
    private boolean savedPoseToShared = false;

    public enum PathState {
        DRIVE_TO_SHOOT,
        SPIN_UP,
        SHOOTING,
        COOL_DOWN_SHOOTER,
        INTERMEDIAR,
        PARKING,
    }

    PathState pathState;

    // ===== POSES (unchanged) =====
    private final Pose startPose = FieldCoords.dinStangaJos(84, 132, Math.toRadians(270));
    private final Pose shootPreload = FieldCoords.dinStangaJos(84, 131.8, Math.toRadians(270)); // 1 in in fata (heading 270 = spre -Y)
    private final Pose intermediar = FieldCoords.dinStangaJos(120, 100, Math.toRadians(270));
    private final Pose parking = FieldCoords.dinStangaJos(133, 44, Math.toRadians(180));

    private Path driveShootPreload;
    private Path driveIntermediar;
    private Path drivePark;

    public void buildPaths() {
        driveShootPreload = line(startPose, shootPreload).linear(startPose, shootPreload);

        driveIntermediar = line(shootPreload, intermediar).linear(shootPreload, intermediar);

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

    // RPM + unghi hood din odometrie (ca in teleop), tinta coșului dupa alianta
    private void updateShooterFromPose() {
        Pose p = (localization != null && localization.getPose() != null)
                ? localization.getPose()
                : follower.pose();
        if (p == null) return;
        shooter.updateFromPose(FieldCoords.clampX(p.x()), FieldCoords.clampY(p.y()),
                Math.toDegrees(p.heading()), true);
        turela.setTarget(calcRpm.getTargetX(), calcRpm.getTargetY());
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
        stateEntered = false;
        arrivedAtShoot = false;
    }

    public void statePathUpdate() {
        switch (pathState) {

            case DRIVE_TO_SHOOT:
                // shooterul e oprit cat timp conducem
                if (!stateEntered) {
                    follower.follow(driveShootPreload);
                    stateEntered = true;
                }
                if (!follower.isBusy() || pathTimer.seconds() > DRIVE_TIMEOUT_S) {
                    setPathState(PathState.SPIN_UP);
                }
                break;

            case SPIN_UP: {
                if (!stateEntered) {
                    shooter.on();
                    turela.startTracking();
                    shooter.enableAutoAngle(true);
                    stateEntered = true;
                }
                double fullRPM = calcRpm.getRPM();
                double rampRPM = pathTimer.seconds() * SPINUP_RPM_PER_S;
                boolean rampDone = rampRPM >= fullRPM;
                if (!rampDone) shooter.setTargetRPM(rampRPM);

                // TARGET e cel din ciclul anterior, de aceea asteptam si un minim de timp
                if ((rampDone && pathTimer.seconds() > 0.5 && shooter.ready())
                        || pathTimer.seconds() > SPINUP_TIMEOUT_S) {
                    setPathState(PathState.SHOOTING);
                }
                break;
            }

            case SHOOTING:
                if (!stateEntered) {
                    // la fel ca right bumper apasat in teleop
                    intake.shoot();
                    shooter.beginShootingBurst();
                    stateEntered = true;
                }
                if (pathTimer.seconds() > BURST_S) {
                    // la fel ca right bumper eliberat in teleop
                    intake.afterShoot();
                    intake.rearmTransferDetector();
                    shooter.endShootingBurst();
                    setPathState(PathState.COOL_DOWN_SHOOTER);
                }
                break;

            case COOL_DOWN_SHOOTER:
                if (pathTimer.seconds() > AFTER_BURST_S) {
                    shooter.off();
                    turela.returnToZero();
                    setPathState(PathState.INTERMEDIAR);
                }
                break;

            case INTERMEDIAR:
                if (!stateEntered) {
                    follower.follow(driveIntermediar);
                    stateEntered = true;
                } else if (!follower.isBusy()) {
                    setPathState(PathState.PARKING);
                }
                break;

            case PARKING:
                if (!stateEntered) {
                    follower.follow(drivePark);
                    stateEntered = true;
                }
                if (!follower.isBusy()) {
                    savePoseToSharedOnce();
                }
                break;
        }
    }

    @Override
    public void init() {

        pathState = PathState.DRIVE_TO_SHOOT;
        pathTimer = new Timer();
        opModeTimer = new Timer();

        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        follower.setPose(startPose);
        follower.update();

        localization = new PedroLocalization(follower);

        intake = new IntakeBiobuzz(hardwareMap, telemetry);

        // ✅ calcRpm + shooter that uses it (like high)
        CalculateTargetRPM.RPM_MANUAL = 0.0;
        CalculateTargetRPM.RPM_OFFSET = 0.0;
        calcRpm = new CalculateTargetRPM();
        shooter = new ShooterPSVBlue(hardwareMap, telemetry, calcRpm);

        sasiu = new Sasiu(hardwareMap, telemetry);

        shooter.init(); // oprit pana ajungem la pozitia de tragere

        turela = new TurelaDouaServo(hardwareMap);
        turela.init(); // turela merge pe zero (cu fata spre spatele robotului)

        buildPaths();

        stateEntered = false;
        arrivedAtShoot = false;
        savedPoseToShared = false;

        telemetry.addLine("Auto init OK (turela + RPM din odometrie)");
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

        localization.update(); // face si follower.update(); nu il chema de doua ori pe ciclu

        updateShooterFromPose();

        statePathUpdate();

        turela.update(localization.getPose());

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

        turela.addTelemetry(telemetry);

        telemetry.addData("path time", "%.2f", pathTimer.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        savePoseToSharedOnce();
    }
}