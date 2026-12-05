package autonomii;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import static com.pedropathing.api.Paths.line;

import hardwareParts.CalculateTargetRPM;
import hardwareParts.IntakeBiobuzz;
import hardwareParts.IntakeCurrentDetector;
import hardwareParts.ShooterPSV;
import hardwareParts.limelightBB;
import hardwareParts.turelaodometrieNew;
import localization.PedroLocalization;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import util.FieldCoords;
import util.SharedAutoData;

/**
 * Autonomie BIOBUZZ albastru, ciclu condus de CURENTUL intake-ului:
 *
 *   arunca preload -> CAUTA (Limelight) -> intake "plin" (curent constant ridicat = 4 POLLEN)
 *   -> drum la SHOOT_POSE -> arunca rafala -> CAUTA din nou ...
 *
 * Cautarea esueaza daca:
 *   - Limelight-ul e deconectat >= LL_CICLURI_PIERDUT cicluri -> direct FALLBACK_PATH;
 *   - nu vede nimic SEARCH_TIMEOUT_S -> NUDGE (inainte/inapoi + rotire); daca nici asta nu ajuta
 *     de MAX_ESECURI ori la rand -> FALLBACK_PATH (drumuri fixe, intake pornit = strangere "oarba").
 * Timpii sunt mici ca sa nu se piarda secunde; un buget global garanteaza aruncarea si parcarea.
 *
 * TODO echipa: SHOOT_POSE si FALLBACK_WAYPOINTS sunt placeholdere; FULL_AMPS se calibreaza pe robot.
 */
@Config
@Autonomous(name = "AutoBioBuzzCurent")
public class AutoBioBuzzCurent extends OpMode {

    // ===== Detectie "robot plin" din curentul transferului (calibreaza cu telemetria "transfer A") =====
    public static double FULL_AMPS = 4.0;
    public static long HOLD_MS = 250;
    public static long INRUSH_MS = 350;
    public static double HIST_AMPS = 0.5;
    public static double EMA_ALPHA = 0.35;
    /** Intake-ul merge tot timpul cat cautam (nu doar cand cere colectorul): curentul e relevant continuu. */
    public static boolean INTAKE_SEMPRE_PORNIT = true;
    /** RPM transfer in timpul colectarii pentru detecția de curent. */
    public static double TRANSFER_COLLECT_RPM = 3000;

    // ===== Cautare / esec =====
    public static boolean STRANGE_POLEN = true;
    /** Pozitia din care incepe cautarea (sistemul nou), la fel ca in AutoBioBuzzBlue. */
    public static double CAUTA_X = 126, CAUTA_Y = 50, CAUTA_HEADING_DEG = 90;
    public static double SEARCH_TIMEOUT_S = 1.2;     // cat cautam fara nicio tinta inainte de NUDGE
    public static double NUDGE_S = 1.2;              // durata miscarii de scuturare
    public static double NUDGE_INAINTE = 0.25;       // putere inainte/inapoi
    public static double NUDGE_ROTIRE = 0.25;        // putere rotire (alterneaza sensul)
    public static int MAX_ESECURI = 2;               // cautari esuate la rand pana la FALLBACK_PATH
    public static int LL_CICLURI_PIERDUT = 5;        // cicluri la rand fara Limelight = "pierdut"

    // ===== Aruncare =====
    public static double ASTEAPTA_RPM_MAX_S = 1.2;
    public static double TIMP_ALIMENTARE_S = 1.3;
    public static double DIST_PORNIRE_SHOOTER_IN = 30;

    // ===== Buget de timp (AUTO = 30 s) =====
    public static double AUTO_S = 30.0;
    /** Sub atatea secunde nu mai strangem: aruncam ce avem (daca avem) si parcam. */
    public static double OPRESTE_STRANGERE_S = 10.0;
    /** Sub atatea secunde nu mai pornim un ciclu nou dupa aruncare. */
    public static double MIN_CICLU_NOU_S = 12.0;
    public static double REZERVA_PARCARE_S = 4.0;

    // ===== POSES (din stanga jos, convertite cu FieldCoords) =====
    private final Pose startPose = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));
    private final Pose shootPreload = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));
    /** TODO: pozitia de aruncare dupa strangere (de stabilit). Placeholder = pozitia preload. */
    private final Pose shootPose = FieldCoords.dinStangaJos(80, 135, Math.toRadians(180));
    private final Pose parking = FieldCoords.dinStangaJos(130, 26, Math.toRadians(0));
    /**
     * TODO: drumurile de rezerva (de stabilit). Fiecare e un waypoint spre care mergem cu intake pornit;
     * ciclam prin ele. Placeholder: cate o pozitie in fata GARDEN-ului.
     */
    private final Pose[] FALLBACK_WAYPOINTS = {
            new Pose(126, 50, Math.toRadians(90)),
            new Pose(126, 40, Math.toRadians(90)),
    };

    public enum PathState {
        PREPARE_SHOOTER, SHOOT_PRELOAD,
        DRIVE_TO_GARDEN, SEARCH, NUDGE, FALLBACK_PATH,
        DRIVE_TO_SHOOT, SHOOT,
        PARKING, DONE,
    }

    private PathState pathState;

    private IntakeBiobuzz intake;
    private ShooterPSV shooter;
    private CalculateTargetRPM calcRPM;
    private PedroLocalization localization;
    private turelaodometrieNew turela;
    private Follower follower;
    private Timer pathTimer, opModeTimer;

    private limelightBB limelight;
    private ColectorPolenAuto colector;
    private boolean strangePolen = false;
    private final IntakeCurrentDetector detector = new IntakeCurrentDetector();

    private boolean stateEntered = false;
    private boolean savedPoseToShared = false;
    private boolean alimentare = false;
    private double alimentareStartS = 0;

    private int esecuri = 0;
    private int fallbackIdx = 0;
    private int bileVizual = 0;            // bile numarate de colector, pastrate intre NUDGE si SEARCH
    private double cautaDeS = 0;           // de cand cautam continuu fara tinta (pathTimer)
    private double ampsBrut = 0;

    private Path driveShootPreload;

    // ---------------------------------------------------------------- helpers

    private void buildPaths() {
        driveShootPreload = line(startPose, shootPreload).linear(startPose, shootPreload);
    }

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

    private void setPathState(PathState s) {
        pathState = s;
        pathTimer.reset();
        stateEntered = false;
    }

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

    private void updateShooterFromPose() {
        Pose p = localization.getPose();
        if (p == null) return;
        shooter.updateFromPose(p.x(), p.y(), localization.getHeadingDeg(), true);
        turela.setTarget(calcRPM.getTargetX(), calcRPM.getTargetY());
    }

    private void pornesteShooter() {
        if (!shooter.on) shooter.on();
        turela.enableSearchOdometrie();
    }

    private void opresteShooter() {
        if (shooter.on) shooter.off();
        turela.disableSearchOdometrie();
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

    private void mergiLaParcare() {
        if (colector != null) colector.stop();
        intake.stop();
        intake.stopTransfer();
        setPathState(PathState.PARKING);
    }

    private boolean stareDeStrangere() {
        return pathState == PathState.SEARCH || pathState == PathState.NUDGE
                || pathState == PathState.FALLBACK_PATH;
    }

    private boolean llPierdut() {
        return limelight == null || limelight.getCicluriFaraLL() >= LL_CICLURI_PIERDUT;
    }

    /** Intake pornit + transferul pornit + citirea curentului transferului; true cand s-au detectat 4 bile. */
    private boolean intakePlin() {
        if (INTAKE_SEMPRE_PORNIT) intake.setIntakeRPM(ColectorPolenAuto.INTAKE_RPM);
        else if (colector != null && colector.vreaIntake()) intake.setIntakeRPM(ColectorPolenAuto.INTAKE_RPM);
        else intake.stop();

        // Transferul trebuie sa mearga ca sa poata fi detectat curentul
        intake.setTransferRPM(TRANSFER_COLLECT_RPM);

        detector.fullAmps = FULL_AMPS;
        detector.holdMs = HOLD_MS;
        detector.inrushMs = INRUSH_MS;
        detector.hystAmps = HIST_AMPS;
        detector.emaAlpha = EMA_ALPHA;

        // Citim curentul TRANSFERULUI (nu intake-ului): spike = 4 bile in robot
        ampsBrut = intake.motorTransfer.getCurrent(CurrentUnit.AMPS);
        boolean transferActiv = intake.targetTransferRPM > 0;
        detector.update(ampsBrut, System.currentTimeMillis(), transferActiv);

        boolean plin = detector.isFull();
        if (plin) {
            // 4 bile detectate: oprim intake-ul si il punem in reverse ca sa nu mai intre bile
            intake.intake_reverse(ColectorPolenAuto.INTAKE_RPM);
        }
        return plin;
    }

    private void pornesteCautarea() {
        colector.start(pozitie(), bileVizual);
        cautaDeS = 0;
    }

    // ---------------------------------------------------------------- state machine

    private void statePathUpdate() {
        // global: aproape de final -> parcam (LEAVE + PARK = puncte sigure)
        if (pathState != PathState.PARKING && pathState != PathState.DONE
                && timpRamas() < REZERVA_PARCARE_S) {
            if (alimentare) { intake.afterShoot(); alimentare = false; }
            mergiLaParcare();
        }
        // global: nu mai strangem; aruncam daca avem ceva, altfel parcam
        if (stareDeStrangere() && timpRamas() < OPRESTE_STRANGERE_S) {
            boolean avem = detector.isFull() || bileVizual > 0
                    || (colector != null && colector.getBilePrinse() > 0);
            if (colector != null) colector.stop();
            intake.stop();
            intake.stopTransfer();
            if (avem) setPathState(PathState.DRIVE_TO_SHOOT);
            else mergiLaParcare();
        }

        switch (pathState) {

            case PREPARE_SHOOTER:
                pornesteShooter();
                follower.follow(driveShootPreload);
                setPathState(PathState.SHOOT_PRELOAD);
                break;

            case SHOOT_PRELOAD:
                if (arunca()) {
                    esecuri = 0;
                    bileVizual = 0;
                    detector.rearm();
                    if (strangePolen) setPathState(PathState.DRIVE_TO_GARDEN);
                    else setPathState(PathState.FALLBACK_PATH);   // fara Limelight: drumuri fixe
                }
                break;

            case DRIVE_TO_GARDEN:
                if (!stateEntered) {
                    opresteShooter();
                    follower.follow(drumSpre(new Pose(CAUTA_X, CAUTA_Y, Math.toRadians(CAUTA_HEADING_DEG))));
                    stateEntered = true;
                }
                if (!follower.isBusy()) setPathState(PathState.SEARCH);
                break;

            // ---------------- cautare cu Limelight
            case SEARCH: {
                if (!stateEntered) {
                    if (colector == null || llPierdut()) { setPathState(PathState.FALLBACK_PATH); break; }
                    pornesteCautarea();
                    stateEntered = true;
                }
                colector.update(pozitie());
                follower.manual(colector.getForward(), colector.getStrafe(), colector.getTurn());
                bileVizual = colector.getBilePrinse();

                if (intakePlin() || colector.gata()) {       // curent constant ridicat (sau 4 bile vazute)
                    setPathState(PathState.DRIVE_TO_SHOOT);
                    break;
                }
                if (llPierdut()) { setPathState(PathState.FALLBACK_PATH); break; }

                // cat timp avem tinta / nu cautam in gol, ceasul de "nimic vazut" se reseteaza
                if (colector.getStare() != ColectorPolenAuto.Stare.CAUTA || colector.areTinta()) {
                    cautaDeS = pathTimer.seconds();
                    if (colector.areTinta()) esecuri = 0;
                } else if (pathTimer.seconds() - cautaDeS > SEARCH_TIMEOUT_S) {
                    colector.stop();
                    setPathState(PathState.NUDGE);
                }
                break;
            }

            // ---------------- scuturare: inainte/inapoi + rotire, apoi re-verificam Limelight
            case NUDGE: {
                double t = pathTimer.seconds();
                boolean prima = t < NUDGE_S / 2.0;
                follower.manual(prima ? NUDGE_INAINTE : -NUDGE_INAINTE, 0, prima ? NUDGE_ROTIRE : -NUDGE_ROTIRE);
                limelight.update();

                if (intakePlin()) { follower.manual(0, 0, 0); setPathState(PathState.DRIVE_TO_SHOOT); break; }
                if (llPierdut()) { follower.manual(0, 0, 0); setPathState(PathState.FALLBACK_PATH); break; }

                if (limelight.areBila()) {                   // am gasit ceva: reluam cautarea
                    follower.manual(0, 0, 0);
                    setPathState(PathState.SEARCH);
                } else if (t >= NUDGE_S) {                   // nici scuturarea nu a ajutat
                    follower.manual(0, 0, 0);
                    esecuri++;
                    if (esecuri >= MAX_ESECURI) setPathState(PathState.FALLBACK_PATH);
                    else setPathState(PathState.SEARCH);
                }
                break;
            }

            // ---------------- drumuri fixe, intake pornit (strangere oarba)
            case FALLBACK_PATH:
                if (!stateEntered) {
                    opresteShooter();
                    if (colector != null) colector.stop();
                    if (FALLBACK_WAYPOINTS.length == 0) { mergiLaParcare(); break; }
                    follower.follow(drumSpre(FALLBACK_WAYPOINTS[fallbackIdx % FALLBACK_WAYPOINTS.length]));
                    stateEntered = true;
                }
                if (intakePlin()) {
                    esecuri = 0;
                    setPathState(PathState.DRIVE_TO_SHOOT);
                } else if (!follower.isBusy()) {
                    fallbackIdx++;
                    esecuri = 0;
                    if (strangePolen && !llPierdut()) setPathState(PathState.SEARCH);
                    else setPathState(PathState.FALLBACK_PATH);   // fara vedere: urmatorul drum
                }
                break;

            // ---------------- aruncare
            case DRIVE_TO_SHOOT:
                if (!stateEntered) {
                    if (colector != null) colector.stop();
                    intake.stop();
                    intake.stopTransfer();
                    follower.follow(drumSpre(shootPose));
                    stateEntered = true;
                }
                if (follower.remainingDistance() < DIST_PORNIRE_SHOOTER_IN) pornesteShooter();
                if (!follower.isBusy()) {
                    pornesteShooter();
                    setPathState(PathState.SHOOT);
                }
                break;

            case SHOOT:
                if (arunca()) {
                    detector.rearm();
                    bileVizual = 0;
                    esecuri = 0;
                    if (timpRamas() < MIN_CICLU_NOU_S) mergiLaParcare();
                    else setPathState(strangePolen ? PathState.DRIVE_TO_GARDEN : PathState.FALLBACK_PATH);
                }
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

    // ---------------------------------------------------------------- OpMode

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

        turela = new turelaodometrieNew(hardwareMap);
        turela.setZeroAici();
        SharedAutoData.turretZeroDeg = turela.getEncoderZeroDeg();
        SharedAutoData.hasTurretZero = true;
        turela.setPoseProvider(new turelaodometrieNew.PoseProvider() {
            @Override public boolean isReady() {
                return localization != null && localization.getPose() != null;
            }
            @Override public double getHeadingRad() { return localization.getHeadingRad(); }
            @Override public double getX() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return (p != null) ? p.x() : 0.0;
            }
            @Override public double getY() {
                Pose p = (localization != null) ? localization.getPose() : null;
                return (p != null) ? p.y() : 0.0;
            }
        });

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
        shooter.enableAutoAngle(true);
        turela.init();
        buildPaths();

        stateEntered = false;
        savedPoseToShared = false;
        turela.disableSearchOdometrie();

        localization.update();
        updateShooterFromPose();

        telemetry.addLine("AutoBioBuzzCurent init OK" + (strangePolen ? " + Limelight" : " (fara Limelight -> drumuri fixe)"));
        telemetry.update();
    }

    @Override
    public void init_loop() {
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
        // follower.update() actualizeaza si localizarea; PedroLocalization doar citeste pose-ul
        follower.update();
        if (localization != null) localization.update();

        updateShooterFromPose();
        turela.loop();

        statePathUpdate();

        shooter.read();
        shooter.update();
        shooter.write();

        Pose p = pozitie();
        telemetry.addData("state", pathState);
        telemetry.addData("timp ramas", "%.1f", timpRamas());
        telemetry.addData("x / y / heading", "%.1f / %.1f / %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("transfer A brut / filtrat", "%.2f / %.2f (prag %.1f)", ampsBrut, detector.getFiltered(), FULL_AMPS);
        telemetry.addData("robot plin (4 bile)", detector.isFull());
        telemetry.addData("esecuri / fallback idx", esecuri + " / " + fallbackIdx);
        telemetry.addData("LL cicluri fara semnal", limelight != null ? limelight.getCicluriFaraLL() : -1);
        if (colector != null) {
            telemetry.addData("colector", colector.getStare());
            telemetry.addData("bile vazute", colector.getBilePrinse());
        }
        telemetry.addData("targetRPM", "%.0f", calcRPM.getRPM());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
        savePoseToSharedOnce();
    }
}
