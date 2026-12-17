package autotune;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import hardwareParts.Sasiu;

/**
 * Drivetrain wheel-velocity PIDF (SDK RUN_USING_ENCODER loop on the hub), used by Sasiu VELOCITY_MODE.
 *
 * FLOOR_MODE (default): robot on the field floor at one end of a clear lane, facing along it, ~2.5 m free ahead. Every
 * motion is a short burst, alternating forward / backward so the robot ends where it started (it never goes behind the start).
 * Blocks mode (FLOOR_MODE=false): robot on blocks, wheels free; runs the wheels at full power.
 *
 * 0. Probe: each wheel alone, low power: encoder must move in the forward direction (catches dead / reversed
 *    encoders and miswired motors before anything fast happens).
 * 1. All four wheels at full power -> max ticks/s per wheel; wheels must agree within 25 % of the median.
 * 2. Per-wheel F = 32767/max, P = pFrac*F, I = iFrac*P. Steps at 40/70/90/40 % of the slowest wheel's max,
 *    all wheels together; greedy refinement of pFrac. A candidate that fails never beats one that passes.
 */
//@Disabled
public class DriveVelocityTune extends TuneProcedure {

    public static double MAX_OVERSHOOT_FRAC = 0.07;
    public static double MAX_SS_FRAC = 0.05;
    public static double MAX_SPREAD = 0.25;      // wheel max vs median
    public static double PROBE_POWER = 0.25;
    public static double PROBE_MIN_TPS = 60;
    public static double MAX_CMD_FRAC = 0.9;     // full stick = 90 % of the slowest wheel
    public static int BUDGET = 10;

    /** true = tune on the field floor (wheels loaded) with short alternating forward/back bursts; false = robot on blocks. */
    public static boolean FLOOR_MODE = true;
    /** Length of each velocity step on the floor (s). */
    public static double FLOOR_SEG_S = 0.55;
    /** Wheel-encoder ticks per metre of travel (0 = unknown: travel is then bounded by time only). */
    public static double FLOOR_TICKS_PER_M = 0;
    /** Abort if the robot is farther than this from where the floor tune started, counting the distance it still needs to stop
     *  (needs FLOOR_TICKS_PER_M). */
    public static double FLOOR_MAX_TRAVEL_M = 2.2;
    /** Assumed stopping time used to add coasting distance to the guard. */
    public static double FLOOR_STOP_S = 0.5;
    /** false = the drive motors' encoder ports carry the odometry pods (our robot): this tune is meaningless and refuses to run. */
    public static boolean DRIVE_MOTOR_ENCODERS = false;
    private static final int SMOOTH = 3;
    private static final double FAIL_PENALTY = 100;
    private static final String[] NAMES = {"leftFront", "leftRear", "rightFront", "rightRear"};

    private Sasiu sasiu;
    private DcMotorEx[] w;
    private final PIDFCoefficients[] original = new PIDFCoefficients[4];
    private boolean passed = false;
    private int[] runStart;
    private double segS = 0.55;

    @Override public String name() { return "Drive velocity"; }
    @Override public String section() { return GainStore.DRIVE_VEL; }

    @Override public String[] checklist() {
        if (FLOOR_MODE) {
            return new String[]{"ROBOT ON THE FIELD FLOOR at ONE END of the lane, back ~0.5 m from the wall, facing the far end",
                    "2.5 m of clear floor AHEAD (it drives forward ~1.5-2 m and comes back to the start)",
                    "It drives back and forth by itself: keep people and game elements out of the lane",
                    "Charged battery (>= 12.3 V)", "Takes ~1.5 min"};
        }
        return new String[]{"ROBOT ON BLOCKS: all 4 wheels off the ground and free to spin",
                "Nothing near the wheels", "Takes ~1 min"};
    }

    @Override protected void setup(HardwareMap hw) {
        sasiu = new Sasiu(hw, telemetry);
        w = new DcMotorEx[]{(DcMotorEx) sasiu.leftFront, (DcMotorEx) sasiu.leftRear,
                (DcMotorEx) sasiu.rightFront, (DcMotorEx) sasiu.rightRear};
        for (int k = 0; k < 4; k++) {
            PIDFCoefficients c = w[k].getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            original[k] = new PIDFCoefficients(c.p, c.i, c.d, c.f);
        }
    }

    @Override protected void stopHardware() {
        for (DcMotorEx m : w) { m.setVelocity(0); m.setPower(0); }
        if (!passed) {
            // write the hub's own original values back explicitly (never leave a failed candidate on the hub)
            for (int k = 0; k < 4; k++) {
                try { w[k].setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original[k]); }
                catch (RuntimeException ignored) { }
            }
        }
        for (DcMotorEx m : w) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override protected Result run() throws InterruptedException {
        Result r = new Result();
        require(DRIVE_MOTOR_ENCODERS, "drive motors have no own encoders (odometry pods are plugged into their ports): "
                + "wheel velocity PIDF cannot work on this robot; leave Sasiu.VELOCITY_MODE = false");

        // ---------------------------------------------------------- 0. per-wheel probe
        status("0/3 probing each wheel");
        for (DcMotorEx m : w) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (int k = 0; k < 4; k++) {
            List<Double> tl = new ArrayList<>(), vl = new ArrayList<>();
            double ts = now();
            while (now() - ts < 0.8) {
                checkActive();
                w[k].setPower(PROBE_POWER * voltageScale());
                tl.add(now() - ts); vl.add(w[k].getVelocity());
                log.put("tps", vl.get(vl.size() - 1)).send("probe" + k);
            }
            w[k].setPower(0);
            double v = SysId.mean(SysId.window(SysId.toArray(tl), SysId.toArray(vl), 0.5, 0.8));
            require(Math.abs(v) >= PROBE_MIN_TPS, NAMES[k] + " encoder reads ~0 while the motor is powered: check its encoder cable / motor port");
            require(v > 0, NAMES[k] + " encoder counts BACKWARDS at forward power: motor direction or encoder wiring is reversed");
            r.info.put("probe_" + NAMES[k], v);
            pause(0.4);
        }

        final double[] max = new double[4];
        runStart = positions();
        segS = FLOOR_SEG_S;
        require(!FLOOR_MODE || FLOOR_SEG_S >= 0.3, "FLOOR_SEG_S must be >= 0.3 s");
        require(!FLOOR_MODE || FLOOR_TICKS_PER_M > 0,
                "FLOOR_MODE needs FLOOR_TICKS_PER_M > 0 (travel guard would be disabled). Set it in Dashboard or use blocks mode.");
        if (FLOOR_MODE) measureMaxFloor(max, r);
        else measureMaxBlocks(max, r);
        double[] sorted = max.clone();
        Arrays.sort(sorted);
        double median = 0.5 * (sorted[1] + sorted[2]);
        for (int k = 0; k < 4; k++) {
            require(max[k] > 100, NAMES[k] + " max speed ~0 at full power");
            require(Math.abs(max[k] - median) <= MAX_SPREAD * median,
                    String.format("%s max speed %.0f tps is far from the other wheels (median %.0f): check wiring, a dragging wheel or a wrong motor",
                            NAMES[k], max[k], median));
            r.info.put("maxTps_" + NAMES[k], max[k]);
        }
        final double minMax = sorted[0];
        r.info.put("voltageAtMax", voltage());
        pause(1.2);
        return refineAndFinish(r, max, minMax);
    }

    // ------------------------------------------------------------------ phase 1 variants

    private void measureMaxBlocks(double[] max, Result r) {
        status("1/3 measuring max speed");
        List<Double> tl = new ArrayList<>();
        List<List<Double>> vl = new ArrayList<>();
        for (int k = 0; k < 4; k++) vl.add(new ArrayList<Double>());
        double ts = now();
        while (now() - ts < 2.5) {
            checkActive();
            for (DcMotorEx m : w) m.setPower(1.0);
            tl.add(now() - ts);
            for (int k = 0; k < 4; k++) vl.get(k).add(w[k].getVelocity());
            log.put("lf", vl.get(0).get(vl.get(0).size() - 1)).put("rf", vl.get(2).get(vl.get(2).size() - 1)).send("max");
        }
        for (DcMotorEx m : w) m.setPower(0);
        double[] t = SysId.toArray(tl);
        for (int k = 0; k < 4; k++) max[k] = SysId.mean(SysId.window(t, SysId.toArray(vl.get(k)), 1.8, 2.5));
    }

    /**
     * Floor: two power levels, each run forward then backward (net travel ~0), steady-state speed per wheel at each;
     * a straight line v = a*u + b is extrapolated to u = 1 (12 V-normalised). Forward and backward are averaged.
     */
    private void measureMaxFloor(double[] max, Result r) {
        status("1/3 measuring max speed (floor)");
        final double[] levels = {0.4, 0.7};
        final double burst = 1.1;
        double[][] v = new double[2][4];
        for (int li = 0; li < 2; li++) {
            for (int dir = 1; dir >= -1; dir -= 2) {
                List<Double> tl = new ArrayList<>();
                List<List<Double>> vl = new ArrayList<>();
                for (int k = 0; k < 4; k++) vl.add(new ArrayList<Double>());
                double ts = now();
                while (now() - ts < burst) {
                    checkActive();
                    travelGuard();
                    for (DcMotorEx m : w) m.setPower(dir * levels[li] * voltageScale());
                    tl.add(now() - ts);
                    for (int k = 0; k < 4; k++) vl.get(k).add(w[k].getVelocity());
                }
                for (DcMotorEx m : w) m.setPower(0);
                double[] t = SysId.toArray(tl);
                for (int k = 0; k < 4; k++)
                    v[li][k] += 0.5 * dir * SysId.mean(SysId.window(t, SysId.toArray(vl.get(k)), 0.65, burst));
                pause(0.7);
            }
        }
        for (int k = 0; k < 4; k++) {
            double a = (v[1][k] - v[0][k]) / (levels[1] - levels[0]);
            double b = v[0][k] - a * levels[0];
            require(a > 0, NAMES[k] + ": speed does not increase with power (encoder/motor problem)");
            max[k] = a + b;
            r.info.put("slope_" + NAMES[k], a);
            r.info.put("offset_" + NAMES[k], b);
        }
    }

    private int[] positions() {
        int[] p = new int[4];
        for (int k = 0; k < 4; k++) p[k] = w[k].getCurrentPosition();
        return p;
    }

    /** Aborts when robot offset from the run start plus its stopping distance exceeds FLOOR_MAX_TRAVEL_M (needs FLOOR_TICKS_PER_M). */
    private void travelGuard() {
        if (!FLOOR_MODE || FLOOR_TICKS_PER_M <= 0 || runStart == null) return;
        double pos = 0, vel = 0;
        for (int k = 0; k < 4; k++) {
            pos += w[k].getCurrentPosition() - runStart[k];
            vel += w[k].getVelocity();
        }
        pos /= 4.0 * FLOOR_TICKS_PER_M;
        vel /= 4.0 * FLOOR_TICKS_PER_M;
        // stopping distance only counts when moving away from the start
        double reach = Math.abs(pos) + Math.max(0, Math.signum(pos) * vel) * FLOOR_STOP_S;
        if (reach > FLOOR_MAX_TRAVEL_M)
            throw new Abort(String.format("robot %.2f m from its start (+stopping distance %.2f m) > limit %.2f m",
                    pos, reach - Math.abs(pos), FLOOR_MAX_TRAVEL_M));
    }

    private Result refineAndFinish(Result r, final double[] max, final double minMax) throws InterruptedException {
        // ---------------------------------------------------------- 2. refine
        if (FLOOR_MODE && FLOOR_TICKS_PER_M > 0) {
            double vmax = minMax / FLOOR_TICKS_PER_M;            // m/s at full power
            double fit = FLOOR_MAX_TRAVEL_M / (vmax * (0.4 + 0.9 + 0.4) + 1e-9) * 0.9;
            segS = Math.min(FLOOR_SEG_S, fit);
            r.info.put("floorSegS", segS);
            r.info.put("fullSpeedMps", vmax);
            require(segS >= 0.3, String.format("robot too fast for the lane (%.1f m/s at full power): shorten steps impossible; use blocks mode", vmax));
        }
        status("2/3 velocity steps + refinement");
        for (DcMotorEx m : w) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        final double[] f = new double[4];
        for (int k = 0; k < 4; k++) f[k] = GainDesign.sdkVelocity(max[k]).f;
        Refiner.Outcome best = Refiner.refine(
                new double[]{0.3, 0.1}, new double[]{1.5, 1.5}, new double[]{0.67, 0.67},
                new double[]{0.02, 0.02}, new double[]{2.0, 1.0}, BUDGET,
                p -> evaluate(p[0], p[1], f, minMax));

        double pFrac = best.params[0];
        r.gains.put("pFrac", pFrac);
        r.gains.put("iFrac", best.params[1]);
        r.gains.put("fLF", f[0]);
        r.gains.put("fLR", f[1]);
        r.gains.put("fRF", f[2]);
        r.gains.put("fRR", f[3]);
        r.gains.put("driveMaxTps", MAX_CMD_FRAC * minMax);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = best.eval.summary;
        status("3/3 done");
        return r;
    }

    private static double[] smooth(double[] y) {
        double[] o = new double[y.length];
        for (int i = 0; i < y.length; i++) {
            int a = Math.max(0, i - SMOOTH + 1);
            double s = 0;
            for (int j = a; j <= i; j++) s += y[j];
            o[i] = s / (i - a + 1);
        }
        return o;
    }

    private Refiner.Eval evaluate(double pFrac, double iFrac, double[] f, double minMax) throws InterruptedException {
        for (int k = 0; k < 4; k++) {
            double p = pFrac * f[k];
            w[k].setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, iFrac * p, 0, f[k]));
        }
        if (FLOOR_MODE) return evaluateFloor(pFrac, iFrac, minMax);
        double[] targets = {0.4 * minMax, 0.7 * minMax, 0.9 * minMax, 0.4 * minMax};
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double worstOs = 0, worstSs = 0;
        for (double target : targets) {
            List<Double> tl = new ArrayList<>();
            List<List<Double>> vl = new ArrayList<>();
            for (int k = 0; k < 4; k++) vl.add(new ArrayList<Double>());
            double[] y0 = new double[4];
            for (int k = 0; k < 4; k++) y0[k] = w[k].getVelocity();
            double ts = now();
            for (DcMotorEx m : w) m.setVelocity(target);
            while (now() - ts < 1.2) {
                checkActive();
                tl.add(now() - ts);
                for (int k = 0; k < 4; k++) vl.get(k).add(w[k].getVelocity());
                log.put("lf", vl.get(0).get(vl.get(0).size() - 1)).put("target", target).put("pFrac", pFrac).send("verify");
            }
            double[] t = SysId.toArray(tl);
            for (int k = 0; k < 4; k++) {
                double[] y = smooth(SysId.toArray(vl.get(k)));
                SysId.StepMetrics m = SysId.stepMetrics(t, y, y0[k], target, 0.05 * target);
                e.cost += (Double.isNaN(m.timeToBand) ? 2 : m.timeToBand) + 2 * m.overshoot / target
                        + 5 * m.steadyStateError / target;
                if (m.overshoot > MAX_OVERSHOOT_FRAC * target) { e.pass = false; why.append(NAMES[k]).append(" overshoot; "); }
                if (m.steadyStateError > MAX_SS_FRAC * target) { e.pass = false; why.append(NAMES[k]).append(" SS error; "); }
                worstOs = Math.max(worstOs, 100 * m.overshoot / target);
                worstSs = Math.max(worstSs, 100 * m.steadyStateError / target);
            }
        }
        for (DcMotorEx m : w) m.setVelocity(0);
        pause(0.6);
        e.summary = String.format("pFrac=%.3f iFrac=%.3f worst overshoot %.1f%% worst SS error %.1f%%",
                pFrac, iFrac, worstOs, worstSs);
        if (!e.pass) { e.cost += FAIL_PENALTY; e.summary = why + e.summary; }
        status(String.format("eval cost=%.2f %s", e.cost, e.pass ? "PASS" : "fail"));
        return e;
    }

    /** Floor evaluation: rest -> 40 % -> 90 % -> 40 % forward, stop, then the same backward. */
    private Refiner.Eval evaluateFloor(double pFrac, double iFrac, double minMax) throws InterruptedException {
        double[] seq = {0.4 * minMax, 0.9 * minMax, 0.4 * minMax};
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double worstOs = 0, worstSs = 0;
        for (int dir = 1; dir >= -1; dir -= 2) {
            for (double target : seq) {
                List<Double> tl = new ArrayList<>();
                List<List<Double>> vl = new ArrayList<>();
                for (int k = 0; k < 4; k++) vl.add(new ArrayList<Double>());
                double[] y0 = new double[4];
                for (int k = 0; k < 4; k++) y0[k] = dir * w[k].getVelocity();
                double ts = now();
                for (DcMotorEx m : w) m.setVelocity(dir * target);
                while (now() - ts < segS) {
                    checkActive();
                    travelGuard();
                    tl.add(now() - ts);
                    for (int k = 0; k < 4; k++) vl.get(k).add(dir * w[k].getVelocity());
                    log.put("lf", vl.get(0).get(vl.get(0).size() - 1)).put("target", dir * target).put("pFrac", pFrac).send("verify");
                }
                double[] t = SysId.toArray(tl);
                require(t.length >= 12, "control loop too slow for floor mode (fewer than 12 samples per step)");
                for (int k = 0; k < 4; k++) {
                    double[] y = smooth(SysId.toArray(vl.get(k)));
                    double endV = SysId.mean(SysId.window(t, y, 0.75 * segS, segS));
                    require(endV > 0.05 * target, NAMES[k] + " stopped responding during a step (encoder or motor failure)");
                    SysId.StepMetrics m = SysId.stepMetrics(t, y, y0[k], target, 0.05 * target);
                    e.cost += (Double.isNaN(m.timeToBand) ? 2 : m.timeToBand) + 2 * m.overshoot / target
                            + 5 * m.steadyStateError / target;
                    if (m.overshoot > MAX_OVERSHOOT_FRAC * target) { e.pass = false; why.append(NAMES[k]).append(" overshoot; "); }
                    if (m.steadyStateError > MAX_SS_FRAC * target) { e.pass = false; why.append(NAMES[k]).append(" SS error; "); }
                    worstOs = Math.max(worstOs, 100 * m.overshoot / target);
                    worstSs = Math.max(worstSs, 100 * m.steadyStateError / target);
                }
            }
            for (DcMotorEx m : w) m.setVelocity(0);
            pause(0.8);   // let the robot stop before reversing
        }
        e.summary = String.format("pFrac=%.3f iFrac=%.3f worst overshoot %.1f%% worst SS error %.1f%%",
                pFrac, iFrac, worstOs, worstSs);
        if (!e.pass) { e.cost += FAIL_PENALTY; e.summary = why + e.summary; }
        status(String.format("eval cost=%.2f %s", e.cost, e.pass ? "PASS" : "fail"));
        return e;
    }
}
