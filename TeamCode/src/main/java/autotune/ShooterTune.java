package autotune;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.ShooterPSV;

/**
 * Flywheel auto-calibration for {@link ShooterPSV} (two motors on the same flywheel, always driven with the
 * same power; speed is read from the master encoder, "motorShooterMaster").
 *
 * 0. Each motor alone, briefly  -> both turn the wheel the same way (too weak alone = warning only)
 * 1. Quasi-static power steps  -> kS, kV   (u*V/12 = kS + kV*rpm)
 * 2. Open-loop step            -> time constant tau, speed noise
 * 3. Model-based design        -> kP, VEL_ALPHA (GainDesign.flywheel)
 * 4. Closed-loop steps with the real ShooterPSV code, greedy refinement of kP (+kI if steady-state error)
 */
public class ShooterTune extends TuneProcedure {

    /** Highest first: the wheel is already turning at the low powers, so static friction does not hide those points. */
    public static double[] QS_POWERS = {0.95, 0.85, 0.75, 0.65, 0.55, 0.45, 0.35, 0.25, 0.15};
    /** Below this R2 the fit gets a warning (friction not constant); the closed-loop test decides if the gains are good. */
    public static double MIN_FIT_R2 = 0.95;
    /**
     * Single-motor check: the power ramps from CHECK_POWER to CHECK_MAX_POWER in CHECK_TIME seconds and stops as
     * soon as the wheel passes CHECK_MIN_RPM, so a tight mechanism simply gets more power.
     */
    public static double CHECK_POWER = 0.3;
    public static double CHECK_MAX_POWER = 0.85;
    public static double CHECK_TIME = 2.5;
    public static double CHECK_MIN_RPM = 200;
    /** Turning backwards faster than this (rpm) aborts: the motors would fight each other. */
    public static double CHECK_BACKWARDS_RPM = 100;
    public static double STEP_POWER = 0.7;
    public static double STEP_TIME = 3.0;
    public static double BAND_RPM = 100;          // same as ShooterPSV "ready" threshold
    public static double MAX_OVERSHOOT_FRAC = 0.07;
    public static double MAX_SS_RPM = 30;
    /** Power variation allowed at steady speed. Looser than a clean encoder needs; MIN_IN_BAND checks the actual speed. */
    public static double MAX_POWER_NOISE = 0.08;
    /** Minimum share of the time, from IN_BAND_FROM_S after a step, with the speed within BAND_RPM of the target. */
    public static double MIN_IN_BAND = 0.90;
    public static double IN_BAND_FROM_S = 0.8;
    public static int BUDGET = 7;
    /** Extra evaluations for the joint kP + kI refinement (runs only if P alone does not pass). */
    public static int KI_BUDGET = 8;
    /** Length of each scored step (s): the steady-state error is measured on the end of it, so the wheel must have settled. */
    public static double STEP_S = 3.0;
    private static final double FAIL_PENALTY = 100;

    private ShooterPSV shooter;
    private double oS, oV, oP, oI, oAlpha;
    private boolean passed = false;
    /** Problems from the single-motor check that do not stop the run; shown with the final message. */
    private String warnings = "";

    @Override public String name() { return "Shooter flywheel"; }
    @Override public String section() { return GainStore.SHOOTER; }

    @Override public String[] checklist() {
        return new String[]{
                "NO balls in the shooter / transfer",
                "Flywheel free to spin, hands and cables clear",
                "Battery charged (>12.5 V ideal)",
                "Takes ~90 s"};
    }

    @Override protected void setup(HardwareMap hw) {
        shooter = new ShooterPSV(hw, telemetry, null);
        oS = ShooterPSV.kS; oV = ShooterPSV.kV; oP = ShooterPSV.kP; oI = ShooterPSV.kI; oAlpha = ShooterPSV.VEL_ALPHA;
    }

    @Override protected void stopHardware() {
        shooter.off(); // cuts both motors
        if (!passed || !ShooterPSV.USE_SAVED_GAINS) { // back to the gains from before the run
            ShooterPSV.kS = oS; ShooterPSV.kV = oV; ShooterPSV.kP = oP; ShooterPSV.kI = oI; ShooterPSV.VEL_ALPHA = oAlpha;
        }
    }

    private double rpm() {
        return shooter.getCleanRPM();
    }

    /** Speed from the second motor's own encoder (0 if it has no cable): only logged, to compare with the master. */
    private double rpm2() {
        return shooter.motorShooter.getVelocity() / ShooterPSV.MOTOR_TICKS_PER_REV * 60.0;
    }

    private static double median(double[] v) {
        double[] s = v.clone();
        java.util.Arrays.sort(s);
        return s.length == 0 ? 0 : s[s.length / 2];
    }

    private void coastDown(double timeout) {
        shooter.setMotorPower(0);
        double end = now() + timeout;
        while (now() < end && Math.abs(rpm()) > 40) {
            checkActive();
            log.put("rpm", rpm()).send("coast");
        }
    }

    /**
     * Spins the wheel with one motor while the other is disabled. A reversed motor aborts (it would fight the good
     * one). A motor that cannot turn the wheel alone is only a warning: on a tight mechanism the two together may
     * still do it, and the quasi-static test aborts anyway if they do not.
     */
    private double checkMotor(DcMotorEx driven, DcMotorEx idle, String motorName) {
        coastDown(6);
        double w = 0, idleRpm = 0;
        // raw power: in RUN_USING_ENCODER setPower() is a speed target, not a power
        DcMotor.RunMode oldMode = driven.getMode();
        driven.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        idle.setMotorDisable();
        try {
            double tStart = now(), t = 0;
            while (t < CHECK_TIME && w < CHECK_MIN_RPM && w > -CHECK_MIN_RPM) {
                checkActive();
                double u = CHECK_POWER + (CHECK_MAX_POWER - CHECK_POWER) * t / CHECK_TIME;
                driven.setPower(Math.min(1.0, u * voltageScale()));
                w = rpm();
                log.put("rpm", w).put("uEff", u).send("check_" + motorName);
                t = now() - tStart;
            }
            // the other encoder, if it has a cable: tells "wheel stuck" from "master encoder not reading"
            idleRpm = idle.getVelocity() / ShooterPSV.MOTOR_TICKS_PER_REV * 60.0;
        } finally {
            driven.setPower(0);
            driven.setMode(oldMode);
            idle.setMotorEnable();
        }
        require(w > -CHECK_BACKWARDS_RPM, String.format(
                "%s alone turns the wheel backwards (%.0f rpm) - fix its direction in ShooterPSV", motorName, w));
        if (w < CHECK_MIN_RPM) {
            warnings += String.format("WARNING: %s alone reached only %.0f rpm (other motor's encoder %.0f) - tight "
                    + "mechanism, power cable, or motorShooterMaster encoder; ", motorName, w, idleRpm);
            status(warnings);
        }
        return w;
    }

    @Override protected Result run() throws InterruptedException {
        Result r = new Result();
        shooter.off();
        // the hub velocity PID on the master would add its own power and hide the real kS/kV
        shooter.useRawPower();

        // ---------------------------------------------------------- 0. both motors, one at a time
        status("0/4 checking each motor alone");
        r.info.put("motorShooterMasterAloneRpm", checkMotor(shooter.motorShooterMaster, shooter.motorShooter, "motorShooterMaster"));
        r.info.put("motorShooterAloneRpm", checkMotor(shooter.motorShooter, shooter.motorShooterMaster, "motorShooter"));

        // ---------------------------------------------------------- 1. quasi-static
        status("1/4 quasi-static power steps");
        coastDown(6);
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
        double seenMin = Double.POSITIVE_INFINITY, seenMax = Double.NEGATIVE_INFINITY;
        for (double uNorm : QS_POWERS) {
            double tStart = now();
            List<Double> tw = new ArrayList<>(), rw = new ArrayList<>(), uw = new ArrayList<>();
            while (true) {
                checkActive();
                double v = voltage();
                double cmd = Math.min(1.0, uNorm * SysId.NOMINAL_VOLTAGE / v);
                shooter.setMotorPower(cmd);
                double w = rpm(), t = now() - tStart;
                seenMin = Math.min(seenMin, w); seenMax = Math.max(seenMax, w);
                tw.add(t); rw.add(w); uw.add(cmd * v / SysId.NOMINAL_VOLTAGE);
                log.put("rpm", w).put("uEff", cmd * v / 12).put("volt", v)
                        .put("sensorRpm", shooter.getRPM()).put("rpm2", rpm2()).send("quasistatic");
                if (t > 3.0) break;
                if (t > 0.8) {
                    double[] T = SysId.toArray(tw), R = SysId.toArray(rw);
                    double a = SysId.mean(SysId.window(T, R, t - 0.25, t));
                    double b = SysId.mean(SysId.window(T, R, t - 0.5, t - 0.25));
                    if (Math.abs(a - b) < Math.max(15, 0.005 * a)) break;
                }
            }
            double[] T = SysId.toArray(tw);
            double tEnd = T[T.length - 1];
            double wAvg = median(SysId.window(T, SysId.toArray(rw), tEnd - 0.3, tEnd));
            double uAvg = SysId.mean(SysId.window(T, SysId.toArray(uw), tEnd - 0.3, tEnd));
            if (wAvg > 100) { xs.add(wAvg); ys.add(uAvg); }
        }
        shooter.setMotorPower(0);
        require(xs.size() >= 3, warnings + String.format(
                "flywheel barely moved (measured rpm min %.0f / max %.0f, good steps %d/%d) - "
                        + "negative = encoder sign inverted, ~0 = encoder cable/port or ticks/rev",
                seenMin, seenMax, xs.size(), QS_POWERS.length));
        double[] fit = SysId.linearFit(SysId.toArray(xs), SysId.toArray(ys));
        double kS = fit[0], kVrpm = fit[1], r2 = fit[2];
        require(kVrpm > 0, "speed does not increase with power - encoder cable or direction wrong");
        if (r2 < MIN_FIT_R2) warnings += String.format("WARNING: friction not constant (fit R2=%.3f); ", r2);
        if (kS < 0) { // negative friction is not physical: refit through the origin
            double sxy = 0, sxx = 0;
            for (int i = 0; i < xs.size(); i++) { sxy += xs.get(i) * ys.get(i); sxx += xs.get(i) * xs.get(i); }
            kS = 0;
            kVrpm = sxy / sxx;
        }
        double maxMeasured = 0;
        for (double x : xs) maxMeasured = Math.max(maxMeasured, x);
        r.info.put("maxMeasuredRpm", maxMeasured);
        r.info.put("qs_R2", r2);
        r.info.put("maxRpmAt12V", (1 - kS) / kVrpm);

        // ---------------------------------------------------------- 2. step test
        status("2/4 step response");
        coastDown(8);
        List<Double> tl = new ArrayList<>(), wl = new ArrayList<>();
        double w0 = rpm(), tStep = now();
        int samples = 0;
        while (now() - tStep < STEP_TIME) {
            checkActive();
            shooter.setMotorPower(Math.min(1.0, STEP_POWER * voltageScale()));
            double w = rpm();
            tl.add(now() - tStep); wl.add(w);
            samples++;
            log.put("rpm", w).send("step");
        }
        shooter.setMotorPower(0);
        double[] T = SysId.toArray(tl), W = SysId.toArray(wl);
        double loopDt = STEP_TIME / Math.max(1, samples);
        double[] tail = SysId.window(T, W, STEP_TIME - 0.6, STEP_TIME);
        double wFinal = median(tail), noise = SysId.std(tail);
        double tau = SysId.fitTimeConstant(T, W, w0, wFinal);
        r.info.put("tau_s", tau);
        r.info.put("noiseRpm", noise);
        r.info.put("loopDt_s", loopDt);
        r.info.put("modelVsStep", ((STEP_POWER - kS) / kVrpm) / wFinal);

        // ---------------------------------------------------------- 3. design
        GainDesign.Flywheel g = GainDesign.flywheel(kS, kVrpm, tau, noise, loopDt, ShooterPSV.MOTOR_MAX_RPM, 4.0);
        ShooterPSV.kS = g.kS;
        ShooterPSV.kV = g.kV;
        ShooterPSV.VEL_ALPHA = g.velAlpha;
        r.info.put("designKp", g.kP);

        // ---------------------------------------------------------- 4. verify + refine
        status("3/4 closed-loop verification + refinement");
        double reachable = 0.9 * ((voltage() / SysId.NOMINAL_VOLTAGE) - kS) / kVrpm;
        reachable = Math.min(reachable, 0.9 * maxMeasured); // the battery sags under load: trust the measured speed
        require(reachable > 500, String.format("Shooter top speed too low (%.0f rpm reachable): check battery / kS fit", reachable));
        final double top = ShooterPSV.maxRPM; // fixed by the team, not computed from the measured speed
        r.info.put("reachableRpm", reachable);
        if (top > maxMeasured) warnings += String.format(
                "WARNING: test speed %.0f rpm, but the wheel reached only %.0f rpm at %.0f%% power; ",
                top, maxMeasured, 100 * QS_POWERS[0]);
        r.info.put("testTopRpm", top);

        Refiner.Evaluator ev = p -> evaluate(p[0], p[1], top);
        Refiner.Outcome best = Refiner.refine(
                new double[]{g.kP, 0.0}, new double[]{1.4, 1}, new double[]{0.7, 1},
                new double[]{0.0, 0.0}, new double[]{20, 0}, BUDGET, ev);

        // integral only if P alone does not pass: refine kP and kI TOGETHER (the old code tried one kI value once).
        // The Refiner scales parameters multiplicatively, so kI must start from a non-zero design value.
        if (!best.eval.pass) {
            status("4/4 refining kP + kI together");
            double ki0 = GainDesign.flywheelKi(best.params[0], tau);
            if (ki0 <= 0) ki0 = 0.5 * best.params[0];
            Refiner.Outcome withI = Refiner.refine(
                    new double[]{best.params[0], ki0}, new double[]{1.3, 1.5}, new double[]{0.75, 0.6},
                    new double[]{0.0, 0.02 * ki0}, new double[]{20, 10 * ki0}, KI_BUDGET, ev);
            best.evaluations += withI.evaluations;
            if (withI.eval.cost < best.eval.cost) { best.params = withI.params; best.eval = withI.eval; }
        }

        ShooterPSV.kP = best.params[0];
        ShooterPSV.kI = best.params[1];
        r.gains.put("kS", g.kS);
        r.gains.put("kV", g.kV);
        r.gains.put("kP", best.params[0]);
        r.gains.put("kI", best.params[1]);
        r.gains.put("velAlpha", g.velAlpha);
        r.gains.put("rawPower", 1.0);
        r.info.put("encoderSpikes", (double) shooter.spikesRejected);
        if (shooter.spikesRejected > 50) warnings += String.format(
                "WARNING: %d false encoder readings ignored - check the motorShooterMaster encoder cable; ", shooter.spikesRejected);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = warnings + best.eval.summary;
        if (passed && !ShooterPSV.USE_SAVED_GAINS)
            r.message += "  >> NOT applied: copy the gains below into ShooterPSV (velAlpha = VEL_ALPHA)";
        return r;
    }

    /** Runs the real ShooterPSV controller through low -> mid -> top -> low and scores it. */
    private Refiner.Eval evaluate(double kP, double kI, double top) {
        ShooterPSV.kP = kP;
        ShooterPSV.kI = kI;
        double[] targets = {0.6 * top, 0.85 * top, top, 0.6 * top};
        double[] durations = {2.0, STEP_S, STEP_S, STEP_S};

        shooter.on();
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();

        double prevTarget = 0;
        for (int k = 0; k < targets.length; k++) {
            List<Double> tl = new ArrayList<>(), wl = new ArrayList<>(), pl = new ArrayList<>();
            shooter.setTargetRPM(targets[k]);
            double y0 = shooter.wheelVelocityRPM, ts = now();
            while (now() - ts < durations[k]) {
                checkActive();
                shooter.read();
                shooter.update();
                shooter.write();
                tl.add(now() - ts); wl.add(shooter.wheelVelocityRPM); pl.add(shooter.POWER);
                log.put("rpm", shooter.wheelVelocityRPM).put("rawRpm", shooter.rawVelocityRPM)
                        .put("target", targets[k]).put("power", shooter.POWER).put("kP", kP).put("kI", kI)
                        .put("sensorRpm", shooter.getRPM()).put("rpm2", rpm2())
                        .send("verify");
            }
            if (k == 0) { prevTarget = targets[k]; continue; } // spin-up, not scored

            double[] T = SysId.toArray(tl);
            SysId.StepMetrics m = SysId.stepMetrics(T, SysId.toArray(wl), y0, targets[k], BAND_RPM);
            double powerNoise = SysId.std(SysId.window(T, SysId.toArray(pl), 0.75 * durations[k], durations[k]));
            int settled = 0, inBand = 0;
            for (int i = 0; i < T.length; i++) {
                if (T[i] < IN_BAND_FROM_S) continue;
                settled++;
                if (Math.abs(wl.get(i) - targets[k]) < BAND_RPM) inBand++;
            }
            double inBandFrac = settled == 0 ? 0 : (double) inBand / settled;
            boolean up = targets[k] > prevTarget;
            prevTarget = targets[k];

            if (up) {
                e.cost += Double.isNaN(m.timeToBand) ? 5 : m.timeToBand;
                e.cost += 0.5 * m.overshoot / BAND_RPM;
                if (Double.isNaN(m.timeToBand)) { e.pass = false; why.append(String.format("never reached band @%.0f; ", targets[k])); }
                if (m.overshoot > MAX_OVERSHOOT_FRAC * targets[k])
                    { e.pass = false; why.append(String.format("overshoot %.0f rpm @%.0f; ", m.overshoot, targets[k])); }
            }
            e.cost += m.steadyStateError / BAND_RPM + 10 * Math.max(0, powerNoise - 0.03);
            if (m.steadyStateError > MAX_SS_RPM)
                { e.pass = false; why.append(String.format("SS error %.0f rpm @%.0f; ", m.steadyStateError, targets[k])); }
            if (powerNoise > MAX_POWER_NOISE)
                { e.pass = false; why.append(String.format("power chatter %.3f @%.0f; ", powerNoise, targets[k])); }
            e.cost += 5 * (1 - inBandFrac);
            if (inBandFrac < MIN_IN_BAND)
                { e.pass = false; why.append(String.format("in band only %.0f%% @%.0f; ", 100 * inBandFrac, targets[k])); }
            e.summary = String.format("kP=%.3f kI=%.3f last step: %s", kP, kI, m);
        }
        shooter.off();
        // a failing candidate must never beat a passing one just because its cost is a bit lower
        if (!e.pass) { e.cost += FAIL_PENALTY; e.summary = why + e.summary; }
        status(String.format("eval kP=%.3f kI=%.3f cost=%.2f %s", kP, kI, e.cost, e.pass ? "PASS" : "fail"));
        return e;
    }
}
