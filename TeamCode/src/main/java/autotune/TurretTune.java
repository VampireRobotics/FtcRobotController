package autotune;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.turelaodometrieNew;

/**
 * Turret auto-calibration for {@link turelaodometrieNew} (motor + absolute encoder, belt reduction).
 *
 * Fully automatic, no plant model is guessed:
 * 1. Slow power ramp each way   -> breakaway kS, and a direction sanity check
 * 2. Encoder noise at rest      -> aborts if the sensor is too noisy to hold a position
 * 3. Ultimate-gain search       -> the REAL control loop (loop rate, filter lag, motor) is driven with P only,
 *                                  kP is raised until the turret oscillates: Ku and the period Tu are measured.
 *                                  kFF is estimated from the peak speed of the saturated steps (0 if unreliable)
 * 4. Design from Ku / Tu        -> start kP = 0.15*Ku, kD = kP*0.125*Tu, kS = 0.3*breakaway (a simulation of
 *                                  stiction + lag plants found this the most robust start)
 * 5. Steps + slow sweep with the real controller (FIX mode), greedy refinement of f, Td/Tu, g
 *
 * Safety: the turret must start straight ahead (that position becomes 0); any reading beyond
 * +/-LIMIT_DEG (+/-TEST_GUARD_DEG during the gain search) aborts and cuts power; the gain search clamps
 * the power to TEST_MAX_POWER.
 */
public class TurretTune extends TuneProcedure {

    public static double LIMIT_DEG = 179;
    public static double RAMP_PER_S = 0.15;
    public static double MAX_BREAKAWAY = 0.65;
    public static double MAX_OVERSHOOT_DEG = 6.0;
    public static double MAX_SETTLE_S = 0.9;
    public static double MAX_SWEEP_RMS_DEG = 5.0;
    public static int BUDGET = 7;

    /** Ultimate-gain search. */
    public static double TEST_STEP_DEG = 15;
    public static double TEST_MAX_POWER = 0.30;
    public static double TEST_GUARD_DEG = 100;
    public static double KP_CEIL = 0.6;
    public static double KP_GROWTH = 1.35;
    public static int KU_MAX_TRIALS = 18;
    public static double MAX_NOISE_RMS_DEG = 1.0;

    private turelaodometrieNew turret;
    private double oP, oD, oFF, oS, oFilter, oFix;
    private double oMaxPower, oTol, oRestart, oSlew, oTaper;
    private boolean oApproach;
    private double loopSum = 0;
    private int loopN = 0;
    private boolean passed = false;

    @Override public String name() { return "Turret"; }
    @Override public String section() { return GainStore.TURRET; }

    @Override public String[] checklist() {
        return new String[]{
                "Turret pointing STRAIGHT AHEAD before INIT (becomes 0 deg)",
                "Turret free to swing +/-60 deg, cables clear",
                "Takes ~2 min; the turret will oscillate a little during the gain search"};
    }

    @Override protected void setup(HardwareMap hw) {
        turret = new turelaodometrieNew(hw);
        turret.init();
        turret.setZeroAici();
        oP = turelaodometrieNew.kP; oD = turelaodometrieNew.kD; oFF = turelaodometrieNew.kFF; oS = turelaodometrieNew.kS;
        oFilter = turelaodometrieNew.ENCODER_FILTER; oFix = turelaodometrieNew.FIXA_REL_DEG;
        oMaxPower = turelaodometrieNew.MAX_POWER; oTol = turelaodometrieNew.TOLERANCE_DEG;
        oRestart = turelaodometrieNew.RESTART_ERROR_DEG; oSlew = turelaodometrieNew.DESIRED_SLEW_RATE;
        oTaper = turelaodometrieNew.kS_TAPER_DEG;
        oApproach = turelaodometrieNew.APPROACH_CONTROL;
    }

    private void restoreTestOverrides() {
        turelaodometrieNew.MAX_POWER = oMaxPower;
        turelaodometrieNew.TOLERANCE_DEG = oTol;
        turelaodometrieNew.RESTART_ERROR_DEG = oRestart;
        turelaodometrieNew.DESIRED_SLEW_RATE = oSlew;
        turelaodometrieNew.kS_TAPER_DEG = oTaper;
        turelaodometrieNew.APPROACH_CONTROL = oApproach;
    }

    @Override protected void stopHardware() {
        turret.setRawPower(0);
        restoreTestOverrides();
        turelaodometrieNew.ENCODER_FILTER = oFilter;
        turelaodometrieNew.FIXA_REL_DEG = oFix;
        turret.disableTurelaFixa();
        if (!passed) {
            turelaodometrieNew.kP = oP; turelaodometrieNew.kD = oD; turelaodometrieNew.kFF = oFF; turelaodometrieNew.kS = oS;
        }
    }

    private double angle() {
        double a = turret.readAngleDeg();
        if (Math.abs(a) > LIMIT_DEG) {
            turret.setRawPower(0);
            throw new Abort(String.format("turret at %.0f deg, beyond +/-%.0f safety limit", a, LIMIT_DEG));
        }
        return a;
    }

    /** Applies a 12 V-normalized power, returns the normalized power actually applied (after clipping). */
    private double drive(double uNorm) {
        double v = voltage();
        double cmd = Math.max(-1, Math.min(1, uNorm * SysId.NOMINAL_VOLTAGE / v));
        turret.setRawPower(cmd);
        return cmd * v / SysId.NOMINAL_VOLTAGE;
    }

    private void hold(double seconds) {
        turret.setRawPower(0);
        double end = now() + seconds;
        while (now() < end) { checkActive(); log.put("angle", angle()).send("rest"); }
    }

    @Override protected Result run() throws InterruptedException {
        Result r = new Result();
        turelaodometrieNew.ENCODER_FILTER = 1.0; // raw angle for identification

        // ---------------------------------------------------------- 1. breakaway
        status("1/4 breakaway (static friction)");
        double[] breakaway = new double[2];
        int idx = 0;
        for (int dir : new int[]{+1, -1}) {
            hold(0.4);
            double a0 = angle(), u = 0, last = now();
            // diagnostics: raw analog voltage of the absolute encoder + motor quadrature ticks (if a cable is in that port)
            double vMin = Double.MAX_VALUE, vMax = -Double.MAX_VALUE;
            int q0 = turret.motorTurela.getCurrentPosition();
            while (true) {
                checkActive();
                double t = now();
                u += RAMP_PER_S * (t - last);
                last = t;
                if (u >= MAX_BREAKAWAY) {
                    turret.setRawPower(0);
                    int dq = turret.motorTurela.getCurrentPosition() - q0;
                    String diag = String.format("encoder voltage %.3f..%.3f V, motor ticks moved %d", vMin, vMax, dq);
                    if (vMax < 0.02)
                        throw new Abort("absolute encoder reads ~0 V (" + diag + "): analog port \"encoder\" unplugged / wrong port in the config");
                    if (Math.abs(dq) > 20)
                        throw new Abort("motor turned but the absolute encoder did not change (" + diag + "): encoder not coupled to the shaft, or belt slipping");
                    throw new Abort("turret did not move up to power " + MAX_BREAKAWAY + " (" + diag
                            + "). If it physically did not move: motorTurela power cable / port, or too much friction "
                            + "(raise TurretTune.MAX_BREAKAWAY). If it DID move: the encoder is not seeing it");
                }
                drive(dir * u);
                double a = angle();
                double ev = turret.encoder.getVoltage();
                vMin = Math.min(vMin, ev); vMax = Math.max(vMax, ev);
                log.put("angle", a).put("u", dir * u).put("encV", ev)
                        .put("quad", turret.motorTurela.getCurrentPosition() - q0).send("breakaway");
                if (Math.abs(a - a0) > 0.7) {
                    require(Math.signum(a - a0) == dir, "positive power moved the turret NEGATIVE: flip "
                            + "turelaodometrieNew.MOTOR_DIR (or ENCODER_DIR) and run again");
                    break;
                }
            }
            breakaway[idx++] = u;
        }
        hold(0.4);
        double kSbreak = (breakaway[0] + breakaway[1]) / 2;
        r.info.put("breakawayPos", breakaway[0]);
        r.info.put("breakawayNeg", breakaway[1]);

        // ---------------------------------------------------------- 2. sensor noise at rest
        status("2/5 encoder noise at rest");
        hold(0.2);
        List<Double> ns = new ArrayList<>();
        double tn = now();
        while (now() - tn < 0.6) {
            checkActive();
            double a = angle();
            ns.add(a);
            log.put("angle", a).send("noise");
        }
        double noiseRms = SysId.std(SysId.toArray(ns));
        r.info.put("noiseRmsDeg", noiseRms);
        require(noiseRms <= MAX_NOISE_RMS_DEG, String.format(
                "turret angle noise at rest %.2f deg rms (> %.1f): analog encoder wiring / ground / power; "
                        + "the turret cannot hold a position with this sensor", noiseRms, MAX_NOISE_RMS_DEG));

        // ---------------------------------------------------------- 3. ultimate-gain search (real loop, P only)
        status("3/5 gain search (the turret will oscillate a little)");
        turelaodometrieNew.ENCODER_FILTER = oFilter; // the filter the robot really runs with
        turret.permiteMotor();
        turelaodometrieNew.kS = 0;
        turelaodometrieNew.kD = 0;
        turelaodometrieNew.kFF = 0;
        turelaodometrieNew.kS_TAPER_DEG = 0;
        turelaodometrieNew.TOLERANCE_DEG = 0.2;
        turelaodometrieNew.RESTART_ERROR_DEG = 0.4;
        turelaodometrieNew.DESIRED_SLEW_RATE = 1e5;
        turelaodometrieNew.MAX_POWER = TEST_MAX_POWER;
        turelaodometrieNew.APPROACH_CONTROL = false; // P pur, ca sa se vada oscilatia limita
        turret.enableTurelaFixa();

        double thr = Math.max(1.0, 6 * noiseRms);
        double kP = Math.max(0.002, 1.3 * kSbreak / TEST_STEP_DEG); // smallest gain that beats stiction on the step
        double ku = Double.NaN, tu = Double.NaN, vPeakBest = 0;
        int trials = 0;
        for (; trials < KU_MAX_TRIALS && kP <= KP_CEIL; trials++) {
            Trial tr = gainTrial(kP, trials % 2 == 0 ? 1 : -1, thr);
            if (tr.saturated && !tr.limited) vPeakBest = Math.max(vPeakBest, tr.vPeak); // speed capped by the governor = not the motor's speed
            status(String.format("kP=%.4f %s", kP, tr.sustained ? "oscillates (Tu=" + String.format("%.3f", tr.period) + " s)" : "stable"));
            if (tr.sustained) { ku = kP; tu = tr.period; break; }
            kP *= KP_GROWTH;
        }
        turret.setRawPower(0);
        double loopDt = loopN > 0 ? loopSum / loopN : 0.02;
        boolean noOsc = Double.isNaN(ku);
        if (noOsc) { ku = Math.min(kP, KP_CEIL); tu = Math.max(0.15, 12 * loopDt); }
        r.info.put("ultimateKu", ku);
        r.info.put("ultimateTu_s", tu);
        r.info.put("noOscillationUpToCeiling", noOsc ? 1.0 : 0.0);
        r.info.put("gainTrials", (double) trials);
        r.info.put("loopDt_s", loopDt);
        require(tu >= 4 * loopDt, String.format(
                "oscillation period %.3f s is shorter than 4 loop periods (%.3f s): loop too slow or sensor lag, "
                        + "cannot design a stable controller", tu, 4 * loopDt));

        // feedforward from the saturated step: kV ~ (u - kS)/v_peak; unreliable -> disabled (0), never guessed
        double kFFest = 0;
        if (vPeakBest > 20 && TEST_MAX_POWER > kSbreak) {
            kFFest = Math.max(0, Math.min(0.003, 0.7 * (TEST_MAX_POWER - kSbreak) / vPeakBest));
        }
        r.info.put("peakSpeedDegPerS", vPeakBest);
        r.info.put("speedLimitDegPerS", turret.speedLimitDegPerS);
        r.info.put("kFFest", kFFest);

        // ---------------------------------------------------------- 4/5. design from Ku/Tu + verify + refine
        status("4/5 closed-loop verification + refinement");
        restoreTestOverrides();
        turelaodometrieNew.ENCODER_FILTER = oFilter;
        final double kuF = ku, tuF = tu, kFFF = kFFest, kSb = kSbreak;
        Refiner.Outcome best = Refiner.refine(
                new double[]{0.15, 0.125, 0.3}, new double[]{1.4, 1.6, 1.6}, new double[]{0.75, 0.65, 0.6},
                new double[]{0.05, 0.03, 0.05}, new double[]{0.5, 0.30, 1.0}, BUDGET,
                p -> evaluate(designGains(kuF, tuF, kFFF, kSb, p)));

        GainDesign.PositionPD g = designGains(kuF, tuF, kFFF, kSb, best.params);
        setGains(g);
        r.gains.put("kP", g.kP);
        r.gains.put("kD", g.kD);
        r.gains.put("kFF", g.kFF);
        r.gains.put("kS", g.kS);
        r.info.put("kPfracOfKu", best.params[0]);
        r.info.put("TdOverTu", best.params[1]);
        r.info.put("kSfracOfBreakaway", best.params[2]);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = best.eval.summary;
        return r;
    }

    private static GainDesign.PositionPD designGains(double ku, double tu, double kff, double kSbreak, double[] p) {
        GainDesign.PositionPD g = new GainDesign.PositionPD();
        g.kP = p[0] * ku;
        g.kD = g.kP * p[1] * tu;
        g.kFF = kff;
        g.kS = p[2] * kSbreak;
        g.wn = p[0];
        g.zeta = p[1];
        return g;
    }

    private static final class Trial {
        boolean sustained, saturated, limited;
        double period, vPeak;
    }

    private void testGuard() {
        if (Math.abs(turret.currentRelDeg) > TEST_GUARD_DEG) {
            turret.setRawPower(0);
            throw new Abort(String.format("turret at %.0f deg during the gain search", turret.currentRelDeg));
        }
    }

    /** One P-only step of +/-TEST_STEP_DEG with the real loop; reports whether it keeps oscillating. */
    private Trial gainTrial(double kP, int dir, double thr) {
        turelaodometrieNew.kP = kP;
        turelaodometrieNew.FIXA_REL_DEG = 0;
        double ts = now();
        while (now() - ts < 0.6) { checkActive(); turret.loop(); testGuard(); }
        double y0 = turret.currentRelDeg;
        double target = dir * TEST_STEP_DEG;
        turelaodometrieNew.FIXA_REL_DEG = target;

        List<Double> tl = new ArrayList<>(), al = new ArrayList<>();
        int hits0 = turret.speedLimitHits;
        ts = now();
        while (now() - ts < 1.4) {
            checkActive();
            turret.loop();
            testGuard();
            tl.add(now() - ts);
            al.add(turret.currentRelDeg);
            log.put("angle", turret.currentRelDeg).put("target", target).put("power", turret.power)
                    .put("kP", kP).send("gain");
        }
        int n = tl.size();
        Trial tr = new Trial();
        tr.limited = turret.speedLimitHits > hits0;
        if (n < 10) return tr;
        loopSum += 1.4 / n;
        loopN++;
        double[] T = SysId.toArray(tl), A = SysId.toArray(al);

        tr.saturated = kP * Math.abs(target - y0) >= TEST_MAX_POWER;
        for (int i = 0; i + 3 < n && T[i] < 0.7; i++) {
            tr.vPeak = Math.max(tr.vPeak, Math.abs(A[i + 3] - A[i]) / Math.max(T[i + 3] - T[i], 1e-3));
        }

        // error segments between zero crossings; the first segment is the approach, the rest are overshoots
        List<Double> peaks = new ArrayList<>(), peakT = new ArrayList<>();
        int sign = 0;
        double segPeak = 0, segT = 0;
        boolean first = true;
        for (int i = 0; i < n; i++) {
            double e = target - A[i];
            int s = e > 0 ? 1 : (e < 0 ? -1 : sign);
            if (sign != 0 && s != sign) {
                if (!first) { peaks.add(segPeak); peakT.add(segT); }
                first = false;
                segPeak = 0;
            }
            sign = s;
            if (Math.abs(e) > segPeak) { segPeak = Math.abs(e); segT = T[i]; }
        }
        if (!first) { peaks.add(segPeak); peakT.add(segT); }
        // keep the run of overshoot peaks that are above the noise threshold
        List<Double> pk = new ArrayList<>(), pt = new ArrayList<>();
        for (int i = 0; i < peaks.size(); i++) {
            if (peaks.get(i) >= thr) { pk.add(peaks.get(i)); pt.add(peakT.get(i)); }
        }
        int k = pk.size();
        if (k >= 3) {
            double last = pk.get(k - 1), prev = pk.get(k - 2);
            boolean persistsToEnd = pt.get(k - 1) > 1.0;
            tr.sustained = last >= 0.8 * prev && persistsToEnd;
            double sumDt = 0;
            for (int i = 1; i < k; i++) sumDt += pt.get(i) - pt.get(i - 1);
            tr.period = 2.0 * sumDt / (k - 1);
        }
        return tr;
    }

    private static void setGains(GainDesign.PositionPD g) {
        turelaodometrieNew.kP = g.kP;
        turelaodometrieNew.kD = g.kD;
        turelaodometrieNew.kFF = g.kFF;
        turelaodometrieNew.kS = g.kS;
    }

    /** Uses the real controller (EMERGENCY FIX mode, target = FIXA_REL_DEG). */
    private Refiner.Eval evaluate(GainDesign.PositionPD g) {
        setGains(g);
        turret.enableTurelaFixa();
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double band = turelaodometrieNew.RESTART_ERROR_DEG;

        double[] targets = {15, -15, 45, -45, 0};
        double worstOs = 0, worstSettle = 0;
        for (double target : targets) {
            turelaodometrieNew.FIXA_REL_DEG = target;
            List<Double> tl = new ArrayList<>(), yl = new ArrayList<>();
            double y0 = turret.currentRelDeg, ts = now();
            while (now() - ts < 1.8) {
                checkActive();
                turret.loop();
                angleGuard();
                tl.add(now() - ts); yl.add(turret.currentRelDeg);
                log.put("angle", turret.currentRelDeg).put("target", target).put("power", turret.power)
                        .put("kP", g.kP).put("kD", g.kD).send("verify");
            }
            SysId.StepMetrics m = SysId.stepMetrics(SysId.toArray(tl), SysId.toArray(yl), y0, target, band);
            double settle = Double.isNaN(m.settleTime) ? 2.0 : m.settleTime;
            e.cost += settle + m.overshoot / 5.0 + 0.2 * m.signChanges + m.steadyStateError / 2.0;
            worstOs = Math.max(worstOs, m.overshoot);
            worstSettle = Math.max(worstSettle, settle);
            if (m.signChanges > 2) { e.pass = false; why.append("oscillation; "); }
        }

        // slow sweep -30 -> +30 at 30 deg/s: tracking quality
        turelaodometrieNew.FIXA_REL_DEG = -30;
        double ts = now();
        while (now() - ts < 1.0) { checkActive(); turret.loop(); angleGuard(); }
        double sumSq = 0;
        int n = 0;
        ts = now();
        while (now() - ts < 2.0) {
            checkActive();
            double t = now() - ts;
            turelaodometrieNew.FIXA_REL_DEG = -30 + 30 * t;
            turret.loop();
            angleGuard();
            if (t > 0.3) { sumSq += turret.turretErrorDeg * turret.turretErrorDeg; n++; }
            log.put("angle", turret.currentRelDeg).put("target", turelaodometrieNew.FIXA_REL_DEG)
                    .put("power", turret.power).send("sweep");
        }
        double rms = Math.sqrt(sumSq / Math.max(1, n));
        e.cost += rms / 3.0;
        turelaodometrieNew.FIXA_REL_DEG = 0;
        ts = now();
        while (now() - ts < 0.8) { checkActive(); turret.loop(); angleGuard(); }

        if (worstOs > MAX_OVERSHOOT_DEG) { e.pass = false; why.append("overshoot; "); }
        if (worstSettle > MAX_SETTLE_S) { e.pass = false; why.append("slow settle; "); }
        if (rms > MAX_SWEEP_RMS_DEG) { e.pass = false; why.append("poor tracking; "); }
        e.summary = why + String.format("kP=%.4f kD=%.5f kS=%.3f OS=%.1fdeg settle=%.2fs sweepRMS=%.1fdeg",
                g.kP, g.kD, g.kS, worstOs, worstSettle, rms);
        status(String.format("eval cost=%.2f %s %s", e.cost, e.pass ? "PASS" : "fail", e.summary));
        return e;
    }

    private void angleGuard() {
        if (Math.abs(turret.currentRelDeg) > LIMIT_DEG) {
            turret.setRawPower(0);
            throw new Abort(String.format("turret at %.0f deg during verification", turret.currentRelDeg));
        }
    }
}
