package autotune;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.turelaodometrieNew;

/**
 * Turret auto-calibration for {@link turelaodometrieNew} (motor + absolute encoder, 6:1 belt).
 *
 * 1. Slow power ramp each way          -> breakaway kS, and a direction sanity check
 * 2. Escalating power pulses (+/-WINDOW) -> least squares  u*V/12 = kS*sgn(v) + kV*v + kA*a
 * 3. Pole placement                     -> kP, kD;  kFF = kV (cancels robot yaw rate)
 * 4. Steps + slow sweep with the real controller (FIX mode), greedy refinement of wn / zeta
 *
 * Safety: the turret must start straight ahead (that position becomes 0); any reading beyond
 * +/-LIMIT_DEG aborts and cuts power.
 */
public class TurretTune extends TuneProcedure {

    public static double LIMIT_DEG = 179;
    public static double WINDOW_DEG = 40;
    public static double RAMP_PER_S = 0.15;
    public static double MAX_BREAKAWAY = 0.65;
    public static double MAX_PULSE_POWER = 0.7;
    public static double MAX_OVERSHOOT_DEG = 6.0;
    public static double MAX_SETTLE_S = 0.9;
    public static double MAX_SWEEP_RMS_DEG = 5.0;
    public static int BUDGET = 7;

    private turelaodometrieNew turret;
    private double oP, oD, oFF, oS, oFilter, oFix;
    private boolean passed = false;

    @Override public String name() { return "Turret"; }
    @Override public String section() { return GainStore.TURRET; }

    @Override public String[] checklist() {
        return new String[]{
                "Turret pointing STRAIGHT AHEAD before INIT (becomes 0 deg)",
                "Turret free to swing +/-60 deg, cables clear",
                "Takes ~90 s"};
    }

    @Override protected void setup(HardwareMap hw) {
        turret = new turelaodometrieNew(hw);
        turret.init();
        turret.setZeroAici();
        oP = turelaodometrieNew.kP; oD = turelaodometrieNew.kD; oFF = turelaodometrieNew.kFF; oS = turelaodometrieNew.kS;
        oFilter = turelaodometrieNew.ENCODER_FILTER; oFix = turelaodometrieNew.FIXA_REL_DEG;
    }

    @Override protected void stopHardware() {
        turret.setRawPower(0);
        turelaodometrieNew.ENCODER_FILTER = oFilter;
        turelaodometrieNew.FIXA_REL_DEG = oFix;
        turret.disableTurelaFixa();
        if (!passed) {
            turelaodometrieNew.kP = oP; turelaodometrieNew.kD = oD; turelaodometrieNew.kFF = oFF; turelaodometrieNew.kS = oS;
        }
    }

    /**
     * positionPD with first-order floor for high-friction (kA≈0) plants.
     * positionPD gives kP = kA*wn² ≈ 0 when kA is negligible.
     * First-order bandwidth formula: kP = kV*wn (closed-loop pole at s = -wn).
     */
    private static GainDesign.PositionPD turretGains(double kS_val, double kVf, double kAf,
                                                      double wn, double zeta) {
        GainDesign.PositionPD g = GainDesign.positionPD(kS_val, kVf, kAf, wn, zeta);
        double kP_floor = kVf * wn;
        if (g.kP < kP_floor) {
            g.kP = kP_floor;
            g.kD = Math.max(g.kD, kVf * 2.0);
        }
        return g;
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

        // ---------------------------------------------------------- 2. pulses for kV, kA
        status("2/4 system identification pulses");
        List<Double> tl = new ArrayList<>(), al = new ArrayList<>(), ul = new ArrayList<>();
        List<Boolean> act = new ArrayList<>();
        double tStart = now();
        int samples = 0;
        double[] factors = {1.4, 1.9, 2.6, 3.5};
        boolean stopEscalating = false;
        for (double f : factors) {
            if (stopEscalating) break;
            double level = Math.min(MAX_PULSE_POWER, f * kSbreak);
            for (int rep = 0; rep < 2; rep++) {
                for (int dir : new int[]{+1, -1}) {
                    double ps = now();
                    while (now() - ps < 1.0) {
                        checkActive();
                        double uEff = drive(dir * level);
                        double a = angle();
                        tl.add(now() - tStart); al.add(a); ul.add(uEff); act.add(true); samples++;
                        log.put("angle", a).put("u", uEff).send("pulse");
                        if (dir * a > WINDOW_DEG) break;
                    }
                    turret.setRawPower(0);
                    double rs = now(), peak = 0;
                    while (now() - rs < 0.3) {
                        checkActive();
                        double a = angle();
                        peak = Math.max(peak, dir * a);
                        tl.add(now() - tStart); al.add(a); ul.add(0.0); act.add(false); samples++;
                        log.put("angle", a).put("u", 0).send("pulse");
                    }
                    if (peak > WINDOW_DEG + 25) stopEscalating = true; // coasting too far: enough excitation
                }
            }
        }
        hold(0.3);

        double[] T = SysId.toArray(tl), A = SysId.toArray(al), U = SysId.toArray(ul);
        double loopDt = T[T.length - 1] / Math.max(1, samples);
        double[] V = SysId.derivative(T, A, 2);
        double[] Acc = SysId.derivative(T, V, 2);
        List<double[]> rows = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        for (int i = 3; i < T.length - 3; i++) {
            boolean steadyInput = act.get(i) && act.get(i - 3) && act.get(i + 3)
                    && Math.abs(U[i - 3] - U[i]) < 0.01 && Math.abs(U[i + 3] - U[i]) < 0.01;
            if (!steadyInput || Math.abs(V[i]) < 1.5) continue;
            rows.add(new double[]{Math.signum(V[i]), V[i], Acc[i]});
            ys.add(U[i]);
        }
        require(rows.size() >= 8, "not enough motion samples for identification (" + rows.size() + ")");
        double[] beta = SysId.leastSquares(rows.toArray(new double[0][]), SysId.toArray(ys));
        double kSfit = beta[0], kV = beta[1], kA = beta[2], r2 = beta[3];
        if (kV <= 0) {
            // High-friction turret: velocity term drowned out by kS in regression.
            // Use motor-spec fallback (1 / half_max_turret_speed). Gains verified in step 4.
            kV = 1.0 / (turelaodometrieNew.MAX_POWER / Math.max(kSbreak, 0.05) * 300.0);
            kV = Math.max(kV, 1e-4);
        }
        if (kA <= 0) kA = kV * loopDt;
        r.info.put("kSfit", kSfit);
        r.info.put("kVfit", kV);
        r.info.put("kAfit", kA);
        r.info.put("id_R2", r2);
        r.info.put("loopDt_s", loopDt);

        // ---------------------------------------------------------- 3. design
        turelaodometrieNew.ENCODER_FILTER = oFilter;
        double filterLag = loopDt * (1 - oFilter) / Math.max(oFilter, 1e-3);
        double wn = GainDesign.chooseWn(kV, kA, loopDt, filterLag, 30);
        final double kS = 0.9 * kSbreak, kVf = kV, kAf = kA;
        r.info.put("designWn", wn);

        // ---------------------------------------------------------- 4. verify + refine
        status("3/4 closed-loop verification + refinement");
        turret.permiteMotor();
        Refiner.Outcome best = Refiner.refine(
                new double[]{wn, 0.85}, new double[]{1.3, 1.2}, new double[]{0.75, 0.83},
                new double[]{1.0, 0.5}, new double[]{40, 1.3}, BUDGET,
                p -> evaluate(turretGains(kS, kVf, kAf, p[0], p[1])));

        GainDesign.PositionPD g = turretGains(kS, kV, kA, best.params[0], best.params[1]);
        setGains(g);
        r.gains.put("kP", g.kP);
        r.gains.put("kD", g.kD);
        r.gains.put("kFF", g.kFF);
        r.gains.put("kS", g.kS);
        r.info.put("wn", g.wn);
        r.info.put("zeta", g.zeta);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = best.eval.summary;
        return r;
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
        e.summary = why + String.format("wn=%.1f z=%.2f OS=%.1fdeg settle=%.2fs sweepRMS=%.1fdeg",
                g.wn, g.zeta, worstOs, worstSettle, rms);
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
