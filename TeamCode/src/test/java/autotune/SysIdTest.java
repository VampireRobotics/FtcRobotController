package autotune;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Offline checks of the auto-tune math on simulated plants (noise + 28 CPR quantization), so the
 * identification and the designed gains are known to work before the robot ever runs them.
 */
public class SysIdTest {

    private static final double DT = 0.02;          // 50 Hz loop
    private static final double MAX_RPM = 6000;     // ShooterPSV.MOTOR_MAX_RPM

    // ------------------------------------------------------------------ simulated flywheel
    // tau*dw/dt = (u - kS)/kV - w   (w in RPM, u 12V-normalized power)
    private static final double F_KS = 0.06, F_KV = 1.0 / 5200.0, F_TAU = 0.45;

    private static final class Flywheel {
        double w = 0;
        final Random rnd = new Random(1);

        void step(double u) {
            double drive = Math.max(0, u - F_KS) / F_KV;
            w += DT * (drive - w) / F_TAU;
            if (w < 0) w = 0;
        }

        /** Hub velocity: whole ticks per second (28 CPR) + measurement noise. */
        double read() {
            double tps = Math.round((w / 60.0 * 28.0) + rnd.nextGaussian() * 6);
            return tps / 28.0 * 60.0;
        }
    }

    @Test
    public void linearFitExact() {
        double[] x = {1, 2, 3, 4}, y = {3, 5, 7, 9};
        double[] f = SysId.linearFit(x, y);
        assertEquals(1, f[0], 1e-9);
        assertEquals(2, f[1], 1e-9);
        assertEquals(1, f[2], 1e-9);
    }

    @Test
    public void flywheelIdentification() {
        Flywheel fw = new Flywheel();
        List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
        for (double u : new double[]{0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.80, 0.95}) {
            double sum = 0;
            int n = 0;
            for (int i = 0; i < (int) (3.0 / DT); i++) {
                fw.step(u);
                if (i > (int) (2.7 / DT)) { sum += fw.read(); n++; }
            }
            if (sum / n > 100) { xs.add(sum / n); ys.add(u); }
        }
        double[] fit = SysId.linearFit(SysId.toArray(xs), SysId.toArray(ys));
        assertEquals(F_KS, fit[0], 0.05 * F_KS + 0.003);
        assertEquals(F_KV, fit[1], 0.05 * F_KV);

        // step response -> tau
        Flywheel s = new Flywheel();
        int N = (int) (3.0 / DT);
        double[] t = new double[N], w = new double[N];
        for (int i = 0; i < N; i++) { s.step(0.7); t[i] = (i + 1) * DT; w[i] = s.read(); }
        double wFinal = SysId.mean(SysId.window(t, w, 2.4, 3.0));
        double tau = SysId.fitTimeConstant(t, w, 0, wFinal);
        assertEquals(F_TAU, tau, 0.10 * F_TAU);
    }

    @Test
    public void flywheelDesignMeetsPassCriteria() {
        double noise = 20;
        GainDesign.Flywheel g = GainDesign.flywheel(F_KS, F_KV, F_TAU, noise, DT, MAX_RPM, 4.0);
        assertTrue(g.kP > 0);

        // closed loop with the exact ShooterPSV control law (EMA filter, clip 0..1)
        Flywheel fw = new Flywheel();
        double filt = 0, target = 2400;
        for (int i = 0; i < 150; i++) filt = loop(fw, g, filt, target);
        double y0 = filt;
        target = 3400;
        int N = 100;
        double[] t = new double[N], y = new double[N];
        for (int i = 0; i < N; i++) { filt = loop(fw, g, filt, target); t[i] = i * DT; y[i] = filt; }
        SysId.StepMetrics m = SysId.stepMetrics(t, y, y0, target, 100);
        assertTrue("reaches band: " + m, !Double.isNaN(m.timeToBand) && m.timeToBand < 0.8);
        assertTrue("overshoot: " + m, m.overshoot < 0.05 * target);
        assertTrue("steady state: " + m, m.steadyStateError < 60);
    }

    private static double loop(Flywheel fw, GainDesign.Flywheel g, double filt, double target) {
        filt += g.velAlpha * (fw.read() - filt);
        double u = g.kS + g.kV * target / MAX_RPM + g.kP * (target - filt) / MAX_RPM;
        fw.step(Math.max(0, Math.min(1, u)));
        return filt;
    }

    // ------------------------------------------------------------------ simulated turret
    // u = kS*sgn(v) + kV*v + kA*a   (deg, deg/s)
    private static final double T_KS = 0.05, T_KV = 0.0011, T_KA = 0.00009;

    private static final class Turret {
        double x = 0, v = 0;
        final Random rnd = new Random(2);

        void step(double u) {
            double net = u - T_KS * Math.signum(v == 0 ? u : v);
            if (v == 0 && Math.abs(u) <= T_KS) net = 0;           // stiction
            double a = (net - T_KV * v) / T_KA;
            double vNew = v + a * DT;
            if (v != 0 && Math.signum(vNew) != Math.signum(v) && Math.abs(u) <= T_KS) vNew = 0;
            v = vNew;
            x += v * DT;
        }

        /** Absolute encoder: 6:1 belt, ~0.1 deg shaft resolution + noise. */
        double read() {
            return Math.round((x + rnd.nextGaussian() * 0.05) * 60) / 60.0;
        }
    }

    @Test
    public void turretIdentificationAndDesign() {
        Turret tr = new Turret();
        List<Double> tl = new ArrayList<>(), al = new ArrayList<>(), ul = new ArrayList<>();
        List<Boolean> act = new ArrayList<>();
        double time = 0;
        for (double level : new double[]{0.08, 0.11, 0.15}) {
            for (int dir : new int[]{1, -1, 1, -1}) {
                for (int i = 0; i < 25; i++) {
                    tr.step(dir * level); time += DT;
                    tl.add(time); al.add(tr.read()); ul.add(dir * level); act.add(true);
                    if (dir * tr.x > 40) break;
                }
                for (int i = 0; i < 15; i++) {
                    tr.step(0); time += DT;
                    tl.add(time); al.add(tr.read()); ul.add(0.0); act.add(false);
                }
            }
        }
        double[] T = SysId.toArray(tl), A = SysId.toArray(al), U = SysId.toArray(ul);
        double[] V = SysId.derivative(T, A, 2), Acc = SysId.derivative(T, V, 2);
        List<double[]> rows = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        for (int i = 3; i < T.length - 3; i++) {
            boolean steady = act.get(i) && act.get(i - 3) && act.get(i + 3) && U[i - 3] == U[i] && U[i + 3] == U[i];
            if (!steady || Math.abs(V[i]) < 3) continue;
            rows.add(new double[]{Math.signum(V[i]), V[i], Acc[i]});
            ys.add(U[i]);
        }
        double[] b = SysId.leastSquares(rows.toArray(new double[0][]), SysId.toArray(ys));
        assertEquals(T_KS, b[0], 0.15 * T_KS);
        assertEquals(T_KV, b[1], 0.10 * T_KV);
        assertEquals(T_KA, b[2], 0.35 * T_KA);   // accel is the hardest term; design is robust to it

        double wn = GainDesign.chooseWn(b[1], b[2], DT, DT, 30);
        GainDesign.PositionPD g = GainDesign.positionPD(0.9 * T_KS, b[1], b[2], wn, 0.85);

        // closed loop: same law as turelaodometrieNew (PD on error + kS*sgn(e), hold band 1 deg / restart 2 deg)
        Turret c = new Turret();
        double target = 45, lastErr = target, filt = 0;
        boolean holding = false;
        int N = (int) (1.2 / DT);
        double[] t = new double[N], y = new double[N];
        for (int i = 0; i < N; i++) {
            filt += 0.5 * (c.read() - filt);
            double e = target - filt;
            if (Math.abs(e) <= 1.0) holding = true; else if (Math.abs(e) > 2.0) holding = false;
            double d = (e - lastErr) / DT;
            lastErr = e;
            double u = holding ? 0 : g.kP * e + g.kD * d + g.kS * Math.signum(e);
            c.step(Math.max(-0.8, Math.min(0.8, u)));
            t[i] = i * DT; y[i] = c.x;
        }
        SysId.StepMetrics m = SysId.stepMetrics(t, y, 0, target, 2.0);
        assertTrue("overshoot " + m, m.overshoot < 3.0);
        assertTrue("settle " + m, !Double.isNaN(m.settleTime) && m.settleTime < 0.6);
        assertTrue("oscillation " + m, m.signChanges <= 2);
        assertEquals(b[1], g.kFF, 1e-12);
    }

    // ------------------------------------------------------------------ refiner

    @Test
    public void refinerMovesTowardsLowerCost() throws InterruptedException {
        Refiner.Outcome o = Refiner.refine(new double[]{1.0}, new double[]{1.4}, new double[]{0.7},
                new double[]{0.01}, new double[]{100}, 10, p -> {
                    Refiner.Eval e = new Refiner.Eval();
                    e.cost = Math.abs(Math.log(p[0] / 3.0));   // best at 3
                    e.pass = e.cost < 0.2;
                    return e;
                });
        assertTrue("got " + o.params[0], Math.abs(o.params[0] - 3.0) < 0.8);
        assertTrue(o.evaluations <= 10);
    }

    @Test
    public void sdkFormula() {
        GainDesign.SdkPidf g = GainDesign.sdkVelocity(2600);
        assertEquals(32767.0 / 2600, g.f, 1e-9);
        assertEquals(0.1 * g.f, g.p, 1e-9);
        assertEquals(0.1 * g.p, g.i, 1e-9);
        assertEquals(0, g.d, 0);
    }
}
