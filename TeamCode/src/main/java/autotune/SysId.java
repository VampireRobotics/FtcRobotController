package autotune;

import java.util.List;

/**
 * Pure-Java system identification helpers (no Android / FTC dependencies, so they are unit-testable).
 *
 * Motor model used everywhere:   u_eff = kS*sgn(v) + kV*v + kA*a
 * where u_eff = commanded power * (Vbattery / 12), i.e. power normalized to a 12 V battery.
 */
public final class SysId {

    private SysId() {}

    public static final double NOMINAL_VOLTAGE = 12.0;

    // ------------------------------------------------------------------ basic stats

    public static double mean(double[] a) {
        if (a.length == 0) return 0.0;
        double s = 0;
        for (double v : a) s += v;
        return s / a.length;
    }

    public static double std(double[] a) {
        if (a.length < 2) return 0.0;
        double m = mean(a), s = 0;
        for (double v : a) s += (v - m) * (v - m);
        return Math.sqrt(s / (a.length - 1));
    }

    public static double[] toArray(List<Double> list) {
        double[] out = new double[list.size()];
        for (int i = 0; i < out.length; i++) out[i] = list.get(i);
        return out;
    }

    /** Elements of y whose matching t lies in [t0, t1]. */
    public static double[] window(double[] t, double[] y, double t0, double t1) {
        int n = 0;
        for (double ti : t) if (ti >= t0 && ti <= t1) n++;
        double[] out = new double[n];
        int k = 0;
        for (int i = 0; i < t.length; i++) if (t[i] >= t0 && t[i] <= t1) out[k++] = y[i];
        return out;
    }

    // ------------------------------------------------------------------ regression

    /** Simple linear fit y = a + b*x. Returns {a, b, r2}. */
    public static double[] linearFit(double[] x, double[] y) {
        int n = x.length;
        if (n < 2) throw new IllegalArgumentException("linearFit needs >= 2 points");
        double mx = mean(x), my = mean(y), sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sxx += (x[i] - mx) * (x[i] - mx);
            sxy += (x[i] - mx) * (y[i] - my);
        }
        if (sxx == 0) throw new IllegalArgumentException("linearFit: x has no spread");
        double b = sxy / sxx;
        double a = my - b * mx;
        return new double[]{a, b, rSquared(x, y, a, b)};
    }

    private static double rSquared(double[] x, double[] y, double a, double b) {
        double my = mean(y), ssTot = 0, ssRes = 0;
        for (int i = 0; i < x.length; i++) {
            double pred = a + b * x[i];
            ssRes += (y[i] - pred) * (y[i] - pred);
            ssTot += (y[i] - my) * (y[i] - my);
        }
        return ssTot == 0 ? 1.0 : 1.0 - ssRes / ssTot;
    }

    /**
     * Ordinary least squares y = X * beta (no implicit intercept; add a column of 1s if needed).
     * X is rows = samples, cols = regressors. Returns beta followed by R^2 as the last element.
     */
    public static double[] leastSquares(double[][] X, double[] y) {
        int n = X.length;
        if (n == 0) throw new IllegalArgumentException("leastSquares: no samples");
        int p = X[0].length;
        if (n < p) throw new IllegalArgumentException("leastSquares: fewer samples than parameters");

        double[][] A = new double[p][p + 1]; // augmented normal equations [X'X | X'y]
        for (int i = 0; i < n; i++) {
            for (int r = 0; r < p; r++) {
                for (int c = 0; c < p; c++) A[r][c] += X[i][r] * X[i][c];
                A[r][p] += X[i][r] * y[i];
            }
        }
        // Gaussian elimination with partial pivoting
        for (int col = 0; col < p; col++) {
            int piv = col;
            for (int r = col + 1; r < p; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
            double[] tmp = A[col]; A[col] = A[piv]; A[piv] = tmp;
            double scale = 0;
            for (int d = 0; d < p; d++) scale = Math.max(scale, Math.abs(A[d][d]));
            if (Math.abs(A[col][col]) < 1e-12 * Math.max(scale, 1e-300)) throw new IllegalArgumentException("leastSquares: singular (not enough excitation)");
            for (int r = 0; r < p; r++) {
                if (r == col) continue;
                double f = A[r][col] / A[col][col];
                for (int c = col; c <= p; c++) A[r][c] -= f * A[col][c];
            }
        }
        double[] out = new double[p + 1];
        for (int r = 0; r < p; r++) out[r] = A[r][p] / A[r][r];

        double my = mean(y), ssTot = 0, ssRes = 0;
        for (int i = 0; i < n; i++) {
            double pred = 0;
            for (int c = 0; c < p; c++) pred += X[i][c] * out[c];
            ssRes += (y[i] - pred) * (y[i] - pred);
            ssTot += (y[i] - my) * (y[i] - my);
        }
        out[p] = ssTot == 0 ? 1.0 : 1.0 - ssRes / ssTot;
        return out;
    }

    /**
     * Derivative of y(t) by local linear regression over +/- halfWindow samples.
     * Much less noisy than finite differences for encoder data with irregular loop times.
     */
    public static double[] derivative(double[] t, double[] y, int halfWindow) {
        int n = t.length;
        double[] d = new double[n];
        for (int i = 0; i < n; i++) {
            int a = Math.max(0, i - halfWindow), b = Math.min(n - 1, i + halfWindow);
            if (b - a < 1) { d[i] = 0; continue; }
            double mt = 0, my = 0;
            for (int k = a; k <= b; k++) { mt += t[k]; my += y[k]; }
            int m = b - a + 1;
            mt /= m; my /= m;
            double stt = 0, sty = 0;
            for (int k = a; k <= b; k++) { stt += (t[k] - mt) * (t[k] - mt); sty += (t[k] - mt) * (y[k] - my); }
            d[i] = stt == 0 ? 0 : sty / stt;
        }
        return d;
    }

    // ------------------------------------------------------------------ first-order step fit

    /**
     * Time constant of a first-order step response v(t) = vFinal * (1 - exp(-(t - t0)/tau)) (+ v0 offset),
     * fitted as a line through ln(vFinal - v) between 10% and 85% of the rise.
     * Same idea as Pedro Pathing's HeadingTuner system identification.
     */
    public static double fitTimeConstant(double[] t, double[] v, double v0, double vFinal) {
        double span = vFinal - v0;
        if (Math.abs(span) < 1e-9) throw new IllegalArgumentException("fitTimeConstant: no step");
        int n = 0;
        double[] xs = new double[t.length], ys = new double[t.length];
        for (int i = 0; i < t.length; i++) {
            double frac = (v[i] - v0) / span;
            if (frac < 0.10 || frac > 0.85) continue;
            xs[n] = t[i];
            ys[n] = Math.log(1.0 - frac);
            n++;
        }
        if (n < 3) throw new IllegalArgumentException("fitTimeConstant: too few samples in the rise (loop too slow?)");
        double[] x = new double[n], y = new double[n];
        System.arraycopy(xs, 0, x, 0, n);
        System.arraycopy(ys, 0, y, 0, n);
        double slope = linearFit(x, y)[1];
        if (slope >= 0) throw new IllegalArgumentException("fitTimeConstant: response is not converging");
        return -1.0 / slope;
    }

    // ------------------------------------------------------------------ step metrics

    /** Response metrics of one setpoint step. All times in seconds, measured from the step start. */
    public static final class StepMetrics {
        /** First time the output enters +/-band of the target (NaN if never). */
        public double timeToBand = Double.NaN;
        /** Last time the output was outside +/-band (0 if never left after entering). */
        public double settleTime = Double.NaN;
        /** Peak excursion past the target in the step direction (>= 0, same units as y). */
        public double overshoot = 0;
        /** |mean error| over the last 25% of the step. */
        public double steadyStateError = 0;
        /** Std-dev of the output over the last 25% (noise / limit cycle). */
        public double steadyStateNoise = 0;
        /** Number of error sign changes while |error| > band (oscillation count). */
        public int signChanges = 0;
        /** Integral of time * |error| (normalized by |step size|). */
        public double itae = 0;

        @Override public String toString() {
            return String.format("toBand=%.3fs settle=%.3fs OS=%.2f ss=%.2f noise=%.2f osc=%d",
                    timeToBand, settleTime, overshoot, steadyStateError, steadyStateNoise, signChanges);
        }
    }

    /**
     * @param t     sample times relative to the step start
     * @param y     measured output
     * @param y0    output value when the step started
     * @param target setpoint
     * @param band  "close enough" band (same units as y)
     */
    public static StepMetrics stepMetrics(double[] t, double[] y, double y0, double target, double band) {
        StepMetrics m = new StepMetrics();
        int n = t.length;
        if (n == 0) return m;
        double dir = Math.signum(target - y0);
        double stepSize = Math.max(Math.abs(target - y0), 1e-9);

        double lastOut = 0;
        boolean entered = false;
        int lastSign = 0;
        double peakPast = 0;
        for (int i = 0; i < n; i++) {
            double e = target - y[i];
            boolean inBand = Math.abs(e) <= band;
            if (inBand && !entered) { entered = true; m.timeToBand = t[i]; }
            if (!inBand) lastOut = t[i];
            if (dir != 0) peakPast = Math.max(peakPast, -dir * e);
            if (Math.abs(e) > band) {
                int s = e > 0 ? 1 : -1;
                if (lastSign != 0 && s != lastSign) m.signChanges++;
                lastSign = s;
            }
            if (i > 0) m.itae += t[i] * Math.abs(e) * (t[i] - t[i - 1]) / stepSize;
        }
        m.overshoot = Math.max(0, peakPast);
        m.settleTime = entered ? lastOut : Double.NaN;

        double tEnd = t[n - 1], tStart = t[0] + 0.75 * (tEnd - t[0]);
        double[] tail = window(t, y, tStart, tEnd);
        if (tail.length > 0) {
            m.steadyStateError = Math.abs(target - mean(tail));
            m.steadyStateNoise = std(tail);
        }
        return m;
    }
}
