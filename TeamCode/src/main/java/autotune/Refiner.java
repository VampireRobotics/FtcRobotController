package autotune;

/**
 * Greedy coordinate search used after the model-based design: it tries each parameter a bit higher and a bit
 * lower on the real robot, keeps whatever lowers the cost, and stops when a full round brings nothing or the
 * evaluation budget is spent. Pure Java (unit-testable).
 */
public final class Refiner {

    private Refiner() {}

    /** Result of trying one parameter set on the robot. */
    public static final class Eval {
        public double cost = Double.MAX_VALUE;
        public boolean pass;
        public String summary = "";
    }

    public interface Evaluator {
        Eval evaluate(double[] params) throws InterruptedException;
    }

    public static final class Outcome {
        public double[] params;
        public Eval eval;
        public int evaluations;
    }

    /**
     * @param x0     starting parameters (from the model)
     * @param up     multiplicative "try higher" factor per parameter (e.g. 1.4)
     * @param down   multiplicative "try lower" factor per parameter (e.g. 0.7)
     * @param lo     lower bound per parameter
     * @param hi     upper bound per parameter
     * @param budget maximum number of evaluations (including the first)
     */
    public static Outcome refine(double[] x0, double[] up, double[] down, double[] lo, double[] hi,
                                 int budget, Evaluator ev) throws InterruptedException {
        Outcome o = new Outcome();
        o.params = x0.clone();
        o.eval = ev.evaluate(o.params);
        o.evaluations = 1;

        boolean improved = true;
        while (improved && o.evaluations < budget) {
            improved = false;
            for (int i = 0; i < x0.length && o.evaluations < budget; i++) {
                for (double f : new double[]{up[i], down[i]}) {
                    if (o.evaluations >= budget) break;
                    double[] cand = o.params.clone();
                    cand[i] = GainDesign.clip(o.params[i] * f, lo[i], hi[i]);
                    if (cand[i] == o.params[i]) continue;
                    Eval e = ev.evaluate(cand);
                    o.evaluations++;
                    if (e.cost < o.eval.cost) {
                        o.params = cand;
                        o.eval = e;
                        improved = true;
                        break; // keep moving this parameter from the new point next round
                    }
                }
            }
        }
        return o;
    }
}
