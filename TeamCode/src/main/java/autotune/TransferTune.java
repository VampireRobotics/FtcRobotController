package autotune;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.IntakeBiobuzz;

/**
 * Transfer motor velocity PIDF (SDK RUN_USING_ENCODER loop on the hub).
 *
 * 1. Full power -> max ticks/s
 * 2. Official FTC formula: F = 32767/max, P = 0.1F, I = 0.1P, D = 0
 * 3. Velocity steps at 40/70/90 % of max with the real setVelocity, greedy refinement of P
 */
public class TransferTune extends TuneProcedure {

    public static double MAX_OVERSHOOT_FRAC = 0.10;
    public static double MAX_SS_FRAC = 0.05;
    public static int BUDGET = 8;
    /** Length of each velocity step (s). */
    public static double STEP_S = 2.0;
    /** Highest test speed as a fraction of the measured max (0.9 left no headroom when the battery sags). */
    public static double TOP_FRAC = 0.8;
    /** Starting P as a fraction of F (FTC formula 0.1F left a ~10 % offset at low speed). */
    public static double START_P_FRAC = 0.4;
    /** Starting I as a fraction of P (0.1 was too weak to remove the low-speed offset); refined together with P. */
    public static double START_I_FRAC = 0.3;

    private IntakeBiobuzz intake;
    private DcMotorEx motor;
    private PIDFCoefficients original;
    private boolean passed = false;

    @Override public String name() { return "Transfer"; }
    @Override public String section() { return GainStore.TRANSFER; }

    @Override public String[] checklist() {
        return new String[]{"NO balls in the transfer", "Transfer free to spin", "Takes ~30 s"};
    }

    @Override protected void setup(HardwareMap hw) {
        intake = new IntakeBiobuzz(hw, telemetry);
        motor = intake.motorTransfer;
        PIDFCoefficients c = IntakeBiobuzz.transferPID;
        original = new PIDFCoefficients(c.p, c.i, c.d, c.f);
    }

    @Override protected void stopHardware() {
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);
        motor.setPower(0);
        if (!passed) {
            IntakeBiobuzz.transferPID = new PIDFCoefficients(original.p, original.i, original.d, original.f);
        }
        intake.applyTransferPIDF();
    }

    @Override protected Result run() throws InterruptedException {
        Result r = new Result();

        // ---------------------------------------------------------- 1. max speed
        status("1/2 measuring max speed");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        List<Double> tl = new ArrayList<>(), vl = new ArrayList<>();
        double ts = now();
        while (now() - ts < 2.5) {
            checkActive();
            motor.setPower(1.0);
            double v = motor.getVelocity();
            tl.add(now() - ts); vl.add(v);
            log.put("tps", v).send("max");
        }
        motor.setPower(0);
        double maxTps = Math.abs(SysId.mean(SysId.window(SysId.toArray(tl), SysId.toArray(vl), 1.8, 2.5)));
        require(maxTps > 100, "transfer encoder reads ~0 - plug the encoder cable into motorTransfer's port");
        r.info.put("maxTicksPerSec", maxTps);
        r.info.put("maxRpm", maxTps / IntakeBiobuzz.TICKS_PER_REV * 60.0);
        r.info.put("voltageAtMax", voltage());
        pause(1.0);

        // ---------------------------------------------------------- 2. formula + refine
        status("2/2 velocity steps + refinement");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        final GainDesign.SdkPidf base = GainDesign.sdkVelocity(maxTps);
        Refiner.Outcome best = Refiner.refine(
                new double[]{START_P_FRAC * base.f, START_I_FRAC}, new double[]{1.5, 1.5}, new double[]{0.67, 0.67},
                new double[]{0.01, 0.02}, new double[]{100, 1.5}, BUDGET,
                p -> evaluate(p[0], p[1] * p[0], base.f, maxTps));

        double p = best.params[0];
        double iGain = best.params[1] * p;
        IntakeBiobuzz.transferPID = new PIDFCoefficients(p, iGain, 0, base.f);
        r.gains.put("p", p);
        r.gains.put("i", iGain);
        r.gains.put("d", 0.0);
        r.gains.put("f", base.f);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = best.eval.summary;
        return r;
    }

    private Refiner.Eval evaluate(double p, double i, double f, double maxTps) {
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, 0, f));
        double[] targets = {0.4 * maxTps, 0.6 * maxTps, TOP_FRAC * maxTps, 0.4 * maxTps};
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double prev = 0;
        for (double target : targets) {
            List<Double> tl = new ArrayList<>(), vl = new ArrayList<>();
            double y0 = motor.getVelocity(), ts = now();
            motor.setVelocity(target);
            while (now() - ts < STEP_S) {
                checkActive();
                double v = motor.getVelocity();
                tl.add(now() - ts); vl.add(v);
                log.put("tps", v).put("target", target).put("p", p).send("verify");
            }
            SysId.StepMetrics m = SysId.stepMetrics(SysId.toArray(tl), SysId.toArray(vl), y0, target, 0.05 * target);
            boolean up = target > prev;
            prev = target;
            e.cost += (Double.isNaN(m.timeToBand) ? 2 : m.timeToBand) + 2 * m.overshoot / target
                    + 5 * m.steadyStateError / target;
            int pct = (int) Math.round(100 * target / maxTps);
            if (up && m.overshoot > MAX_OVERSHOOT_FRAC * target)
                { e.pass = false; why.append(String.format("overshoot %.0f%% @%d%%; ", 100 * m.overshoot / target, pct)); }
            if (m.steadyStateError > MAX_SS_FRAC * target)
                { e.pass = false; why.append(String.format("SS error %.1f%% @%d%%; ", 100 * m.steadyStateError / target, pct)); }
            e.summary = String.format("P=%.2f I=%.2f F=%.2f %s", p, i, f, m);
        }
        motor.setVelocity(0);
        pause(0.5);
        if (!e.pass) e.summary = why + e.summary;
        status(String.format("eval cost=%.2f %s", e.cost, e.pass ? "PASS" : "fail"));
        return e;
    }
}
