package autotune;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.Sasiu;
import hardwareParts.turelaodometrieNew;

/**
 * TeleOp drivetrain calibration for {@link Sasiu} (independent of Pedro), using the Control Hub IMU.
 *
 * 1. Spin in place              -> yaw-rate gain K (deg/s per power), time constant tau, turn sign
 * 2. Slow forward ramp          -> DRIVE_KS (power where the robot starts moving, read from the odometry pods on the motor ports)
 * 3. Forward/backward legs      -> DRIVE_BALANCE (left/right scale so the robot drives straight)
 * 4. Pole placement + heading steps through the real heading-lock code -> HEADING_KP, HEADING_KD
 */
//@Disabled
public class DriveTune extends TuneProcedure {

    public static double SPIN_POWER = 0.4;
    public static double LEG_POWER = 0.5;
    public static double LEG_TIME = 1.0;
    public static double MAX_OVERSHOOT_DEG = 4.0;
    public static double MAX_SETTLE_S = 1.0;
    public static int BUDGET = 5;

    private Sasiu sasiu;
    private DcMotorEx[] wheels;
    /** Pinpoint (odometry pods) used to see when the ROBOT starts moving: the drive motors have no encoders. */
    private GoBildaPinpointDriver pinpoint;
    /** Pod speed (raw ticks/s, ~20 ticks/mm on goBILDA 4-bar pods) above which the robot counts as moving. */
    public static double KS_POD_TPS = 200;
    private boolean imuOk;
    private double oKs, oBal, oKp, oKd, oSign;
    private boolean oLock;
    private boolean passed = false;

    @Override public String name() { return "Drivetrain (TeleOp)"; }
    @Override public String section() { return GainStore.DRIVE; }

    @Override public String[] checklist() {
        return new String[]{
                "Robot ON THE FLOOR, ~1.5 m clear in front AND behind, 1 m to the sides",
                "Control Hub orientation set in Sasiu.IMU_LOGO / IMU_USB",
                "Robot WILL spin and drive by itself - stand back",
                "Takes ~60 s"};
    }

    @Override protected void setup(HardwareMap hw) {
        sasiu = new Sasiu(hw, telemetry);
        imuOk = sasiu.initImu();
        try { pinpoint = hw.get(GoBildaPinpointDriver.class, "pinpoint"); }
        catch (RuntimeException e) { pinpoint = null; }
        wheels = new DcMotorEx[]{(DcMotorEx) sasiu.leftFront, (DcMotorEx) sasiu.leftRear,
                (DcMotorEx) sasiu.rightFront, (DcMotorEx) sasiu.rightRear};
        oKs = Sasiu.DRIVE_KS; oBal = Sasiu.DRIVE_BALANCE; oKp = Sasiu.HEADING_KP; oKd = Sasiu.HEADING_KD;
        oSign = Sasiu.TURN_YAW_SIGN; oLock = Sasiu.HEADING_LOCK;
    }

    @Override protected void stopHardware() {
        sasiu.setWheelPowers(0, 0, 0, 0);
        Sasiu.HEADING_LOCK = oLock;
        if (!passed) {
            Sasiu.DRIVE_KS = oKs; Sasiu.DRIVE_BALANCE = oBal; Sasiu.HEADING_KP = oKp; Sasiu.HEADING_KD = oKd;
            Sasiu.TURN_YAW_SIGN = oSign;
        }
    }

    private void stopAndSettle(double seconds) {
        sasiu.setWheelPowers(0, 0, 0, 0);
        double end = now() + seconds;
        while (now() < end) { checkActive(); log.put("yawRate", sasiu.getYawRateDps()).send("settle"); }
    }

    @Override protected Result run() throws InterruptedException {
        Result r = new Result();
        require(imuOk, "IMU \"imu\" not found in the robot configuration");
        Sasiu.DRIVE_KS = 0;
        Sasiu.DRIVE_BALANCE = 0;
        Sasiu.HEADING_LOCK = false;

        // ---------------------------------------------------------- 1. spin
        status("1/4 spin in place");
        List<Double> tl = new ArrayList<>(), wl = new ArrayList<>();
        double ts = now();
        int samples = 0;
        while (now() - ts < 1.2) {
            checkActive();
            sasiu.setWheelPowers(SPIN_POWER, SPIN_POWER, -SPIN_POWER, -SPIN_POWER);
            double w = sasiu.getYawRateDps();
            tl.add(now() - ts); wl.add(w); samples++;
            log.put("yawRate", w).send("spin");
        }
        stopAndSettle(0.8);
        double[] T = SysId.toArray(tl), W = SysId.toArray(wl);
        double loopDt = 1.2 / Math.max(1, samples);
        double wFinal = SysId.mean(SysId.window(T, W, 0.9, 1.2));
        require(Math.abs(wFinal) > 20, "IMU does not see the robot turning: fix Sasiu.IMU_LOGO / IMU_USB");
        double sign = Math.signum(wFinal);
        double K = Math.abs(wFinal) / SPIN_POWER;           // deg/s per unit turn power
        double[] absW = new double[W.length];
        for (int i = 0; i < W.length; i++) absW[i] = W[i] * sign;
        double tau;
        try {
            tau = SysId.fitTimeConstant(T, absW, 0, Math.abs(wFinal));
        } catch (IllegalArgumentException e) {
            tau = 0.15;
        }
        r.info.put("yawGain_degPerSecPerPower", K);
        r.info.put("tau_s", tau);
        r.info.put("loopDt_s", loopDt);

        // ---------------------------------------------------------- 2. kS
        status("2/4 breakaway (kS)");
        double u = 0, last = now(), kS = Double.NaN;
        int lastX = 0, lastY = 0;
        if (pinpoint != null) { pinpoint.update(); lastX = pinpoint.getEncoderX(); lastY = pinpoint.getEncoderY(); }
        while (u < 0.3) {
            checkActive();
            double t = now();
            double dt = Math.max(1e-3, t - last);
            u += 0.15 * dt;
            last = t;
            sasiu.setWheelPowers(u, u, u, u);
            boolean moving;
            double podTps = 0;
            if (pinpoint != null) {
                // robot movement read from the odometry pods (both axes: a mecanum may slip sideways at breakaway)
                pinpoint.update();
                int x = pinpoint.getEncoderX(), y = pinpoint.getEncoderY();
                podTps = Math.hypot(x - lastX, y - lastY) / dt;
                lastX = x; lastY = y;
                moving = podTps > KS_POD_TPS;
            } else {
                int n = 0;
                for (DcMotorEx m : wheels) if (Math.abs(m.getVelocity()) > 40) n++;
                moving = n >= 1;
            }
            log.put("u", u).put("podTps", podTps).put("moving", moving ? 1 : 0).send("kS");
            if (moving) { kS = u; break; }
        }
        stopAndSettle(0.6);
        if (Double.isNaN(kS)) {
            kS = 0; // nothing saw the robot move by 0.3 power (no Pinpoint?): leave kS off
            r.info.put("driveEncoders", 0.0);
        } else {
            r.info.put("kSraw", kS);
            kS *= 0.8; // a bit under breakaway: no creeping from tiny stick noise
        }

        // ---------------------------------------------------------- 3. balance
        status("3/4 straight-line balance");
        double b = 0;
        for (int round = 0; round < 2; round++) {
            double corr = 0;
            for (int dir : new int[]{+1, -1}) {
                Sasiu.DRIVE_BALANCE = b;
                double p = dir * LEG_POWER;
                List<Double> lt = new ArrayList<>(), lw = new ArrayList<>();
                double ls = now();
                while (now() - ls < LEG_TIME) {
                    checkActive();
                    sasiu.setWheelPowers(p, p, p, p);
                    lt.add(now() - ls); lw.add(sasiu.getYawRateDps());
                    log.put("yawRate", lw.get(lw.size() - 1)).put("balance", b).send("balance");
                }
                stopAndSettle(0.6);
                double drift = SysId.mean(SysId.window(SysId.toArray(lt), SysId.toArray(lw), 0.35, LEG_TIME));
                // left=p(1-b), right=p(1+b) acts like turn = -p*b  ->  yawRate += -sign*K*p*db
                corr += drift / (sign * K * p);
            }
            b = GainDesign.clip(b + corr / 2, -0.15, 0.15);
        }
        r.info.put("balance", b);

        // ---------------------------------------------------------- 4. heading PD
        status("4/4 heading-hold design + verification");
        Sasiu.DRIVE_KS = kS;
        Sasiu.DRIVE_BALANCE = b;
        Sasiu.TURN_YAW_SIGN = sign;
        final double kV = 1.0 / K, kA = tau / K;               // power per deg/s, power per deg/s^2
        double wn = GainDesign.chooseWn(kV, kA, loopDt, 0, 8);
        Refiner.Outcome best = Refiner.refine(
                new double[]{wn, 0.9}, new double[]{1.3, 1.2}, new double[]{0.75, 0.83},
                new double[]{1.0, 0.5}, new double[]{12, 1.3}, BUDGET,
                p -> evaluate(GainDesign.positionPD(0, kV, kA, p[0], p[1])));

        GainDesign.PositionPD g = GainDesign.positionPD(0, kV, kA, best.params[0], best.params[1]);
        Sasiu.HEADING_KP = g.kP;
        Sasiu.HEADING_KD = g.kD;
        r.gains.put("kS", kS);
        r.gains.put("balance", b);
        r.gains.put("headingKp", g.kP);
        r.gains.put("headingKd", g.kD);
        r.gains.put("turnYawSign", sign);
        r.info.put("wn", g.wn);
        r.info.put("zeta", g.zeta);
        r.info.put("evaluations", (double) best.evaluations);
        r.passed = passed = best.eval.pass;
        r.message = best.eval.summary + "  (turn on Sasiu.HEADING_LOCK in Dashboard to use heading hold)";
        return r;
    }

    /** Heading steps through the real Sasiu.Drive() heading-lock path. */
    private Refiner.Eval evaluate(GainDesign.PositionPD g) {
        Sasiu.HEADING_KP = g.kP;
        Sasiu.HEADING_KD = g.kD;
        Sasiu.HEADING_LOCK = true;
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double h0 = sasiu.getHeadingDeg(), worstOs = 0, worstSettle = 0;
        for (double off : new double[]{45, 0, 90, 0}) {
            double target = h0 + off;
            sasiu.holdHeading(target);
            List<Double> tl = new ArrayList<>(), yl = new ArrayList<>();
            double y0 = turelaodometrieNew.wrap180(sasiu.getHeadingDeg() - h0), ts = now();
            while (now() - ts < 1.5) {
                checkActive();
                sasiu.Drive(0, 0, 0);
                double rel = turelaodometrieNew.wrap180(sasiu.getHeadingDeg() - h0);
                tl.add(now() - ts); yl.add(rel);
                log.put("heading", rel).put("target", off).put("kP", g.kP).put("kD", g.kD).send("verify");
            }
            SysId.StepMetrics m = SysId.stepMetrics(SysId.toArray(tl), SysId.toArray(yl), y0, off, 2.0);
            double settle = Double.isNaN(m.settleTime) ? 2.0 : m.settleTime;
            e.cost += settle + m.overshoot / 5.0 + 0.2 * m.signChanges + m.steadyStateError / 2.0;
            worstOs = Math.max(worstOs, m.overshoot);
            worstSettle = Math.max(worstSettle, settle);
            if (m.signChanges > 2) { e.pass = false; why.append("oscillation; "); }
        }
        sasiu.setWheelPowers(0, 0, 0, 0);
        Sasiu.HEADING_LOCK = false;
        if (worstOs > MAX_OVERSHOOT_DEG) { e.pass = false; why.append("overshoot; "); }
        if (worstSettle > MAX_SETTLE_S) { e.pass = false; why.append("slow settle; "); }
        e.summary = why + String.format("wn=%.1f z=%.2f OS=%.1fdeg settle=%.2fs", g.wn, g.zeta, worstOs, worstSettle);
        status(String.format("eval cost=%.2f %s %s", e.cost, e.pass ? "PASS" : "fail", e.summary));
        return e;
    }
}
