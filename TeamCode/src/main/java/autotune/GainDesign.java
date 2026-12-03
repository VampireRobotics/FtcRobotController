package autotune;

/**
 * Turns identified plant models into controller gains. Pure Java (unit-testable).
 */
public final class GainDesign {

    private GainDesign() {}

    public static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // ================================================================== FLYWHEEL (ShooterPSV)

    public static final class Flywheel {
        /** Gains in ShooterPSV units: power = kS + kV*(T/MAX) + kP*(err/MAX) + kI*integral(err/MAX). */
        public double kS, kV, kP, kI;
        /** EMA coefficient for the velocity filter (ShooterPSV.VEL_ALPHA). */
        public double velAlpha;
        /** Chosen closed-loop time constant (s). */
        public double tauClosed;
    }

    /**
     * @param kS         static power (12 V normalized)
     * @param kVperRpm   power per RPM (12 V normalized)
     * @param tau        open-loop time constant (s)
     * @param rawNoiseRpm std-dev of the unfiltered RPM reading at steady state
     * @param loopDt     average loop period (s)
     * @param maxRpm     ShooterPSV.MOTOR_MAX_RPM (unit scale of kV/kP)
     * @param speedup    how many times faster than open loop the closed loop should be (default 4)
     */
    public static Flywheel flywheel(double kS, double kVperRpm, double tau, double rawNoiseRpm,
                                    double loopDt, double maxRpm, double speedup) {
        Flywheel g = new Flywheel();
        g.kS = Math.max(0, kS);
        g.kV = kVperRpm * maxRpm;

        double tauCl = tau / Math.max(1.0, speedup);
        // EMA lag ~ dt*(1-a)/a must stay below tauCl/3  =>  a >= dt / (tauCl/3 + dt)
        g.velAlpha = clip(loopDt / (tauCl / 3.0 + loopDt), 0.1, 0.8);
        double filterLag = loopDt * (1 - g.velAlpha) / g.velAlpha;
        tauCl = Math.max(tauCl, 3.0 * filterLag);
        g.tauClosed = tauCl;

        // P-only first-order loop: tau_cl = tau / (1 + K*kP), K = 1/kV  =>  kP = kV*(tau/tau_cl - 1)
        double kP = g.kV * (tau / tauCl - 1.0);

        // noise cap: power jitter from the filtered speed noise must stay below 0.04
        double filteredNoise = rawNoiseRpm * Math.sqrt(g.velAlpha / (2.0 - g.velAlpha));
        if (filteredNoise > 1e-6) kP = Math.min(kP, 0.04 * maxRpm / filteredNoise);

        g.kP = clip(kP, 0.0, 20.0);
        g.kI = 0.0;
        return g;
    }

    /** Integral gain that cancels the plant pole (Ti = tau), in ShooterPSV units. */
    public static double flywheelKi(double kP, double tau) {
        return tau > 0 ? kP / tau : 0.0;
    }

    // ================================================================== POSITION PD (turret, heading)

    public static final class PositionPD {
        public double kP, kD, kFF, kS;
        public double wn, zeta;
    }

    /**
     * Pole placement for a position loop on the plant  u = kS*sgn(v) + kV*v + kA*a.
     * Closed loop with u = kP*e + kD*de/dt (+kS*sgn(e)):  kA s^2 + (kV + kD) s + kP = 0
     *   =>  kP = kA*wn^2,   kD = 2*zeta*wn*kA - kV  (>= 0).
     * kFF = kV is the power per unit/s that exactly cancels a velocity disturbance (robot yaw rate).
     */
    public static PositionPD positionPD(double kS, double kV, double kA, double wn, double zeta) {
        PositionPD g = new PositionPD();
        g.wn = wn;
        g.zeta = zeta;
        g.kS = Math.max(0, kS);
        g.kP = Math.max(0, kA) * wn * wn;
        g.kD = Math.max(0, 2.0 * zeta * wn * kA - kV);
        g.kFF = Math.max(0, kV);
        return g;
    }

    /**
     * Natural frequency to aim for: fast relative to the mechanical time constant (kA/kV) but
     * limited by the loop rate and by any measurement filter lag.
     */
    public static double chooseWn(double kV, double kA, double loopDt, double filterLag, double maxWn) {
        double tau = (kV > 1e-9) ? kA / kV : 0.1;
        double wn = 2.5 / Math.max(tau, 1e-3);
        wn = Math.min(wn, Math.PI / (10.0 * Math.max(loopDt, 1e-3)));   // >= 20 samples per period
        if (filterLag > 1e-6) wn = Math.min(wn, 1.0 / (4.0 * filterLag));
        return clip(wn, 1.0, maxWn);
    }

    // ================================================================== SDK velocity PIDF

    public static final class SdkPidf {
        public double p, i, d, f;
    }

    /**
     * Official FTC / REV procedure for RUN_USING_ENCODER velocity PIDF:
     * F = 32767 / maxTicksPerSecond, P = 0.1*F, I = 0.1*P, D = 0.
     */
    public static SdkPidf sdkVelocity(double maxTicksPerSec) {
        SdkPidf g = new SdkPidf();
        g.f = 32767.0 / Math.max(1.0, maxTicksPerSec);
        g.p = 0.1 * g.f;
        g.i = 0.1 * g.p;
        g.d = 0.0;
        return g;
    }
}
