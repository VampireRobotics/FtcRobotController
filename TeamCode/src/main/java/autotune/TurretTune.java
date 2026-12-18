package autotune;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import hardwareParts.TurelaBioBuzz;

/**
 * Turret auto-calibration for {@link TurelaBioBuzz} (motor + HBE analog absolute encoder on the motor shaft).
 * Gains are saved in GainStore section "turretBioBuzz" and loaded by TurelaBioBuzz.
 *
 * Fully automatic, no plant model is guessed:
 * 1. Slow power ramp each way   -> breakaway kS, and a direction sanity check
 * 2. Encoder noise at rest      -> aborts if the sensor is too noisy to hold a position
 * 3. Ultimate-gain search       -> the REAL control loop (loop rate, filter lag, motor) is driven with P only,
 *                                  kP is raised until the turret oscillates: Ku and the period Tu are measured.
 *                                  kFF is estimated from the peak speed of the saturated steps (0 if unreliable)
 * 4. Design from Ku / Tu        -> start kP = 0.15*Ku, kD = kP*0.125*Tu, kS = KS_START_FRAC*breakaway
 * 5. Steps + slow sweep with the real controller (HOLD mode), greedy refinement of f, Td/Tu, g
 *
 * Safety: the turret must start straight ahead (that position becomes 0); any reading (or the braking stop point
 * v^2 / 2*GUARD_DECEL_DPS2 ahead, confirmed GUARD_CONFIRM readings) beyond +/-LIMIT_DEG (+/-TEST_GUARD_DEG during the gain search) aborts and cuts power;
 * a candidate overshooting by more than RUNAWAY_DEG is stopped and the turret brought back slowly; verification
 * runs at most at TUNE_MAX_POWER; the gain search clamps
 * the power to max(TEST_MAX_POWER, breakaway + TEST_POWER_MARGIN), at most TEST_POWER_CEIL.
 *
 * Moduri cu UN SINGUR gain (AutoTune Turret kP / kD / kI / kFF): celelalte raman cum sunt (din cod sau din
 * fisier), doar gain-ul ales e cautat: SCAN_MULT x valoarea de acum (sau o valoare de pornire daca e 0), apoi
 * 2 puncte intre cel mai bun si vecinii lui. Costul e pe ce influenteaza gain-ul:
 *   kP, kD : pasi 15 / 45 grade (timp de asezare, depasire, oscilatii) + sweep lent;
 *   kI     : la fel, plus eroarea ramasa la oprire cantarita de 3 ori mai mult;
 *   kFF    : urmarire tinta in miscare (sinus +/-SINE_AMP_DEG, pana la SINE_AMP_DEG*SINE_W grade/s) + sweep.
 * Se salveaza doar daca cel mai bun candidat trece criteriile; se salveaza toate gain-urile (cel nou + restul).
 * Modul ALL salveaza kI = 0 (designul lui e PD si asa e verificat); dupa el se poate rula "kI" separat.
 */
public class TurretTune extends TuneProcedure {

    /** ALL = procedura completa de pana acum; restul = un singur gain. */
    public enum Mode { ALL, KP, KD, KI, KFF }

    private final Mode mode;

    public TurretTune() { this(Mode.ALL); }
    public TurretTune(Mode mode) { this.mode = mode; }

    // ---- moduri cu un singur gain ----
    /** Tinta in miscare pentru kFF: sinus de amplitudine SINE_AMP_DEG si pulsatie SINE_W (rad/s), SINE_S secunde. */
    public static double SINE_AMP_DEG = 40;
    public static double SINE_W = 2.5;
    public static double SINE_S = 5.0;
    /** kFF trece doar daca eroarea RMS pe sinus e sub atat. */
    public static double MAX_SINE_RMS_DEG = 8.0;
    /** kI: ponderea erorii ramase la oprire in cost. */
    public static double KI_SSE_WEIGHT = 3.0;
    private static final double[] MULT_KP = {0.5, 0.7, 1.0, 1.4, 2.0};
    private static final double[] MULT_KD = {0.0, 0.5, 1.0, 1.7, 2.8};
    private static final double[] MULT_KI = {0.0, 0.25, 0.5, 1.0, 2.0};
    private static final double[] MULT_KFF = {0.0, 0.5, 1.0, 1.6, 2.5};

    /**
     * Garda dura (grade turela): daca turela E sau, franand de acum, AR AJUNGE dincolo de atat, motorul se
     * opreste si autotune-ul se opreste. Testele merg pana la +/-45, cablurile permit -115..+135.
     */
    public static double LIMIT_DEG = 75;
    /**
     * Franarea turelei (grade/s^2) pentru distanta de oprire v^2 / (2 * GUARD_DECEL_DPS2). Masurat pe robot
     * 2026-12-16: de la -320 la ~0 grade/s in ~70 ms (~4500). Mai mic = garda opreste miscari normale
     * (cu 2500 a oprit o miscare normala de 520 grade/s spre tinta de 45).
     */
    public static double GUARD_DECEL_DPS2 = 4500;
    /**
     * Predictia trebuie sa fie dincolo de garda atatea citiri la rand: un glitch analogic izolat (salt de cateva
     * grade -> viteza falsa) nu opreste autotune-ul. Unghiul real dincolo de garda opreste imediat.
     */
    public static int GUARD_CONFIRM = 3;
    /** Puterea maxima in verificare / rafinare (TurelaBioBuzz.MAX_POWER din teleop poate fi mai mare). */
    public static double TUNE_MAX_POWER = 0.55;
    /**
     * Un candidat care depaseste tinta cu mai mult de atat (grade) e oprit pe loc: motor oprit, turela adusa
     * incet inapoi la 0, candidatul primeste cost mare. Nu se mai asteapta sa termine pasul.
     */
    public static double RUNAWAY_DEG = 15;
    public static double RAMP_PER_S = 0.15;
    public static double MAX_BREAKAWAY = 0.65;
    public static double MAX_OVERSHOOT_DEG = 6.0;
    public static double MAX_SETTLE_S = 0.9;
    public static double MAX_SWEEP_RMS_DEG = 5.0;
    public static int BUDGET = 14;

    /** Ultimate-gain search. */
    public static double TEST_STEP_DEG = 15;
    /**
     * Putere maxima in cautarea de gain: cel putin TEST_MAX_POWER, dar si cel putin breakaway + TEST_POWER_MARGIN
     * (sub frecarea statica turela abia se misca si Ku / kFF ies gresite), fara sa treaca de TEST_POWER_CEIL.
     */
    public static double TEST_MAX_POWER = 0.30;
    public static double TEST_POWER_MARGIN = 0.20;
    public static double TEST_POWER_CEIL = 0.65;
    /** kS de pornire, ca fractiune din breakaway (frecarea in miscare e de obicei 60-80% din cea statica). */
    public static double KS_START_FRAC = 0.7;
    public static double TEST_GUARD_DEG = 50;
    public static double KP_CEIL = 0.6;
    public static double KP_GROWTH = 1.35;
    public static int KU_MAX_TRIALS = 18;
    public static double MAX_NOISE_RMS_DEG = 1.0;

    private TurelaBioBuzz turret;
    private double oP, oI, oD, oFF, oS, oBias;
    private double oMaxPower, oDb, oDbExit;
    private double loopSum = 0;
    private int loopN = 0;
    private boolean passed = false;
    private double kSbreakMeasured = 0.3;
    private int guardHits = 0;

    /** Candidat oprit pentru ca a depasit tinta cu peste RUNAWAY_DEG. */
    private static final class Runaway extends RuntimeException {
        Runaway(String msg) { super(msg); }
    }

    @Override public String name() { return mode == Mode.ALL ? "Turret" : "Turret " + gainKey(); }
    @Override public String section() { return GainStore.TURRET_BIOBUZZ; }
    @Override public String logName() { return mode == Mode.ALL ? section() : section() + "_" + gainKey(); }

    @Override public String[] checklist() {
        String zero = hardwareParts.hbeBiobuzz.isCalibrated()
                ? "Turret within ~30 deg of straight ahead before INIT (HBE zero calibrated: finds the true 0)"
                : "Turret pointing STRAIGHT AHEAD before INIT (becomes 0 deg; HBE zero NOT calibrated)";
        if (mode != Mode.ALL) {
            return new String[]{
                    zero,
                    "Turret free to swing +/-60 deg, cables clear",
                    String.format("Tunes ONLY %s (now %.6g); the other gains stay as they are. ~1.5-2.5 min",
                            gainKey(), getGain()),
                    mode == Mode.KFF ? "The turret will follow a moving target (+/-" + (int) SINE_AMP_DEG + " deg)"
                            : "Steps to +/-15 and +/-45 deg; a bad candidate is stopped and brought back"};
        }
        return new String[]{
                zero,
                "Turret free to swing +/-60 deg, cables clear (HBE in the analog port \"absolutehbe\")",
                "Takes ~2 min; the turret will oscillate a little during the gain search",
                "Saves kI = 0 (PD design); run \"AutoTune Turret kI\" afterwards if you want an integrator"};
    }

    private String gainKey() {
        switch (mode) {
            case KP: return "kP";
            case KD: return "kD";
            case KI: return "kI";
            case KFF: return "kFF";
            default: return "all";
        }
    }

    private double getGain() {
        switch (mode) {
            case KP: return TurelaBioBuzz.kP;
            case KD: return TurelaBioBuzz.kD;
            case KI: return TurelaBioBuzz.kI;
            case KFF: return TurelaBioBuzz.kFF;
            default: return Double.NaN;
        }
    }

    private void setGain(double v) {
        switch (mode) {
            case KP: TurelaBioBuzz.kP = v; break;
            case KD: TurelaBioBuzz.kD = v; break;
            case KI: TurelaBioBuzz.kI = v; break;
            case KFF: TurelaBioBuzz.kFF = v; break;
            default: break;
        }
    }

    @Override protected void setup(HardwareMap hw) {
        turret = new TurelaBioBuzz(hw);
        turret.init(); // pozitia de acum = 0
        oP = TurelaBioBuzz.kP; oI = TurelaBioBuzz.kI; oD = TurelaBioBuzz.kD;
        oFF = TurelaBioBuzz.kFF; oS = TurelaBioBuzz.kS; oBias = TurelaBioBuzz.kBias;
        oMaxPower = TurelaBioBuzz.MAX_POWER;
        oDb = TurelaBioBuzz.DEADBAND_DEG; oDbExit = TurelaBioBuzz.DEADBAND_EXIT_DEG;
        TurelaBioBuzz.MAX_POWER = Math.min(oMaxPower, TUNE_MAX_POWER);
    }

    private void restoreTestOverrides() {
        TurelaBioBuzz.MAX_POWER = Math.min(oMaxPower, TUNE_MAX_POWER);
        TurelaBioBuzz.DEADBAND_DEG = oDb;
        TurelaBioBuzz.DEADBAND_EXIT_DEG = oDbExit;
    }

    @Override protected void stopHardware() {
        turret.disable();
        setBulkCaching(LynxModule.BulkCachingMode.AUTO); // ce seteaza TuneRunner pentru celelalte mecanisme
        restoreTestOverrides();
        TurelaBioBuzz.MAX_POWER = oMaxPower;
        if (!passed) {
            TurelaBioBuzz.kP = oP; TurelaBioBuzz.kD = oD; TurelaBioBuzz.kFF = oFF; TurelaBioBuzz.kS = oS;
            TurelaBioBuzz.kBias = oBias; TurelaBioBuzz.kI = oI;
        } else if (mode == Mode.ALL) {
            TurelaBioBuzz.kI = 0; // ALL a verificat (si salvat) controlerul fara integrator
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

    /**
     * Fara bulk caching cat ruleaza turela: HBE e citit de thread-ul TurelaBioBuzz la ~3 ms, iar cache-ul
     * comun (AUTO) cu thread-ul principal dadea valori vechi (acelasi unghi 2-3 loop-uri la rand, apoi salt).
     */
    private void setBulkCaching(LynxModule.BulkCachingMode mode) {
        for (LynxModule hub : op.hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(mode);
    }

    @Override protected Result run() throws InterruptedException {
        if (mode != Mode.ALL) return runSingle();
        Result r = new Result();
        setBulkCaching(LynxModule.BulkCachingMode.OFF);

        // ---------------------------------------------------------- 1. breakaway
        status("1/4 breakaway (static friction)");
        double[] breakaway = new double[2];
        int idx = 0;
        for (int dir : new int[]{+1, -1}) {
            hold(0.4);
            double a0 = angle(), u = 0, last = now();
            double vMin = Double.MAX_VALUE, vMax = -Double.MAX_VALUE;
            while (true) {
                checkActive();
                double t = now();
                u += RAMP_PER_S * (t - last);
                last = t;
                if (u >= MAX_BREAKAWAY) {
                    turret.setRawPower(0);
                    String diag = String.format("HBE voltage %.3f..%.3f V", vMin, vMax);
                    if (vMax < 0.02)
                        throw new Abort("HBE reads ~0 V (" + diag + "): analog port \"absolutehbe\" unplugged / wrong port in the config");
                    throw new Abort("turret did not move up to power " + MAX_BREAKAWAY + " (" + diag
                            + "). If it physically did not move: motorTurela power cable / port, or too much friction "
                            + "(raise TurretTune.MAX_BREAKAWAY). If it DID move: HBE not coupled to the shaft");
                }
                drive(dir * u);
                double a = angle();
                double ev = turret.getEncoderVoltage();
                vMin = Math.min(vMin, ev); vMax = Math.max(vMax, ev);
                log.put("angle", a).put("power", dir * u).put("vel", turret.turretVelDegS)
                        .put("encV", ev).send("breakaway");
                if (Math.abs(a - a0) > 0.7) {
                    require(Math.signum(a - a0) == dir, "positive power moved the turret NEGATIVE: check ENCODER_DIR first "
                            + "(Test Turela BioBuzz Senzor: angle must grow to the LEFT), then MOTOR_DIR, and run again");
                    break;
                }
            }
            breakaway[idx++] = u;
        }
        hold(0.4);
        double kSbreak = (breakaway[0] + breakaway[1]) / 2;
        kSbreakMeasured = kSbreak;
        // forta constanta intr-o parte (cabluri): breakaway diferit pe cele doua sensuri -> bias
        double kBias = (breakaway[0] - breakaway[1]) / 2;
        TurelaBioBuzz.kBias = kBias;
        r.gains.put("kBias", kBias);
        r.info.put("breakawayPos", breakaway[0]);
        r.info.put("breakawayNeg", breakaway[1]);

        // ---------------------------------------------------------- 2. sensor noise at rest
        status("2/5 encoder noise at rest");
        double noiseRms = measureNoise(r);

        // ---------------------------------------------------------- 3. ultimate-gain search (real loop, P only)
        status("3/5 gain search (the turret will oscillate a little)");
        TurelaBioBuzz.kS = 0;
        TurelaBioBuzz.kI = 0; // P pur, ca sa se vada oscilatia limita
        TurelaBioBuzz.kD = 0;
        TurelaBioBuzz.kFF = 0;
        TurelaBioBuzz.DEADBAND_DEG = 0.2;
        TurelaBioBuzz.DEADBAND_EXIT_DEG = 0.4;
        final double testPower = Math.min(TEST_POWER_CEIL, Math.max(TEST_MAX_POWER, kSbreak + TEST_POWER_MARGIN));
        r.info.put("testPower", testPower);
        TurelaBioBuzz.MAX_POWER = testPower;
        turret.holdAt(0);

        double thr = Math.max(1.0, 6 * noiseRms);
        double kP = Math.max(0.002, 1.3 * kSbreak / TEST_STEP_DEG); // smallest gain that beats stiction on the step
        double ku = Double.NaN, tu = Double.NaN, vPeakBest = 0;
        int trials = 0;
        for (; trials < KU_MAX_TRIALS && kP <= KP_CEIL; trials++) {
            Trial tr = gainTrial(kP, trials % 2 == 0 ? 1 : -1, thr, testPower);
            if (tr.saturated && !tr.limited) vPeakBest = Math.max(vPeakBest, tr.vPeak); // capped by the governor = not the motor's speed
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
        if (vPeakBest > 20 && testPower > kSbreak) {
            kFFest = Math.max(0, Math.min(0.003, 0.7 * (testPower - kSbreak) / vPeakBest));
        }
        r.info.put("peakSpeedDegPerS", vPeakBest);
        r.info.put("speedLimitDegPerS", turret.speedLimitDegPerS);
        r.info.put("forcedAccepts", (double) turret.forcedAccepts);
        r.info.put("kFFest", kFFest);

        // ---------------------------------------------------------- 4/5. design from Ku/Tu + verify + refine
        status("4/5 closed-loop verification + refinement");
        restoreTestOverrides();
        final double kuF = ku, tuF = tu, kFFF = kFFest, kSb = kSbreak;
        Refiner.Outcome best = Refiner.refine(
                new double[]{0.15, 0.125, KS_START_FRAC}, new double[]{1.4, 1.6, 1.25}, new double[]{0.75, 0.65, 0.75},
                new double[]{0.05, 0.03, 0.2}, new double[]{0.5, 0.30, 1.0}, BUDGET,
                p -> evaluate(designGains(kuF, tuF, kFFF, kSb, p)));

        GainDesign.PositionPD g = designGains(kuF, tuF, kFFF, kSb, best.params);
        setGains(g);
        r.gains.put("kP", g.kP);
        r.gains.put("kI", 0.0); // verificat fara integrator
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

    /** Zgomotul unghiului in repaus (grade rms); opreste tune-ul daca e prea mare ca turela sa tina o pozitie. */
    private double measureNoise(Result r) {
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
                "turret angle noise at rest %.2f deg rms (> %.1f): analog HBE wiring / ground / power; "
                        + "the turret cannot hold a position with this sensor", noiseRms, MAX_NOISE_RMS_DEG));
        return noiseRms;
    }

    // ================================================================== un singur gain

    private Result runSingle() {
        Result r = new Result();
        setBulkCaching(LynxModule.BulkCachingMode.OFF);
        String key = gainKey();
        double v0 = getGain();
        // fara faza de breakaway: frecarea statica estimata din kS (folosita doar la readucerea dupa un candidat oprit)
        kSbreakMeasured = Math.max(0.15, Math.min(0.55, TurelaBioBuzz.kS / KS_START_FRAC));

        status("1/3 encoder noise at rest");
        measureNoise(r);
        turret.holdAt(0);
        double ts = now();
        while (now() - ts < 1.0) { checkActive(); turret.update(null); angleGuard(); }

        double seed;
        double[] mult;
        switch (mode) {
            case KP:  seed = v0 > 0 ? v0 : 0.012;                          mult = MULT_KP;  break;
            case KD:  seed = v0 > 0 ? v0 : 0.05 * TurelaBioBuzz.kP;        mult = MULT_KD;  break;
            case KI:  seed = v0 > 0 ? v0 : 1.0 * TurelaBioBuzz.kP;         mult = MULT_KI;  break;
            default:  seed = v0 > 0 ? v0 : 1.5e-4;                         mult = MULT_KFF; break;
        }

        List<Double> vals = new ArrayList<>();
        List<Refiner.Eval> evs = new ArrayList<>();
        int n = 0, total = mult.length + 2;
        for (double m : mult) {
            double v = m * seed;
            status(String.format("2/3 %s candidate %d/%d: %.6g", key, ++n, total, v));
            vals.add(v);
            evs.add(evaluateSingle(v));
        }
        // rafinare: intre cel mai bun si fiecare vecin (geometric daca ambele > 0)
        int bi = bestIndex(vals, evs);
        List<Double> sorted = new ArrayList<>(vals);
        java.util.Collections.sort(sorted);
        int si = sorted.indexOf(vals.get(bi));
        double bv = vals.get(bi);
        for (int nb : new int[]{si - 1, si + 1}) {
            if (nb < 0 || nb >= sorted.size()) continue;
            double o = sorted.get(nb);
            double mid = (o > 0 && bv > 0) ? Math.sqrt(o * bv) : (o + bv) / 2;
            if (vals.contains(mid)) continue;
            status(String.format("3/3 %s refine %d/%d: %.6g", key, ++n, total, mid));
            vals.add(mid);
            evs.add(evaluateSingle(mid));
        }

        bi = bestIndex(vals, evs);
        double best = vals.get(bi);
        Refiner.Eval be = evs.get(bi);
        setGain(best);
        turret.holdAt(0);

        // se salveaza TOATE gain-urile (sectiunea din fisier e rescrisa intreaga): cel nou + restul cum sunt
        r.gains.put("kP", TurelaBioBuzz.kP);
        r.gains.put("kI", TurelaBioBuzz.kI);
        r.gains.put("kD", TurelaBioBuzz.kD);
        r.gains.put("kFF", TurelaBioBuzz.kFF);
        r.gains.put("kS", TurelaBioBuzz.kS);
        r.gains.put("kBias", TurelaBioBuzz.kBias);
        r.info.put(key + "_before", v0);
        r.info.put(key + "_seed", seed);
        r.info.put("bestCost", be.cost);
        r.info.put("evaluations", (double) vals.size());
        for (int i = 0; i < vals.size(); i++) {
            r.info.put(String.format("cand%02d_%s", i, key), vals.get(i));
            r.info.put(String.format("cand%02d_cost", i), evs.get(i).cost);
        }
        r.passed = passed = be.pass;
        r.message = String.format("%s %.6g -> %.6g. %s", key, v0, best, be.summary);
        return r;
    }

    /** Cel mai mic cost dintre candidatii care trec; daca niciunul nu trece, cel mai mic cost. */
    private static int bestIndex(List<Double> vals, List<Refiner.Eval> evs) {
        int bi = -1;
        for (int i = 0; i < evs.size(); i++) {
            if (!evs.get(i).pass) continue;
            if (bi < 0 || evs.get(i).cost < evs.get(bi).cost) bi = i;
        }
        if (bi >= 0) return bi;
        bi = 0;
        for (int i = 1; i < evs.size(); i++) if (evs.get(i).cost < evs.get(bi).cost) bi = i;
        return bi;
    }

    private Refiner.Eval evaluateSingle(double v) {
        setGain(v);
        try {
            return evaluateCurrent();
        } catch (Runaway rw) {
            recoverToZero();
            Refiner.Eval e = new Refiner.Eval();
            e.cost = 100;
            e.pass = false;
            e.summary = "RUNAWAY " + rw.getMessage() + String.format(" %s=%.6g", gainKey(), v);
            status("eval STOPPED: " + e.summary);
            return e;
        }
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
        double predicted = stopPoint();
        guardHits = Math.abs(predicted) > TEST_GUARD_DEG ? guardHits + 1 : 0;
        if (Math.abs(turret.angleDeg) > TEST_GUARD_DEG || guardHits >= GUARD_CONFIRM) {
            turret.setRawPower(0);
            throw new Abort(String.format("turret at %.0f deg heading to %.0f during the gain search", turret.angleDeg, predicted));
        }
    }

    /** One P-only step of +/-TEST_STEP_DEG with the real loop; reports whether it keeps oscillating. */
    private Trial gainTrial(double kP, int dir, double thr, double testPower) {
        TurelaBioBuzz.kP = kP;
        turret.holdAt(0);
        double ts = now();
        while (now() - ts < 0.6) { checkActive(); turret.update(null); testGuard(); }
        double y0 = turret.angleDeg;
        double target = dir * TEST_STEP_DEG;
        turret.holdAt(target);

        List<Double> tl = new ArrayList<>(), al = new ArrayList<>();
        int hits0 = turret.speedLimitHits;
        ts = now();
        while (now() - ts < 1.4) {
            checkActive();
            turret.update(null);
            testGuard();
            tl.add(now() - ts);
            al.add(turret.angleDeg);
            log.put("angle", turret.angleDeg).put("target", target).put("error", turret.errorDeg)
                    .put("power", turret.power).put("vel", turret.turretVelDegS).put("vLimit", turret.speedLimitDegPerS)
                    .put("kP", kP).put("encV", turret.voltage).put("hbeRaw", turret.hbeRawDeg)
                    .put("glitches", turret.glitchCount).put("sampleMs", turret.sampleMs).send("gain");
        }
        int n = tl.size();
        Trial tr = new Trial();
        tr.limited = turret.speedLimitHits > hits0;
        if (n < 10) return tr;
        loopSum += 1.4 / n;
        loopN++;
        double[] T = SysId.toArray(tl), A = SysId.toArray(al);

        tr.saturated = kP * Math.abs(target - y0) >= testPower;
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
        TurelaBioBuzz.kP = g.kP;
        TurelaBioBuzz.kD = g.kD;
        TurelaBioBuzz.kFF = g.kFF;
        TurelaBioBuzz.kS = g.kS;
    }

    /** Uses the real controller (HOLD mode at fixed targets). */
    private Refiner.Eval evaluate(GainDesign.PositionPD g) {
        try {
            return evaluateSteps(g);
        } catch (Runaway rw) {
            recoverToZero();
            Refiner.Eval e = new Refiner.Eval();
            e.cost = 100;
            e.pass = false;
            e.summary = "RUNAWAY " + rw.getMessage() + String.format(" kP=%.4f kD=%.5f kS=%.3f", g.kP, g.kD, g.kS);
            status("eval STOPPED: " + e.summary);
            return e;
        }
    }

    private Refiner.Eval evaluateSteps(GainDesign.PositionPD g) {
        setGains(g);
        return evaluateCurrent();
    }

    /**
     * Evalueaza controlerul cu gain-urile de ACUM (TurelaBioBuzz statics). Pasii (nu la kFF: in HOLD fara viteza
     * de tinta kFF nu lucreaza), sweep-ul lent si, la kFF, sinusul. kI: eroarea ramasa la oprire cantareste mai mult.
     */
    private Refiner.Eval evaluateCurrent() {
        Refiner.Eval e = new Refiner.Eval();
        e.cost = 0;
        e.pass = true;
        StringBuilder why = new StringBuilder();
        double band = TurelaBioBuzz.DEADBAND_EXIT_DEG;
        final double kP = TurelaBioBuzz.kP, kD = TurelaBioBuzz.kD, kS = TurelaBioBuzz.kS;
        final double kI = TurelaBioBuzz.kI, kFF = TurelaBioBuzz.kFF;

        double[] targets = mode == Mode.KFF ? new double[0] : new double[]{15, -15, 45, -45, 0};
        double worstOs = 0, worstSettle = 0, worstSse = 0;
        for (double target : targets) {
            turret.holdAt(target);
            List<Double> tl = new ArrayList<>(), yl = new ArrayList<>();
            double y0 = turret.angleDeg, ts = now();
            while (now() - ts < 1.8) {
                checkActive();
                turret.update(null);
                angleGuard();
                double past = Math.signum(target - y0) * (turret.angleDeg - target); // >0 = dincolo de tinta
                if (target != y0 && past > RUNAWAY_DEG) {
                    turret.setRawPower(0);
                    throw new Runaway(String.format("overshoot %.0f deg past %.0f", past, target));
                }
                tl.add(now() - ts); yl.add(turret.angleDeg);
                log.put("angle", turret.angleDeg).put("target", target).put("error", turret.errorDeg)
                        .put("power", turret.power).put("vel", turret.turretVelDegS).put("vLimit", turret.speedLimitDegPerS)
                        .put("kP", kP).put("kD", kD).put("kS", kS).put("kI", kI).put("kFF", kFF)
                        .put("encV", turret.voltage)
                        .put("hbeRaw", turret.hbeRawDeg).put("glitches", turret.glitchCount)
                        .put("sampleMs", turret.sampleMs).send("verify");
            }
            SysId.StepMetrics m = SysId.stepMetrics(SysId.toArray(tl), SysId.toArray(yl), y0, target, band);
            double settle = Double.isNaN(m.settleTime) ? 2.0 : m.settleTime;
            double sse = Double.isNaN(m.steadyStateError) ? 0 : m.steadyStateError;
            e.cost += settle + m.overshoot / 5.0 + 0.2 * m.signChanges + sse / 2.0;
            if (mode == Mode.KI) e.cost += KI_SSE_WEIGHT * sse;
            worstOs = Math.max(worstOs, m.overshoot);
            worstSettle = Math.max(worstSettle, settle);
            worstSse = Math.max(worstSse, sse);
            if (m.signChanges > 2) { e.pass = false; why.append("oscillation; "); }
        }

        // slow sweep -30 -> +30 at 30 deg/s: tracking quality (cu viteza tintei, ca in TRACKING)
        turret.holdAt(-30);
        double ts = now();
        while (now() - ts < 1.0) { checkActive(); turret.update(null); angleGuard(); }
        double sumSq = 0;
        int n = 0;
        ts = now();
        while (now() - ts < 2.0) {
            checkActive();
            double t = now() - ts;
            turret.followAt(-30 + 30 * t, 30);
            turret.update(null);
            angleGuard();
            if (t > 0.3 && Math.abs(turret.errorDeg) > RUNAWAY_DEG) {
                turret.setRawPower(0);
                throw new Runaway(String.format("sweep error %.0f deg", turret.errorDeg));
            }
            if (t > 0.3) { sumSq += turret.errorDeg * turret.errorDeg; n++; }
            log.put("angle", turret.angleDeg).put("target", turret.targetDeg).put("error", turret.errorDeg)
                    .put("power", turret.power).put("vel", turret.turretVelDegS).send("sweep");
        }
        double rms = Math.sqrt(sumSq / Math.max(1, n));
        e.cost += rms / 3.0;

        // kFF: tinta in miscare continua (sinus), cu viteza ei data controlerului
        double sineRms = Double.NaN;
        if (mode == Mode.KFF) {
            turret.holdAt(0);
            ts = now();
            while (now() - ts < 0.8) { checkActive(); turret.update(null); angleGuard(); }
            double sq = 0;
            int k = 0;
            ts = now();
            while (now() - ts < SINE_S) {
                checkActive();
                double t = now() - ts;
                double pos = SINE_AMP_DEG * Math.sin(SINE_W * t);
                double rate = SINE_AMP_DEG * SINE_W * Math.cos(SINE_W * t);
                turret.followAt(pos, rate);
                turret.update(null);
                angleGuard();
                if (t > 0.3 && Math.abs(turret.errorDeg) > RUNAWAY_DEG) {
                    turret.setRawPower(0);
                    throw new Runaway(String.format("sine error %.0f deg", turret.errorDeg));
                }
                if (t > 0.3) { sq += turret.errorDeg * turret.errorDeg; k++; }
                log.put("angle", turret.angleDeg).put("target", turret.targetDeg).put("error", turret.errorDeg)
                        .put("power", turret.power).put("vel", turret.turretVelDegS).put("rate", rate)
                        .put("kFF", kFF).send("sine");
            }
            sineRms = Math.sqrt(sq / Math.max(1, k));
            e.cost += sineRms;
            if (sineRms > MAX_SINE_RMS_DEG) { e.pass = false; why.append("poor moving-target tracking; "); }
        }

        turret.holdAt(0);
        ts = now();
        while (now() - ts < 0.8) { checkActive(); turret.update(null); angleGuard(); }

        if (worstOs > MAX_OVERSHOOT_DEG) { e.pass = false; why.append("overshoot; "); }
        if (worstSettle > MAX_SETTLE_S) { e.pass = false; why.append("slow settle; "); }
        if (rms > MAX_SWEEP_RMS_DEG) { e.pass = false; why.append("poor tracking; "); }
        e.summary = why + String.format("kP=%.4f kI=%.4f kD=%.5f kFF=%.3g kS=%.3f OS=%.1fdeg settle=%.2fs "
                        + "SSE=%.2fdeg sweepRMS=%.1fdeg%s",
                kP, kI, kD, kFF, kS, worstOs, worstSettle, worstSse, rms,
                Double.isNaN(sineRms) ? "" : String.format(" sineRMS=%.1fdeg", sineRms));
        status(String.format("eval cost=%.2f %s %s", e.cost, e.pass ? "PASS" : "fail", e.summary));
        return e;
    }

    /** Unde s-ar opri turela daca ar frana de acum (grade turela). */
    private double stopPoint() {
        double v = turret.turretVelDegS;
        return turret.angleDeg + v * Math.abs(v) / (2.0 * GUARD_DECEL_DPS2);
    }

    /** Garda dura cu predictie: unde s-ar opri turela daca franeaza acum. */
    private void angleGuard() {
        double a = turret.angleDeg;
        double predicted = stopPoint();
        guardHits = Math.abs(predicted) > LIMIT_DEG ? guardHits + 1 : 0;
        if (Math.abs(a) > LIMIT_DEG || guardHits >= GUARD_CONFIRM) {
            turret.setRawPower(0);
            throw new Abort(String.format("turret at %.0f deg heading to %.0f (guard +/-%.0f): stopped", a, predicted, LIMIT_DEG));
        }
    }

    /** Dupa un candidat oprit: asteapta sa se opreasca, apoi o aduce incet (open-loop, sub 60 deg/s) la 0. */
    private void recoverToZero() {
        turret.setRawPower(0);
        double ts = now();
        while (now() - ts < 1.0) {
            checkActive();
            turret.readAngleDeg();
            if (Math.abs(turret.turretVelDegS) < 10 && now() - ts > 0.3) break;
        }
        double u = Math.min(TUNE_MAX_POWER, kSbreakMeasured + 0.08);
        ts = now();
        while (true) {
            checkActive();
            double a = turret.readAngleDeg();
            if (Math.abs(a) > LIMIT_DEG) {
                turret.setRawPower(0);
                throw new Abort(String.format("turret at %.0f deg after a stopped candidate: put it straight and re-run", a));
            }
            if (Math.abs(a) < 3.0) break;
            if (now() - ts > 6.0) {
                turret.setRawPower(0);
                throw new Abort("could not bring the turret back to 0 after a stopped candidate");
            }
            boolean tooFast = Math.abs(turret.turretVelDegS) > 60 && Math.signum(turret.turretVelDegS) == -Math.signum(a);
            drive(tooFast ? 0.0 : -Math.signum(a) * u);
            log.put("angle", a).put("power", turret.power).put("vel", turret.turretVelDegS).send("recover");
        }
        turret.setRawPower(0);
        turret.holdAt(0);
    }
}
