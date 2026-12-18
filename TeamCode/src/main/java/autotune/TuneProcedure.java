package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Base class of one automatic calibration. Subclasses implement setup() (hardware, called in INIT),
 * run() (the whole procedure, no driver input) and stopHardware() (always called afterwards).
 *
 * Safety rules shared by every tuner live here: the OpMode stopping, timeouts, position limits and
 * "nothing moved" checks all throw {@link Abort}, and the runner always cuts motor power.
 */
public abstract class TuneProcedure {

    /** Thrown to stop a procedure early. The message is shown to the drive team. */
    public static class Abort extends RuntimeException {
        public Abort(String msg) { super(msg); }
    }

    /** Outcome of a run. Gains are saved only when {@link #passed} is true. */
    public static class Result {
        public boolean passed;
        public String message = "";
        public final Map<String, Double> gains = new LinkedHashMap<>();
        public final Map<String, Double> info = new LinkedHashMap<>();
    }

    public static double MIN_START_VOLTAGE = 11.5;

    protected LinearOpMode op;
    protected Telemetry telemetry;
    protected TuneLog log;
    private VoltageSensor[] batteries;
    private long t0Nanos;

    /** Name shown on the Driver Station and used for the gain-file section / log file name. */
    public abstract String name();

    /** Section key in biobuzz_gains.json. */
    public abstract String section();

    /** Log file name prefix (default: the section). */
    public String logName() { return section(); }

    /** What the drive team must check before pressing START. */
    public abstract String[] checklist();

    protected abstract void setup(HardwareMap hw);

    protected abstract Result run() throws InterruptedException;

    /** Must cut power to every actuator the procedure touched. */
    protected abstract void stopHardware();

    // ------------------------------------------------------------------ called by TuneRunner

    final void attach(LinearOpMode op) {
        this.op = op;
        this.telemetry = op.telemetry;
        batteries = op.hardwareMap.getAll(VoltageSensor.class).toArray(new VoltageSensor[0]);
        setup(op.hardwareMap);
    }

    final Result execute() throws InterruptedException {
        log = new TuneLog(logName());
        t0Nanos = System.nanoTime();
        try {
            double v = voltage();
            if (v > 1 && v < MIN_START_VOLTAGE) {
                Result r = new Result();
                r.message = String.format("Battery %.2f V < %.1f V: charge it first.", v, MIN_START_VOLTAGE);
                return r;
            }
            return run();
        } catch (Abort a) {
            Result r = new Result();
            r.message = "ABORTED: " + a.getMessage();
            return r;
        } catch (RuntimeException e) {
            // any other crash (bad fit, hardware error, ...) fails only THIS mechanism, the runner goes on to the next
            Result r = new Result();
            r.message = "CRASHED: " + e.getClass().getSimpleName() + ": " + e.getMessage();
            return r;
        } finally {
            try {
                stopHardware();
            } catch (RuntimeException e) {
                // a failing stop must not skip the log close nor kill the remaining procedures
                telemetry.addLine("!! " + name() + " stopHardware failed: " + e.getMessage());
                telemetry.update();
            } finally {
                log.close();
            }
        }
    }

    // ------------------------------------------------------------------ helpers for subclasses

    /** Lowest reading of all voltage sensors (hubs), or 12 V if none read. */
    protected double voltage() {
        double min = Double.MAX_VALUE;
        for (VoltageSensor s : batteries) {
            double v = s.getVoltage();
            if (v > 1.0) min = Math.min(min, v);
        }
        return min == Double.MAX_VALUE ? SysId.NOMINAL_VOLTAGE : min;
    }

    /** Factor that turns a 12 V-normalized power into the power to command now. */
    protected double voltageScale() {
        return SysId.NOMINAL_VOLTAGE / voltage();
    }

    /** Seconds since the procedure started. */
    protected double now() {
        return (System.nanoTime() - t0Nanos) / 1e9;
    }

    /** Throws {@link Abort} if the OpMode was stopped. Call it every loop. */
    protected void checkActive() {
        if (op.isStopRequested() || !op.opModeIsActive()) throw new Abort("OpMode stopped");
    }

    protected void require(boolean ok, String whyNot) {
        if (!ok) throw new Abort(whyNot);
    }

    /** Waits while keeping the OpMode responsive (power stays as last set). */
    protected void pause(double seconds) {
        double end = now() + seconds;
        while (now() < end) {
            checkActive();
            op.idle();
        }
    }

    protected void status(String line) {
        TuneLog.statusLine = "[" + name() + "] " + line; // shown in Panels together with the graph values
        telemetry.addLine("[" + name() + "] " + line);
        telemetry.update();
    }
}
