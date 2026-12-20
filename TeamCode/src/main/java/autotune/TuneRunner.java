package autotune;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Runs one or more {@link TuneProcedure}s inside a LinearOpMode:
 * INIT shows the checklist, START runs everything with no driver input, and every passing result
 * is saved to the gain file and applied immediately.
 */
public final class TuneRunner {

    private TuneRunner() {}

    public static void run(LinearOpMode op, TuneProcedure... procedures) throws InterruptedException {
        // text telemetry on the Driver Station AND in Panels; graph rows go to Panels from TuneLog
        long panelsInterval = -1;
        try {
            op.telemetry = new JoinedTelemetry(op.telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
            panelsInterval = PanelsTelemetry.INSTANCE.getTelemetry().getUpdateInterval();
            PanelsTelemetry.INSTANCE.getTelemetry().setUpdateInterval(TuneLog.PANELS_INTERVAL_MS);
        } catch (RuntimeException ignored) {
            // Panels not available: Driver Station only
        }
        try {
            runAll(op, procedures);
        } finally {
            TuneLog.statusLine = "";
            if (panelsInterval > 0) {
                try { PanelsTelemetry.INSTANCE.getTelemetry().setUpdateInterval(panelsInterval); }
                catch (RuntimeException ignored) { }
            }
        }
    }

    private static void runAll(LinearOpMode op, TuneProcedure... procedures) throws InterruptedException {
        // bulk reads: one hub transaction per loop -> faster, more regular loop timing for system ID
        for (LynxModule hub : op.hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // a mechanism whose hardware is missing / broken at init is skipped instead of killing the whole OpMode
        List<TuneProcedure> ok = new ArrayList<>();
        List<String> initErrors = new ArrayList<>();
        for (TuneProcedure p : procedures) {
            try {
                p.attach(op);
                ok.add(p);
            } catch (RuntimeException e) {
                initErrors.add(p.name() + ": SKIPPED at init - " + e.getClass().getSimpleName() + ": " + e.getMessage());
            }
        }
        procedures = ok.toArray(new TuneProcedure[0]);

        while (!op.isStarted() && !op.isStopRequested()) {
            op.telemetry.addLine("=== AUTO-TUNE: press START, then keep hands off ===");
            for (String e : initErrors) op.telemetry.addLine("!! " + e);
            for (TuneProcedure p : procedures) {
                op.telemetry.addLine("");
                op.telemetry.addLine(">> " + p.name());
                for (String c : p.checklist()) op.telemetry.addLine("  [ ] " + c);
            }
            op.telemetry.addLine("");
            op.telemetry.addLine("Graphs: Panels http://192.168.43.1:8001 (Graph tab)");
            op.telemetry.addLine("    or Dashboard http://192.168.43.1:8080/dash");
            op.telemetry.update();
            op.sleep(100);
        }
        if (op.isStopRequested()) return;

        List<String> summary = new ArrayList<>(initErrors);
        for (TuneProcedure p : procedures) {
            if (op.isStopRequested()) break;
            op.telemetry.addLine("Running " + p.name() + "...");
            op.telemetry.update();

            TuneProcedure.Result r = p.execute();
            summary.add(p.name() + ": " + (r.passed ? "PASS - saved" : "NOT saved") + "  " + r.message);
            if (r.passed) {
                try {
                    GainStore.save(p.section(), r.gains, r.info, p.voltage());
                } catch (Exception e) {
                    summary.add("  !! could not save gain file: " + e.getMessage());
                }
            }
            for (Map.Entry<String, Double> g : r.gains.entrySet()) {
                summary.add(String.format("  %s = %.6g", g.getKey(), g.getValue()));
            }
            for (Map.Entry<String, Double> g : r.info.entrySet()) {
                summary.add(String.format("  (%s = %.4g)", g.getKey(), g.getValue()));
            }
            summary.add("  log: " + p.log.file.getAbsolutePath());
            op.sleep(500);
        }

        // apply what was just saved so a following OpMode (or Dashboard) sees it
        GainStore.applyShooter();
        GainStore.applyTurretBioBuzz();
        GainStore.applyTurretIncremental();
        GainStore.applyIntake();
        GainStore.applyTransfer();
        GainStore.applyDrive();
        GainStore.applyDriveVel();

        while (op.opModeIsActive()) {
            op.telemetry.addLine("=== AUTO-TUNE DONE ===");
            for (String s : summary) op.telemetry.addLine(s);
            op.telemetry.addLine("Gains file: " + GainStore.file().getAbsolutePath());
            op.telemetry.update();
            op.sleep(200);
        }
    }
}
