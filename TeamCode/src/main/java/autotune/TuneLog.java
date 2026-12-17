package autotune;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * One row per loop: graphs it live in Panels (Graph tab, http://192.168.43.1:8001) and FTC Dashboard
 * (Graph tab, http://192.168.43.1:8080/dash), and appends it to a CSV in /sdcard/FIRST/autotune/.
 *
 * Panels: every numeric value is sent as a telemetry line "mechanism/key: value", which the Graph tab plots.
 * Besides the row values there are always:
 *   mechanism/phaseNr  = index of the current phase (0, 1, 2 ... in the order they appear: shows phase changes)
 *   mechanism/t        = seconds since the log started
 * and the phase name + the last status line as text (Telemetry tab).
 */
public final class TuneLog {

    /** How often Panels gets a row (ms). The Panels default (75 ms) is too slow to see a turret oscillation. */
    public static long PANELS_INTERVAL_MS = 20;

    /** Last status line of the running procedure (set by TuneProcedure.status), shown in Panels with the graph. */
    static volatile String statusLine = "";

    private final String prefix;
    private final Map<String, Double> row = new LinkedHashMap<>();
    private final List<String> columns = new ArrayList<>();
    private final List<String> phases = new ArrayList<>();
    private final long t0 = System.nanoTime();
    private BufferedWriter csv;
    public final File file;

    public TuneLog(String mechanism) {
        this.prefix = mechanism + "/";
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File dir = new File(AppUtil.FIRST_FOLDER, "autotune");
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        file = new File(dir, mechanism + "_" + stamp + ".csv");
        try {
            csv = new BufferedWriter(new FileWriter(file));
        } catch (IOException e) {
            csv = null;   // logging is best-effort, never block tuning
        }
    }

    public TuneLog put(String key, double value) {
        row.put(key, value);
        return this;
    }

    /**
     * Sends the row to Panels, Dashboard and the CSV. A key that was not in the earlier rows adds a CSV column:
     * a new header line ("t,phase,...") is written and the following rows use it.
     */
    public void send(String phase) {
        double t = (System.nanoTime() - t0) / 1e9;
        int phaseNr = phases.indexOf(phase);
        if (phaseNr < 0) { phases.add(phase); phaseNr = phases.size() - 1; }

        sendPanels(phase, phaseNr, t);

        TelemetryPacket p = new TelemetryPacket();
        for (Map.Entry<String, Double> e : row.entrySet()) p.put(prefix + e.getKey(), e.getValue());
        p.put(prefix + "phaseNr", phaseNr);
        p.put(prefix + "phase", phase);
        FtcDashboard dash = FtcDashboard.getInstance();
        if (dash != null) dash.sendTelemetryPacket(p);

        if (csv != null) {
            try {
                boolean newCols = false;
                for (String k : row.keySet()) {
                    if (!columns.contains(k)) { columns.add(k); newCols = true; }
                }
                if (newCols) {
                    StringBuilder sb = new StringBuilder("t,phase");
                    for (String h : columns) sb.append(',').append(h);
                    csv.write(sb.toString());
                    csv.newLine();
                }
                StringBuilder sb = new StringBuilder(String.format(Locale.US, "%.4f", t)).append(',').append(phase);
                for (String h : columns) {
                    Double v = row.get(h);
                    sb.append(',').append(v == null ? "" : String.format(Locale.US, "%.5f", v));
                }
                csv.write(sb.toString());
                csv.newLine();
            } catch (IOException ignored) {
            }
        }
        row.clear();
    }

    private void sendPanels(String phase, int phaseNr, double t) {
        try {
            TelemetryManager pt = PanelsTelemetry.INSTANCE.getTelemetry();
            if (!pt.getShouldUpdateLines()) return; // between two Panels updates the lines would be dropped anyway
            pt.addLine(statusLine);
            pt.addData(prefix + "phase", phase);
            pt.addData(prefix + "phaseNr", phaseNr);
            pt.addData(prefix + "t", String.format(Locale.US, "%.3f", t));
            for (Map.Entry<String, Double> e : row.entrySet()) {
                pt.addData(prefix + e.getKey(), String.format(Locale.US, "%.5f", e.getValue()));
            }
            pt.update();
        } catch (RuntimeException ignored) {
            // Panels missing / not started: the CSV and Dashboard still work
        }
    }

    public void close() {
        if (csv == null) return;
        try {
            csv.close();
        } catch (IOException ignored) {
        }
        csv = null;
    }
}
