package autotune;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * One row per loop: graphs it live in FTC Dashboard (Graph tab) and appends it to a CSV in
 * /sdcard/FIRST/autotune/ so a run can be reviewed afterwards.
 */
public final class TuneLog {

    private final String prefix;
    private final Map<String, Double> row = new LinkedHashMap<>();
    private BufferedWriter csv;
    private String[] header;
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

    /** Sends the row to Dashboard and the CSV. Columns are fixed by the first row written. */
    public void send(String phase) {
        TelemetryPacket p = new TelemetryPacket();
        for (Map.Entry<String, Double> e : row.entrySet()) p.put(prefix + e.getKey(), e.getValue());
        p.put(prefix + "phase", phase);
        FtcDashboard dash = FtcDashboard.getInstance();
        if (dash != null) dash.sendTelemetryPacket(p);

        if (csv != null) {
            try {
                if (header == null) {
                    header = row.keySet().toArray(new String[0]);
                    StringBuilder sb = new StringBuilder("phase");
                    for (String h : header) sb.append(',').append(h);
                    csv.write(sb.toString());
                    csv.newLine();
                }
                StringBuilder sb = new StringBuilder(phase);
                for (String h : header) {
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

    public void close() {
        if (csv == null) return;
        try {
            csv.close();
        } catch (IOException ignored) {
        }
        csv = null;
    }
}
