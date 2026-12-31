package autotune;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Iterator;
import java.util.Map;

import hardwareParts.IntakeBiobuzz;
import hardwareParts.Sasiu;
import hardwareParts.ShooterPSV;
import hardwareParts.TurelaBioBuzz;
import hardwareParts.hbeBiobuzz;
import hardwareParts.turelaIncremental;
import hardwareParts.turelaodometrieNew;

/**
 * Persists auto-tuned gains on the Control Hub (/sdcard/FIRST/settings/biobuzz_gains.json) and
 * copies them into the subsystems' @Config statics.
 *
 * Each section is applied once per saved version: if you change a value live in FTC Dashboard, it
 * stays changed for the rest of the app session; a new auto-tune result replaces it.
 * Delete the file (or a section) to go back to the defaults compiled into the code.
 */
public final class GainStore {

    private GainStore() {}

    public static final String SHOOTER = "shooter";
    public static final String TURRET = "turret";
    public static final String TURRET_HOME = "turret_home";
    public static final String HBE_ZERO = "hbeZero";
    /** Gainurile controlerului nou (TurelaBioBuzz); "turret" ramane pentru turelaodometrieNew. */
    public static final String TURRET_BIOBUZZ = "turretBioBuzz";
    /** turelaIncremental (doar encoderul motorului): gain-uri separate de TurelaBioBuzz. */
    public static final String TURRET_INCREMENTAL = "turretIncremental";
    public static final String INTAKE = "intake";
    public static final String TRANSFER = "transfer";
    public static final String DRIVE = "drive";
    public static final String DRIVE_VEL = "driveVel";

    private static final Map<String, Long> appliedVersion = new HashMap<>();

    public static File file() {
        return new File(new File(AppUtil.FIRST_FOLDER, "settings"), "biobuzz_gains.json");
    }

    // ------------------------------------------------------------------ IO

    public static synchronized JSONObject loadAll() {
        File f = file();
        JSONObject o = readJson(f);
        if (o == null) o = readJson(new File(f.getParentFile(), f.getName() + ".bak")); // corrupt / lost -> last backup
        return o != null ? o : new JSONObject();                                         // else code defaults
    }

    /** Parsed file, or null if it is missing / unreadable / corrupt. */
    private static JSONObject readJson(File f) {
        if (f == null || !f.exists()) return null;
        try (InputStream in = new FileInputStream(f)) {
            byte[] buf = new byte[(int) f.length()];
            int off = 0, r;
            while (off < buf.length && (r = in.read(buf, off, buf.length - off)) > 0) off += r;
            return new JSONObject(new String(buf, 0, off, StandardCharsets.UTF_8));
        } catch (Exception e) {
            return null;
        }
    }

    /** Saves one mechanism's gains (and diagnostics) atomically; the previous file is kept as .bak. */
    public static synchronized void save(String section, Map<String, Double> gains, Map<String, Double> info,
                                         double batteryVoltage) throws IOException {
        try {
            JSONObject all = loadAll();
            JSONObject sec = new JSONObject();
            JSONObject g = new JSONObject();
            for (Map.Entry<String, Double> e : gains.entrySet()) g.put(e.getKey(), e.getValue());
            JSONObject inf = new JSONObject();
            if (info != null) for (Map.Entry<String, Double> e : info.entrySet()) {
                double v = e.getValue();
                if (!Double.isNaN(v) && !Double.isInfinite(v)) inf.put(e.getKey(), v);
            }
            sec.put("gains", g);
            sec.put("info", inf);
            sec.put("savedAt", System.currentTimeMillis());
            sec.put("batteryVoltage", batteryVoltage);
            all.put(section, sec);

            File f = file();
            File dir = f.getParentFile();
            if (dir != null && !dir.exists() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
            File tmp = new File(dir, f.getName() + ".tmp");
            try (OutputStream out = new FileOutputStream(tmp)) {
                out.write(all.toString(2).getBytes(StandardCharsets.UTF_8));
                out.flush();
            }
            if (f.exists()) {
                File bak = new File(dir, f.getName() + ".bak");
                // keep a backup only if the current file is valid, so a corrupt file never replaces a good .bak
                if (readJson(f) != null) {
                    if (bak.exists()) //noinspection ResultOfMethodCallIgnored
                        bak.delete();
                    if (!f.renameTo(bak)) throw new IOException("cannot back up " + f);
                } else {
                    File bad = new File(dir, f.getName() + ".corrupt");
                    if (bad.exists()) //noinspection ResultOfMethodCallIgnored
                        bad.delete();
                    //noinspection ResultOfMethodCallIgnored
                    f.renameTo(bad);
                }
            }
            if (!tmp.renameTo(f)) {
                // never leave the store without a main file: put the backup back
                File bak = new File(dir, f.getName() + ".bak");
                if (!f.exists() && bak.exists()) //noinspection ResultOfMethodCallIgnored
                    bak.renameTo(f);
                throw new IOException("cannot write " + f);
            }
        } catch (org.json.JSONException e) {
            throw new IOException(e);
        }
    }

    /** Gains of one section, or null if never tuned. */
    public static Map<String, Double> gains(String section) {
        JSONObject sec = loadAll().optJSONObject(section);
        if (sec == null) return null;
        JSONObject g = sec.optJSONObject("gains");
        if (g == null) return null;
        Map<String, Double> out = new HashMap<>();
        Iterator<String> it = g.keys();
        while (it.hasNext()) {
            String k = it.next();
            double v = g.optDouble(k, Double.NaN);
            if (!Double.isNaN(v)) out.put(k, v);
        }
        return out;
    }

    /** Returns the section's gains only if this saved version has not been applied yet. */
    private static synchronized Map<String, Double> pending(String section) {
        JSONObject sec = loadAll().optJSONObject(section);
        if (sec == null) return null;
        long ver = sec.optLong("savedAt", 0);
        Long done = appliedVersion.get(section);
        if (done != null && done == ver) return null;
        appliedVersion.put(section, ver);
        return gains(section);
    }

    private static double get(Map<String, Double> g, String k, double fallback) {
        Double v = g.get(k);
        return v == null ? fallback : v;
    }

    // ------------------------------------------------------------------ apply to subsystems

    public static void applyShooter() {
        if (!ShooterPSV.USE_SAVED_GAINS) return; // gains come from the code; see ShooterPSV.USE_SAVED_GAINS
        Map<String, Double> g = pending(SHOOTER);
        if (g == null) return;
        ShooterPSV.kS = get(g, "kS", ShooterPSV.kS);
        ShooterPSV.kV = get(g, "kV", ShooterPSV.kV);
        ShooterPSV.kP = get(g, "kP", ShooterPSV.kP);
        ShooterPSV.kI = get(g, "kI", ShooterPSV.kI);
        ShooterPSV.VEL_ALPHA = get(g, "velAlpha", ShooterPSV.VEL_ALPHA);
        // gains saved before this key existed were measured with the hub velocity PID on the master
        ShooterPSV.MASTER_RAW_POWER = get(g, "rawPower", 0) > 0.5;
    }

    public static void applyTurret() {
        if (!turelaodometrieNew.USE_SAVED_GAINS) return; // valorile din cod; vezi turelaodometrieNew.USE_SAVED_GAINS
        Map<String, Double> g = pending(TURRET);
        if (g == null) return;
        turelaodometrieNew.kP = get(g, "kP", turelaodometrieNew.kP);
        turelaodometrieNew.kD = get(g, "kD", turelaodometrieNew.kD);
        turelaodometrieNew.kFF = get(g, "kFF", turelaodometrieNew.kFF);
        turelaodometrieNew.kS = get(g, "kS", turelaodometrieNew.kS);
    }

    /** Coeficientii PIDF ai TurelaBioBuzz, salvati de AutoTuneTurret (TurretTune). */
    public static void applyTurretBioBuzz() {
        Map<String, Double> g = pending(TURRET_BIOBUZZ);
        if (g == null) return;
        TurelaBioBuzz.kP = get(g, "kP", TurelaBioBuzz.kP);
        TurelaBioBuzz.kI = get(g, "kI", TurelaBioBuzz.kI);
        TurelaBioBuzz.kD = get(g, "kD", TurelaBioBuzz.kD);
        TurelaBioBuzz.kFF = get(g, "kFF", TurelaBioBuzz.kFF);
        TurelaBioBuzz.kS = get(g, "kS", TurelaBioBuzz.kS);
        TurelaBioBuzz.kBias = get(g, "kBias", TurelaBioBuzz.kBias);
    }

    /** Coeficientii PIDF ai turelaIncremental, salvati de AutoTune Turret Inc (TurretTuneIncremental). */
    public static void applyTurretIncremental() {
        Map<String, Double> g = pending(TURRET_INCREMENTAL);
        if (g == null) return;
        turelaIncremental.kP = get(g, "kP", turelaIncremental.kP);
        turelaIncremental.kI = get(g, "kI", turelaIncremental.kI);
        turelaIncremental.kD = get(g, "kD", turelaIncremental.kD);
        turelaIncremental.kFF = get(g, "kFF", turelaIncremental.kFF);
        turelaIncremental.kS = get(g, "kS", turelaIncremental.kS);
        turelaIncremental.kBias = get(g, "kBias", turelaIncremental.kBias);
    }

    /** true daca turelaIncremental a fost deja tunata (are sectiunea ei in fisier). */
    public static boolean hasTurretIncremental() { return gains(TURRET_INCREMENTAL) != null; }

    /** Incarca calibrarea "fata robot" salvata cu saveTurretHome(). */
    public static void applyTurretHome() {
        Map<String, Double> g = gains(TURRET_HOME); // gains(), nu pending() — reincarca la fiecare init
        if (g == null) return;
        Double val = g.get("encoderHomeDeg");
        if (val != null && !Double.isNaN(val)) turelaodometrieNew.ENCODER_HOME_DEG = val;
    }

    /** Salveaza unghiul encoderului absolut care corespunde cu fata robotului. */
    public static void saveTurretHome(double encoderDeg) {
        try {
            Map<String, Double> gains = new HashMap<>();
            gains.put("encoderHomeDeg", encoderDeg);
            save(TURRET_HOME, gains, null, 0.0);
        } catch (IOException e) {
            // log silentios — nu crapa robotul
        }
    }

    /** Zero-ul nostru al HBE fata de cel din fabrica, salvat de CalibrareZeroHBE. Reincarcat la fiecare constructie. */
    public static void applyHbeZero() {
        Map<String, Double> g = gains(HBE_ZERO);
        if (g == null) return;
        Double val = g.get("zeroOffsetDeg");
        if (val != null && !Double.isNaN(val)) {
            hbeBiobuzz.ZERO_OFFSET_DEG = val;
            hbeBiobuzz.ZERO_CALIBRATED = true;
        }
    }

    /** Salveaza unghiul din fabrica al HBE la care turela e la 0. Intoarce false daca scrierea a esuat. */
    public static boolean saveHbeZero(double zeroOffsetDeg) {
        try {
            Map<String, Double> gains = new HashMap<>();
            gains.put("zeroOffsetDeg", zeroOffsetDeg);
            save(HBE_ZERO, gains, null, 0.0);
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    public static void applyIntake() {
        Map<String, Double> g = pending(INTAKE);
        if (g == null) return;
        IntakeBiobuzz.intakePID.p = get(g, "p", IntakeBiobuzz.intakePID.p);
        IntakeBiobuzz.intakePID.i = get(g, "i", IntakeBiobuzz.intakePID.i);
        IntakeBiobuzz.intakePID.d = get(g, "d", IntakeBiobuzz.intakePID.d);
        IntakeBiobuzz.intakePID.f = get(g, "f", IntakeBiobuzz.intakePID.f);
    }

    public static void applyTransfer() {
        Map<String, Double> g = pending(TRANSFER);
        if (g == null) return;
        IntakeBiobuzz.transferPID.p = get(g, "p", IntakeBiobuzz.transferPID.p);
        IntakeBiobuzz.transferPID.i = get(g, "i", IntakeBiobuzz.transferPID.i);
        IntakeBiobuzz.transferPID.d = get(g, "d", IntakeBiobuzz.transferPID.d);
        IntakeBiobuzz.transferPID.f = get(g, "f", IntakeBiobuzz.transferPID.f);
    }

    public static void applyDrive() {
        Map<String, Double> g = pending(DRIVE);
        if (g == null) return;
        Sasiu.DRIVE_KS = get(g, "kS", Sasiu.DRIVE_KS);
        Sasiu.DRIVE_BALANCE = get(g, "balance", Sasiu.DRIVE_BALANCE);
        Sasiu.HEADING_KP = get(g, "headingKp", Sasiu.HEADING_KP);
        Sasiu.HEADING_KD = get(g, "headingKd", Sasiu.HEADING_KD);
        Sasiu.TURN_YAW_SIGN = get(g, "turnYawSign", Sasiu.TURN_YAW_SIGN);
    }

    public static void applyDriveVel() {
        Map<String, Double> g = pending(DRIVE_VEL);
        if (g == null) return;
        Sasiu.DRIVE_MAX_TPS = get(g, "driveMaxTps", Sasiu.DRIVE_MAX_TPS);
        Sasiu.VEL_F_LF = get(g, "fLF", Sasiu.VEL_F_LF);
        Sasiu.VEL_F_LR = get(g, "fLR", Sasiu.VEL_F_LR);
        Sasiu.VEL_F_RF = get(g, "fRF", Sasiu.VEL_F_RF);
        Sasiu.VEL_F_RR = get(g, "fRR", Sasiu.VEL_F_RR);
        Sasiu.VEL_P_FRAC = get(g, "pFrac", Sasiu.VEL_P_FRAC);
        Sasiu.VEL_I_FRAC = get(g, "iFrac", Sasiu.VEL_I_FRAC);
    }
}
