package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * Tinta turelei DOAR din viziune (Limelight, AprilTag-urile de pe HIVE). Nu foloseste deloc odometria / pozitia
 * robotului: merge si cand localizarea e stricata sau lipseste.
 *
 * AprilTag-uri BIOBUZZ (manual TU13 sect. 9.9, fig. 9-15 / 9-17; SDK 12 AprilTagGameDatabase.getBioBuzzTagLibrary):
 *   - 36h11, 3.25 in, 16 tag-uri in 4 CLUSTER-e de cate 4, cate unul sub fiecare CELL (nu exista tag-uri pe pereti);
 *   - RED:  30-33 = "RED SCORING" (CELL-ul din spate),  34-37 = "RED AUDIENCE" (CELL-ul spre public);
 *   - BLUE: 38-41 = "BLUE AUDIENCE",                    42-45 = "BLUE SCORING";
 *   - in fiecare cluster tag-urile sunt pe un rand, centrele la -6.5 / -2.75 / +2.75 / +6.5 in fata de centrul
 *     cluster-ului (ID-ul cel mai mic la stanga cand tag-ul e drept), iar centrul cluster-ului e in dreptul
 *     centrului deschiderii CELL-ului;
 *   - tag-urile sunt sub CELL, cu fata in jos: un CELL ridicat (tinta) are tag-urile drepte, vazute de jos; un CELL
 *     coborat are tag-urile cu susul in jos (si de obicei nu se vad deloc).
 *
 * Cum se calculeaza tinta:
 *   - se iau doar tag-urile aliantei proprii, grupate pe cluster; se alege cluster-ul cu cele mai multe tag-uri;
 *   - 2+ tag-uri: dreapta tx = c + s * offset (cele mai mici patrate) -> c = tx-ul centrului deschiderii, iar s
 *     (grade / inch) da si distanta, si orientarea: s < 0 = tag-uri cu susul in jos = CELL coborat -> respins;
 *   - 1 tag: tx-ul lui corectat cu offset-ul lui, cu scara din distanta (3D al Limelight-ului, ultima scara buna
 *     sau ty + inaltimea camerei);
 *   - paralaxa camera -> axa turelei se corecteaza cu distanta, daca e cunoscuta.
 *
 * Rezultatul (getBearingDeg) e unghiul spre deschidere masurat de la axa turelei, in grade, trigonometric:
 *   - CAMERA_PE_TURELA = false: fata de fata ROBOTULUI (camera pe sasiu) = direct unghiul dorit al turelei;
 *   - CAMERA_PE_TURELA = true:  fata de fata TURELEI; TurelaBioBuzz adauga unghiul turelei din momentul capturii.
 */
@Config
@Configurable
public class HiveVision {

    // ================= TAG-URI =================
    public static int RED_FIRST_ID = 30;   // 30-33 RED SCORING, 34-37 RED AUDIENCE
    public static int BLUE_FIRST_ID = 38;  // 38-41 BLUE AUDIENCE, 42-45 BLUE SCORING
    /** Offset-ul centrului fiecarui tag fata de centrul cluster-ului (inch), in ordinea ID-urilor. */
    private static final double[] OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};

    // ================= MONTAREA CAMEREI (DE MASURAT PE ROBOT) =================
    /**
     * false = Limelight pe sasiu (cum il foloseste PolenSearchDrive pentru condus); true = Limelight pe turela.
     * VERIFICA pe robot.
     */
    public static boolean CAMERA_PE_TURELA = false;
    /** Unghiul camerei fata de fata suportului ei (robot sau turela), grade, trigonometric (+ = spre stanga). */
    public static double CAM_YAW_DEG = 0.0;
    /** Pozitia camerei fata de axa turelei, in sistemul suportului: inainte (+) / stanga (+), inch. */
    public static double CAM_FWD_IN = 0.0;
    public static double CAM_LEFT_IN = 0.0;
    /** Inaltimea lentilei fata de podea si unghiul ei in sus (grade): pentru distanta din ty. */
    public static double CAM_HEIGHT_IN = 12.0;
    public static double CAM_PITCH_DEG = 30.0;
    /** Inaltimea centrului tag-urilor unui CELL ridicat (~51 in, din fig. 9-10, +/-1 in). */
    public static double TAG_Z_IN = 51.1;
    /** Limelight: tx pozitiv = tinta la dreapta in imagine. Pune false daca imaginea e oglindita / camera rasturnata. */
    public static boolean TX_DREAPTA_POZITIV = true;

    // ================= FILTRE =================
    /** Respinge cluster-ul daca ordinea tag-urilor arata ca e cu susul in jos (CELL coborat, nu se poate inscrie). */
    public static boolean RESPINGE_INVERSAT = true;
    /** Dupa atatea ms fara masuratoare buna, viziunea e "pierduta" (turela trece pe odometrie in AUTO). */
    public static double TIMEOUT_MS = 200.0;
    /** Cat timp e folosita ultima scara (grade / inch) masurata cu 2+ tag-uri, cand se vede doar un tag. */
    public static double SCALE_VALID_MS = 1000.0;
    /** Distante plauzibile (inch); in afara lor distanta e ignorata (nu se mai corecteaza paralaxa / offset-ul). */
    public static double MIN_DIST_IN = 12.0;
    public static double MAX_DIST_IN = 200.0;
    /** Filtru pe unghiul rezultat (1 = fara filtru). */
    public static double FILTER = 0.6;

    // ================= STARE =================
    private final boolean albastru;
    private double lastTimestamp = Double.NaN;

    private boolean valid = false;
    private long captureNs = 0;
    private double bearingDeg = Double.NaN;  // unghiul de la axa turelei spre deschidere (grade, trigonometric)
    private double distIn = Double.NaN;      // distanta orizontala camera -> deschidere

    private double lastScaleDegPerIn = Double.NaN;
    private long lastScaleNs = 0;

    // diagnostic
    public String cluster = "-";
    public int tagCount = 0;
    public double centerTxDeg = Double.NaN;
    public double scaleDegPerIn = Double.NaN;
    public String sursaDist = "-";
    public String motivRespins = "-";
    public double latencyMs = 0;
    public int respinseInversate = 0;

    public HiveVision(boolean albastru) {
        this.albastru = albastru;
    }

    public boolean isAlbastru() { return albastru; }

    /**
     * Cheama o data pe loop cu ultimul rezultat al Limelight-ului (pipeline de AprilTag), sau null daca nu exista
     * (Limelight lipsa / alt pipeline activ). Nu blocheaza.
     */
    public void update(LLResult res) {
        long now = System.nanoTime();
        if (res != null && res.isValid() && res.getTimestamp() != lastTimestamp) {
            lastTimestamp = res.getTimestamp();
            proceseaza(res, now);
        }
        if (valid && (now - captureNs) / 1e6 > TIMEOUT_MS) {
            valid = false;
            bearingDeg = Double.NaN;
        }
    }

    /** true daca exista o tinta din viziune mai noua decat TIMEOUT_MS. */
    public boolean isValid() { return valid; }

    /** Unghiul spre deschidere de la axa turelei (grade, trigonometric), vezi descrierea clasei. NaN daca nu e valid. */
    public double getBearingDeg() { return valid ? bearingDeg : Double.NaN; }

    /** Momentul capturii imaginii (System.nanoTime), pentru compensarea latentei cand camera e pe turela. */
    public long getCaptureNs() { return captureNs; }

    /** Distanta orizontala pana la deschidere (inch), NaN daca nu se cunoaste. Doar din viziune. */
    public double getDistIn() { return valid ? distIn : Double.NaN; }

    public boolean isCameraPeTurela() { return CAMERA_PE_TURELA; }

    // ================= INTERN =================

    private void proceseaza(LLResult res, long now) {
        List<LLResultTypes.FiducialResult> fid = res.getFiducialResults();
        if (fid == null || fid.isEmpty()) { motivRespins = "niciun tag"; return; }

        int first = albastru ? BLUE_FIRST_ID : RED_FIRST_ID;

        // grupare pe cele doua cluster-e ale aliantei (0 = first..first+3, 1 = first+4..first+7)
        int[] n = new int[2];
        double[] area = new double[2];
        for (LLResultTypes.FiducialResult f : fid) {
            int k = f.getFiducialId() - first;
            if (k < 0 || k > 7) continue; // alta alianta / alt tag
            n[k / 4]++;
            area[k / 4] += f.getTargetArea();
        }
        if (n[0] == 0 && n[1] == 0) { motivRespins = "niciun tag al aliantei"; return; }
        int c = (n[0] > n[1] || (n[0] == n[1] && area[0] >= area[1])) ? 0 : 1;
        int clusterFirst = first + 4 * c;

        // tx (grade, pozitiv = dreapta in imagine), offset, distanta 3D a fiecarui tag din cluster
        double sumO = 0, sumT = 0, sumOO = 0, sumOT = 0, sumTy = 0;
        double dist3dSum = 0;
        int cnt = 0, cnt3d = 0;
        double singleTx = 0, singleO = 0;
        for (LLResultTypes.FiducialResult f : fid) {
            int idx = f.getFiducialId() - clusterFirst;
            if (idx < 0 || idx > 3) continue;
            double tx = TX_DREAPTA_POZITIV ? f.getTargetXDegrees() : -f.getTargetXDegrees();
            double o = OFFSET_IN[idx];
            sumO += o; sumT += tx; sumOO += o * o; sumOT += o * tx;
            sumTy += f.getTargetYDegrees();
            singleTx = tx; singleO = o;
            cnt++;
            double d3 = distanta3D(f);
            if (!Double.isNaN(d3)) { dist3dSum += d3; cnt3d++; }
        }
        tagCount = cnt;
        cluster = numeCluster(clusterFirst);

        double centerTx;
        double scale = Double.NaN;  // grade de tx pe inch de-a lungul randului de tag-uri
        double dist = Double.NaN;
        if (cnt >= 2) {
            double den = cnt * sumOO - sumO * sumO;
            double s = (cnt * sumOT - sumO * sumT) / den;
            if (RESPINGE_INVERSAT && s < 0) {
                // ID-urile cresc spre stanga: tag-uri cu susul in jos = CELL coborat, nu e tinta
                respinseInversate++;
                motivRespins = cluster + " inversat (CELL coborat)";
                return;
            }
            centerTx = (sumT - s * sumO) / cnt;
            scale = Math.abs(s);
            lastScaleDegPerIn = scale;
            lastScaleNs = now;
            // tag-urile se vad pe randul lor sub un unghi: scara da doar o margine inferioara a distantei
            sursaDist = "scara 2+ tag-uri";
        } else {
            double s = Double.NaN;
            if (cnt3d > 0) {
                s = Math.toDegrees(1.0 / (dist3dSum / cnt3d));
                sursaDist = "3D Limelight";
            } else if (!Double.isNaN(lastScaleDegPerIn) && (now - lastScaleNs) / 1e6 <= SCALE_VALID_MS) {
                s = lastScaleDegPerIn;
                sursaDist = "ultima scara";
            } else {
                double d = distantaDinTy(sumTy / cnt);
                if (!Double.isNaN(d)) { s = Math.toDegrees(1.0 / d); sursaDist = "ty + inaltime camera"; }
                else sursaDist = "necunoscuta (fara corectie offset)";
            }
            centerTx = Double.isNaN(s) ? singleTx : singleTx - s * singleO;
            scale = s;
        }

        // distanta pentru paralaxa: 3D > ty > scara
        if (cnt3d > 0) dist = dist3dSum / cnt3d;
        if (Double.isNaN(dist)) dist = distantaDinTy(sumTy / cnt);
        if (Double.isNaN(dist) && !Double.isNaN(scale) && scale > 1e-6) dist = Math.toDegrees(1.0) / scale;
        if (!Double.isNaN(dist) && (dist < MIN_DIST_IN || dist > MAX_DIST_IN)) dist = Double.NaN;

        // unghiul spre deschidere in sistemul suportului camerei (trigonometric: tx la dreapta = unghi negativ)
        double b = Math.toRadians(CAM_YAW_DEG - centerTx);
        double bearing;
        if (!Double.isNaN(dist)) {
            // de la axa turelei, nu de la camera
            double px = CAM_FWD_IN + dist * Math.cos(b);
            double py = CAM_LEFT_IN + dist * Math.sin(b);
            bearing = Math.toDegrees(Math.atan2(py, px));
        } else {
            bearing = Math.toDegrees(b);
        }

        // latenta: rezultatul a fost primit acum getStaleness ms, imaginea a fost facuta cu (captura + procesare) mai devreme
        latencyMs = res.getStaleness() + res.getCaptureLatency() + res.getTargetingLatency();
        long capNs = now - (long) (latencyMs * 1e6);

        // filtrul doar cu camera pe sasiu: pe turela unghiul e relativ la turela, care se misca intre cadre
        if (!CAMERA_PE_TURELA && valid && !Double.isNaN(bearingDeg) && FILTER < 1.0) {
            bearing = bearingDeg + FILTER * TurelaBioBuzz.wrap180(bearing - bearingDeg);
        }
        bearingDeg = TurelaBioBuzz.wrap180(bearing);
        distIn = dist;
        centerTxDeg = centerTx;
        scaleDegPerIn = scale;
        captureNs = capNs;
        valid = true;
        motivRespins = "-";
    }

    /** Distanta orizontala camera -> tag din pozitia 3D a tag-ului (Limelight cu "Full 3D"), NaN daca lipseste. */
    private static double distanta3D(LLResultTypes.FiducialResult f) {
        try {
            Pose3D p = f.getTargetPoseCameraSpace();
            if (p == null || p.getPosition() == null) return Double.NaN;
            Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
            double r = Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
            if (r < 1.0) return Double.NaN; // 3D dezactivat in pipeline: Limelight trimite zero
            double dz = TAG_Z_IN - CAM_HEIGHT_IN;
            double h2 = r * r - dz * dz;
            return h2 > 1.0 ? Math.sqrt(h2) : r;
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /** Distanta orizontala din unghiul vertical (ty) si inaltimea / inclinarea camerei. NaN daca nu are sens. */
    private static double distantaDinTy(double tyDeg) {
        double a = Math.toRadians(CAM_PITCH_DEG + tyDeg);
        double dz = TAG_Z_IN - CAM_HEIGHT_IN;
        if (a <= Math.toRadians(1.0) || a >= Math.toRadians(89.0) || dz <= 0) return Double.NaN;
        double d = dz / Math.tan(a);
        return (d >= MIN_DIST_IN && d <= MAX_DIST_IN) ? d : Double.NaN;
    }

    private static String numeCluster(int firstId) {
        switch (firstId) {
            case 30: return "RED SCORING (30-33)";
            case 34: return "RED AUDIENCE (34-37)";
            case 38: return "BLUE AUDIENCE (38-41)";
            case 42: return "BLUE SCORING (42-45)";
            default: return "cluster " + firstId;
        }
    }

    public void addTelemetry(Telemetry t) {
        if (t == null) return;
        t.addLine("--- Viziune HIVE (" + (albastru ? "BLUE 38-45" : "RED 30-37") + ") ---");
        t.addData("Valid / camera", "%b / %s", valid, CAMERA_PE_TURELA ? "pe turela" : "pe sasiu");
        t.addData("Cluster / tag-uri", "%s / %d", cluster, tagCount);
        t.addData("tx centru / unghi turela-axa", "%.1f / %.1f deg", centerTxDeg, bearingDeg);
        t.addData("Distanta (sursa)", "%.0f in (%s)", distIn, sursaDist);
        t.addData("Scara / latenta", "%.2f deg/in / %.0f ms", scaleDegPerIn, latencyMs);
        t.addData("Respins / inversate", "%s / %d", motivRespins, respinseInversate);
    }
}
