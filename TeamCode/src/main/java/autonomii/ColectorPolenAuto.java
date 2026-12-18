package autonomii;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import java.util.List;

import hardwareParts.PolenSource;
import util.FieldCoords;

/**
 * Strangere de POLEN in autonomie cu Limelight-ul (logica din PolenSearchDrive, adaptata).
 *
 * Diferente fata de teleop:
 *  - fiecare detectie e transformata in pozitie pe teren (din ty + inaltimea/inclinarea camerei)
 *    si e respinsa daca e pe partea adversarului (G402), sub cadrul HIVE (G409/G417), langa un
 *    FLOWER (G418) sau in afara terenului;
 *  - tinta e blocata in coordonate de teren, nu in pixeli: daca bila iese din cadru (sub intake)
 *    robotul continua spre ea din odometrie;
 *  - robotul nu intra pe partea adversarului si nu intra sub HIVE, indiferent de bile;
 *  - cautarea e limitata la un evantai de +/- CAUTARE_DEG in jurul directiei de start, nu o
 *    rotire continua (economie de timp si baterie);
 *  - se opreste singur dupa MAX_BILE (G407: maxim 4 controlate) sau la timeout.
 *
 * Iesirea e in conventia Pedro: forward +, strafe + = stanga, turn + = trigonometric.
 * Folosire: update(pose) in fiecare loop, apoi follower.manual(getForward(), getStrafe(), getTurn()).
 */
@Config
@Configurable
public class ColectorPolenAuto {

    // ===== Camera si robot: din CAD (CIORBA DE FASOLE CU CIOLAN v288) =====
    // Centrul robotului = mijlocul dintre cele 4 roti mecanum (asa trebuie sa fie si in Pedro).
    /** Inaltimea sticlei Limelight deasupra placilor (171 mm). */
    public static double CAM_INALTIME_IN = 6.74;
    /** Camera e montata vertical, fara inclinare. */
    public static double CAM_INCLINARE_JOS_DEG = 0.0;
    /** Pozitia camerei fata de centrul robotului: 209 mm in fata, 26 mm la stanga. */
    public static double CAM_INAINTE_IN = 8.24;
    public static double CAM_STANGA_IN = 1.04;
    /** De la centrul robotului pana la rolele de intake (235 mm). */
    public static double INTAKE_INAINTE_IN = 9.25;
    /**
     * Conturul robotului fata de centru (mijlocul rotilor), din CAD: cadrul are 438 mm lungime
     * (x de la -178 la +260 mm) si 292 mm latime, deci 9.76 in in fata, 7.48 in in spate,
     * 5.75 in in fiecare parte. Turela/shooterul nu ies din contur.
     */
    public static double ROBOT_FATA_IN = 9.76;
    public static double ROBOT_SPATE_IN = 7.48;
    public static double ROBOT_JUM_LATIME_IN = 5.75;
    /** Cat lasam intre robot si perete (nu impingem in perete: motoare blocate = baterie). */
    public static double MARGINE_PERETE_IN = 0.5;
    /** Cat de departe in fata / cat de mult rotit verificam conturul inainte sa ne miscam. */
    public static double PREVIZIUNE_IN = 3.0;
    public static double PREVIZIUNE_ROTIRE_DEG = 8.0;
    /** POLLEN: 2.8 in diametru (manual 9.8). */
    public static double RAZA_BILA_IN = 1.4;

    // ===== Zone =====
    public static double MARGINE_MIJLOC_IN = 1.0;
    public static double MARGINE_HIVE_IN = 3.0;
    public static boolean EVITA_FLORI = true;
    public static double RAZA_FLOARE_IN = 8.0;
    public static double DIST_MAX_BILA_IN = 80.0;

    // ===== Miscare =====
    public static double KP_TURN = 0.025;          // putere per grad de eroare
    public static double MAX_TURN = 0.45;
    public static double DEADBAND_DEG = 1.5;
    public static double KP_INAINTE = 0.025;       // putere per inch pana la bila
    public static double MAX_INAINTE = 0.6;
    public static double MIN_INAINTE = 0.18;
    public static double UNGHI_INCETINIRE_DEG = 35;

    public static double DIST_PRINDERE_IN = 3.0;   // de la gura intake-ului
    public static double DIST_PORNIRE_INTAKE_IN = 18.0;
    public static double VITEZA_IMPINGERE = 0.25;
    public static long IMPINGERE_MS = 450;
    public static double VITEZA_RETRAGERE = 0.3;
    public static long RETRAGERE_MS = 250;
    public static int INTAKE_RPM = 1600;

    public static double RAZA_LOCK_IN = 6.0;
    public static double COST_UNGHI_IN_PER_DEG = 0.3;
    public static long TIMEOUT_TINTA_MS = 2500;

    // ===== Cautare =====
    public static long CAUTA_DUPA_MS = 400;
    public static double CAUTARE_DEG = 30;
    public static double VITEZA_CAUTARE = 0.25;

    public static int MAX_BILE = 4;

    public enum Stare { CAUTA, URMARESTE, INGHITE, RETRAGE, GATA }

    private final PolenSource ll;
    private final boolean albastru;

    private Stare stare = Stare.GATA;
    private double forward, strafe, turn;
    private int bilePrinse = 0;
    private int respinse = 0;

    private boolean areTinta = false;
    private double tintaX, tintaY;
    private long tintaVazutaMs = 0;
    private long tintaStartMs = 0;
    private long stareStartMs = 0;
    private long ultimaDetectieMs = 0;
    private double headingStartRad = 0;
    private int sensCautare = 1;
    private boolean intake = false;
    private boolean franaZona = false;

    public ColectorPolenAuto(PolenSource ll, boolean albastru) {
        this.ll = ll;
        this.albastru = albastru;
    }

    /** Porneste strangerea; directia curenta devine centrul evantaiului de cautare. */
    public void start(Pose p, int bileDejaInRobot) {
        bilePrinse = bileDejaInRobot;
        respinse = 0;
        areTinta = false;
        headingStartRad = p != null ? p.heading() : 0;
        long now = System.currentTimeMillis();
        ultimaDetectieMs = now;
        schimbaStare(bilePrinse >= MAX_BILE ? Stare.GATA : Stare.CAUTA, now);
        ll.modBile();
        ll.setScorAlegere(false);
    }

    public void stop() {
        schimbaStare(Stare.GATA, System.currentTimeMillis());
        forward = strafe = turn = 0;
        intake = false;
    }

    public void update(Pose p) {
        forward = strafe = turn = 0;
        intake = false;
        franaZona = false;
        if (stare == Stare.GATA || p == null) return;

        long now = System.currentTimeMillis();
        ll.update();
        alegeTinta(p, now);

        switch (stare) {
            case CAUTA:
                if (areTinta) {
                    tintaStartMs = now;
                    schimbaStare(Stare.URMARESTE, now);
                    urmareste(p, now);
                } else if (now - ultimaDetectieMs >= CAUTA_DUPA_MS) {
                    cauta(p);
                }
                break;

            case URMARESTE:
                if (!areTinta) {
                    schimbaStare(Stare.CAUTA, now);
                } else if (now - tintaStartMs > TIMEOUT_TINTA_MS) {
                    // nu ajungem la ea (blocata, impinsa): renuntam la ea
                    areTinta = false;
                    respinse++;
                    schimbaStare(Stare.CAUTA, now);
                } else {
                    urmareste(p, now);
                }
                break;

            case INGHITE:
                intake = true;
                forward = VITEZA_IMPINGERE;
                if (now - stareStartMs >= IMPINGERE_MS) {
                    bilePrinse++;
                    areTinta = false;
                    schimbaStare(Stare.RETRAGE, now);
                }
                break;

            case RETRAGE:
                // ne dam putin inapoi: nu impingem in perete si vedem iar bilele vecine
                intake = true;
                forward = -VITEZA_RETRAGERE;
                if (now - stareStartMs >= RETRAGERE_MS) {
                    ultimaDetectieMs = now;
                    schimbaStare(bilePrinse >= MAX_BILE ? Stare.GATA : Stare.CAUTA, now);
                }
                break;

            default:
                break;
        }

        pazaZone(p);
    }

    // ================= alegerea tintei =================

    private void alegeTinta(Pose p, long now) {
        List<double[]> det = ll.getDetectii();
        double bestCost = Double.MAX_VALUE;
        double bx = 0, by = 0;
        boolean gasit = false;

        for (double[] d : det) {
            double[] pos = pozitieBila(p, d[0], d[1]);
            if (pos == null || !bilaPermisa(pos[0], pos[1])) continue;

            double cost;
            if (areTinta) {
                // lock: ramanem pe aceeasi bila, daca o mai vedem langa unde era
                cost = Math.hypot(pos[0] - tintaX, pos[1] - tintaY);
                if (cost > RAZA_LOCK_IN) continue;
            } else {
                double dist = Math.hypot(pos[0] - p.x(), pos[1] - p.y());
                double unghi = Math.abs(Math.toDegrees(wrap(Math.atan2(pos[1] - p.y(), pos[0] - p.x()) - p.heading())));
                cost = dist + COST_UNGHI_IN_PER_DEG * unghi;
            }
            if (cost < bestCost) {
                bestCost = cost;
                bx = pos[0];
                by = pos[1];
                gasit = true;
            }
        }

        if (gasit) {
            if (!areTinta) tintaStartMs = now;
            areTinta = true;
            tintaX = bx;
            tintaY = by;
            tintaVazutaMs = now;
            ultimaDetectieMs = now;
        } else if (areTinta && stare == Stare.URMARESTE) {
            // bila poate fi sub camera, aproape de intake: o tinem din odometrie pana la timeout
            if (distantaPanaLaIntake(p) > DIST_PORNIRE_INTAKE_IN && now - tintaVazutaMs > 250) {
                areTinta = false;
            }
        }
    }

    /** Pozitia bilei pe teren, din pozitia robotului si unghiurile din camera; null daca e prea sus. */
    double[] pozitieBila(Pose p, double txDeg, double tyDeg) {
        double inJos = Math.toRadians(CAM_INCLINARE_JOS_DEG - tyDeg);
        if (inJos < Math.toRadians(2)) return null;   // deasupra orizontului: nu e pe podea

        double dist = (CAM_INALTIME_IN - RAZA_BILA_IN) / Math.tan(inJos);
        if (dist > DIST_MAX_BILA_IN) return null;

        double h = p.heading();
        double camX = p.x() + CAM_INAINTE_IN * Math.cos(h) - CAM_STANGA_IN * Math.sin(h);
        double camY = p.y() + CAM_INAINTE_IN * Math.sin(h) + CAM_STANGA_IN * Math.cos(h);
        double directie = h - Math.toRadians(txDeg);   // tx pozitiv = in dreapta
        return new double[]{camX + dist * Math.cos(directie), camY + dist * Math.sin(directie)};
    }

    boolean bilaPermisa(double x, double y) {
        double lim = FieldCoords.FIELD_SIZE_IN / 2.0;
        if (x < 0 || x > FieldCoords.FIELD_SIZE_IN || Math.abs(y) > lim) return false;

        // G402: in AUTO luam doar bile de pe partea noastra
        if (albastru ? x < FieldCoords.MIJLOC_X + MARGINE_MIJLOC_IN
                     : x > FieldCoords.MIJLOC_X - MARGINE_MIJLOC_IN) return false;

        if (inCadruHive(x, y, MARGINE_HIVE_IN)) return false;

        if (EVITA_FLORI) {
            for (double[] f : FieldCoords.FLORI) {
                if (Math.hypot(x - f[0], y - f[1]) < RAZA_FLOARE_IN) return false;
            }
        }
        return true;
    }

    private static boolean inCadruHive(double x, double y, double margine) {
        return Math.abs(x - FieldCoords.MIJLOC_X) < FieldCoords.HIVE_CADRU_JUM_X + margine
                && Math.abs(y) < FieldCoords.HIVE_CADRU_JUM_Y + margine;
    }

    // ================= miscare =================

    private void urmareste(Pose p, long now) {
        double eroare = Math.toDegrees(wrap(Math.atan2(tintaY - p.y(), tintaX - p.x()) - p.heading()));
        if (Math.abs(eroare) > DEADBAND_DEG) {
            turn = clamp(KP_TURN * eroare, -MAX_TURN, MAX_TURN);
        }

        double dist = distantaPanaLaIntake(p);
        intake = dist < DIST_PORNIRE_INTAKE_IN;

        if (dist <= DIST_PRINDERE_IN) {
            schimbaStare(Stare.INGHITE, now);
            forward = VITEZA_IMPINGERE;
            intake = true;
            return;
        }

        double factor = 1.0 - Math.min(1.0, Math.abs(eroare) / UNGHI_INCETINIRE_DEG);
        forward = clamp(KP_INAINTE * dist, MIN_INAINTE, MAX_INAINTE) * factor;
    }

    /** Evantai: se roteste spre +CAUTARE_DEG, apoi spre -CAUTARE_DEG fata de directia de start. */
    private void cauta(Pose p) {
        double tinta = headingStartRad + sensCautare * Math.toRadians(CAUTARE_DEG);
        double eroare = Math.toDegrees(wrap(tinta - p.heading()));
        if (Math.abs(eroare) < 3) {
            sensCautare = -sensCautare;
        }
        turn = Math.signum(eroare) * VITEZA_CAUTARE;
    }

    /**
     * Verifica conturul robotului (4 colturi) in pozitia in care ar ajunge: daca vreun colt ar trece
     * de mijloc (G402), ar intra sub cadrul HIVE sau ar atinge peretele, opreste miscarea aceea.
     * Mersul inainte si rotirea sunt verificate separat, ca robotul sa se poata roti pe loc.
     */
    private void pazaZone(Pose p) {
        boolean opritInainte = false;
        if (forward > 0) {
            double nx = p.x() + PREVIZIUNE_IN * Math.cos(p.heading());
            double ny = p.y() + PREVIZIUNE_IN * Math.sin(p.heading());
            if (!conturPermis(nx, ny, p.heading())) {
                forward = 0;
                opritInainte = true;
            }
        }
        if (turn != 0) {
            double h = p.heading() + Math.signum(turn) * Math.toRadians(PREVIZIUNE_ROTIRE_DEG);
            if (!conturPermis(p.x(), p.y(), h)) {
                turn = 0;
                if (stare == Stare.CAUTA) sensCautare = -sensCautare;
            }
        }

        franaZona = opritInainte || franaZona;
        if (opritInainte && stare == Stare.URMARESTE) {
            areTinta = false;
            respinse++;
            schimbaStare(Stare.CAUTA, System.currentTimeMillis());
        }
    }

    /** true daca robotul cu centrul in (x, y) si heading h e in intregime intr-o zona permisa. */
    boolean conturPermis(double x, double y, double h) {
        double c = Math.cos(h), s = Math.sin(h);
        double[][] colturi = {
                {ROBOT_FATA_IN, ROBOT_JUM_LATIME_IN}, {ROBOT_FATA_IN, -ROBOT_JUM_LATIME_IN},
                {-ROBOT_SPATE_IN, ROBOT_JUM_LATIME_IN}, {-ROBOT_SPATE_IN, -ROBOT_JUM_LATIME_IN},
        };
        double lim = FieldCoords.FIELD_SIZE_IN / 2.0 - MARGINE_PERETE_IN;
        for (double[] k : colturi) {
            double cx = x + k[0] * c - k[1] * s;
            double cy = y + k[0] * s + k[1] * c;

            if (albastru ? cx < FieldCoords.MIJLOC_X : cx > FieldCoords.MIJLOC_X) return false;
            if (cx < MARGINE_PERETE_IN || cx > FieldCoords.FIELD_SIZE_IN - MARGINE_PERETE_IN
                    || Math.abs(cy) > lim) return false;
            if (inCadruHive(cx, cy, MARGINE_HIVE_IN)) return false;
        }
        // cadrul HIVE poate intra intre colturi: verificam si mijlocul laturilor lungi
        double mx = x + ((ROBOT_FATA_IN - ROBOT_SPATE_IN) / 2.0) * c;
        double my = y + ((ROBOT_FATA_IN - ROBOT_SPATE_IN) / 2.0) * s;
        return !inCadruHive(mx, my, MARGINE_HIVE_IN + ROBOT_JUM_LATIME_IN);
    }

    private double distantaPanaLaIntake(Pose p) {
        return Math.hypot(tintaX - p.x(), tintaY - p.y()) - INTAKE_INAINTE_IN;
    }

    private void schimbaStare(Stare s, long now) {
        stare = s;
        stareStartMs = now;
    }

    // ================= getters =================
    public double getForward() { return forward; }
    public double getStrafe()  { return strafe; }
    public double getTurn()    { return turn; }
    public boolean vreaIntake() { return intake; }
    public boolean gata()      { return stare == Stare.GATA; }
    public Stare getStare()    { return stare; }
    public int getBilePrinse() { return bilePrinse; }
    public int getRespinse()   { return respinse; }
    public boolean areTinta()  { return areTinta; }
    public double getTintaX()  { return tintaX; }
    public double getTintaY()  { return tintaY; }
    public boolean franaZona() { return franaZona; }

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
