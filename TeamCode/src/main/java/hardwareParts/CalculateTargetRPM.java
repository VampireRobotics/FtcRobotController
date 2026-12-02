package hardwareParts;

import com.acmerobotics.dashboard.config.Config;

import util.FieldCoords;

/**
 * Distanta -> RPM pentru BIOBUZZ (aruncare in CELL-ul ridicat al HIVE-ului).
 *
 * Doua moduri (din Dashboard, FOLOSESTE_TABEL):
 *   false = RPM calculat din traiectorie. E doar un PUNCT DE PLECARE: depinde de parametrii
 *           robotului de mai jos, care trebuie masurati.
 *   true  = RPM interpolat din tabelul distIn / rpm, dupa ce l-ai calibrat pe teren.
 *
 * Calibrare: pune RPM_MANUAL > 0, trage din mai multe distante, noteaza perechile
 * (Dist(in), RPM care intra) in tabel, apoi RPM_MANUAL = 0 si FOLOSESTE_TABEL = true.
 */
@Config
public class CalculateTargetRPM {

    // ===== Geometria sezonului (manual TU11, Figura 9-10), inch =====
    /** Marginea de jos / de sus a deschiderii CELL-ului ridicat, deasupra placilor. */
    public static double DESCHIDERE_JOS_IN = 53.5;
    public static double DESCHIDERE_SUS_IN = 65.6;

    // ===== Robotul: din CAD, cu exceptia unghiurilor si a eficientei =====
    /** Axul rotii de shooter e la 244 mm (9.6 in); bila iese cu ~1.4 in mai sus. ESTIMAT. */
    public static double INALTIME_LANSARE_IN = 11.0;
    /** Roata de shooter goBILDA 72 mm (3614-0014-0072), transmisie 1:1 de la motor. */
    public static double DIAMETRU_ROATA_IN = 2.83;
    /** Viteza bilei / viteza la periferia rotii. Creste valoarea daca bila trece peste cos. */
    public static double EFICIENTA = 0.45;
    /** Unghiul de iesire fata de orizontala cand hood-ul e pe ANGLE_NEAR (sub DIST_APROAPE_IN). */
    public static double UNGHI_APROAPE_DEG = 70.0;
    /** Unghiul de iesire cand hood-ul e pe ANGLE_MID. */
    public static double UNGHI_MEDIU_DEG = 60.0;
    /** Pragul dintre cele doua unghiuri; acelasi cu cel din ShooterPSV. */
    public static double DIST_APROAPE_IN = 44.0;

    // ===== Reglaje =====
    public static boolean FOLOSESTE_TABEL = false;
    /** > 0: ignora calculul si foloseste acest RPM (pentru calibrare). */
    public static double RPM_MANUAL = 0.0;
    /** Corectie adaugata la RPM-ul calculat sau din tabel. */
    public static double RPM_OFFSET = 0.0;

    /**
     * Tabel distanta (inch) -> RPM. Distantele acopera ce se poate pe teren (cel mult ~105 in).
     * RPM-urile initiale sunt cele din calcul cu parametrii de mai sus, NU masurate.
     */
    public static double[] distIn = {
            24, 36, 43.9, 44, 54, 64, 76, 88, 100, 108
    };

    public static double[] rpm = {
            3506, 3091, 3151, 3486, 3355, 3379, 3475, 3598, 3733, 3824
    };

    private static final double G_IN_S2 = 386.09;

    // ===== valori primite din turela =====
    private double xTP = 0.0;
    private double yTP = 0.0;
    private double headingDegTP = 0.0;

    // ===== target (tx, ty) =====
    private double txTP = 0.0;
    private double tyTP = 0.0;

    // ===== distanta curenta (inch) =====
    public double distanceRPM = 0.0;

    // ===== rezultat RPM =====
    private double rpmRaw = 0.0;
    private double rpmFiltered = 0.0;
    private boolean primaCitire = true;
    private boolean distantaPosibila = false;
    private boolean inFataCosului = false;

    // filtru (0..1). mai mic = mai smooth
    private double alpha = 0.8;

    // ===== update chemat din turelaodometrieNew.loop() =====
    public void updateFromTurela(double x, double y, double headingDeg) {
        this.xTP = x;
        this.yTP = y;
        this.headingDegTP = headingDeg;
    }

    // setezi target si recalculezi tot (cheama asta in loop)
    public void updateTarget(double tx, double ty) {
        this.txTP = tx;
        this.tyTP = ty;

        // distanta live
        double dx = txTP - xTP;
        double dy = tyTP - yTP;
        distanceRPM = Math.hypot(dx, dy);

        double calculat = rpmDinTraiectorie(distanceRPM);
        distantaPosibila = calculat > 0;

        if (RPM_MANUAL > 0) {
            rpmRaw = RPM_MANUAL;
        } else {
            double baza = FOLOSESTE_TABEL ? lookupInterpolated(distanceRPM) : calculat;
            rpmRaw = baza > 0 ? baza + RPM_OFFSET : 0.0;
        }

        // filtru anti-jitter (prima valoare intra direct, fara rampa de la 0)
        if (primaCitire) {
            rpmFiltered = rpmRaw;
            primaCitire = false;
        } else {
            rpmFiltered = rpmFiltered + alpha * (rpmRaw - rpmFiltered);
        }
    }

    /**
     * RPM-ul cu care bila trece prin mijlocul deschiderii, fara rezistenta aerului.
     * Returneaza 0 daca de la distanta asta, cu unghiul asta, nu se poate ajunge.
     */
    public static double rpmDinTraiectorie(double d) {
        double unghi = Math.toRadians(d < DIST_APROAPE_IN ? UNGHI_APROAPE_DEG : UNGHI_MEDIU_DEG);
        double dh = (DESCHIDERE_JOS_IN + DESCHIDERE_SUS_IN) / 2.0 - INALTIME_LANSARE_IN;

        double rezerva = d * Math.tan(unghi) - dh;
        if (rezerva <= 0) return 0.0;

        double cos = Math.cos(unghi);
        double viteza = Math.sqrt(G_IN_S2 * d * d / (2.0 * cos * cos * rezerva));

        double vitezaPerRPM = Math.PI * DIAMETRU_ROATA_IN / 60.0 * EFICIENTA;
        return viteza / vitezaPerRPM;
    }

    // ===== sistemul nou de coordonate (vezi util.FieldCoords) =====
    public static boolean ALIANTA_ALBASTRA = true;

    /** +1 = cosul de la Y pozitiv, -1 = cosul de la Y negativ, 0 = inca neales. */
    private int parteCos = 0;

    /**
     * Pozitia robotului in sistemul nou (zero la mijlocul peretelui rosu). Alege cosul de pe
     * partea pe care e robotul si recalculeaza distanta si RPM-ul. La (x, y) si (x, -y)
     * rezultatul e acelasi. Cheama asta in loop.
     */
    public void updateFromPose(double x, double y, double headingDeg) {
        if (parteCos == 0) {
            parteCos = (y >= 0) ? 1 : -1;
        } else if (y > FieldCoords.HISTEREZA_Y) {
            parteCos = 1;
        } else if (y < -FieldCoords.HISTEREZA_Y) {
            parteCos = -1;
        }

        double tx = ALIANTA_ALBASTRA ? FieldCoords.HIVE_X_BLUE : FieldCoords.HIVE_X_RED;

        // deschiderea e orientata spre exterior: se poate intra doar de dincolo de ea
        inFataCosului = y * parteCos > FieldCoords.CELL_Y;

        updateFromTurela(x, y, headingDeg);
        updateTarget(tx, parteCos * FieldCoords.CELL_Y);
    }

    public double getTargetX() { return txTP; }
    public double getTargetY() { return tyTP; }

    /** false daca robotul e prea aproape pentru unghiul de lansare. */
    public boolean isDistantaPosibila() { return distantaPosibila; }
    /** false daca robotul e in spatele deschiderii (doar dupa updateFromPose). */
    public boolean isInFataCosului() { return inFataCosului; }

    // ===== getter-e =====
    public double getX() { return xTP; }
    public double getY() { return yTP; }
    public double getHeadingDeg() { return headingDegTP; }

    public double getRPMRaw() { return rpmRaw; }
    public double getRPM() { return rpmFiltered; } // asta folosesti pe motor
    public double getDistance() { return distanceRPM; }

    public void setFilterAlpha(double a) {
        // clamp manual fara Range (ca sa ramana simplu)
        if (a < 0.0) a = 0.0;
        if (a > 1.0) a = 1.0;
        this.alpha = a;
    }

    // ===== lookup + interpolare liniara =====
    private double lookupInterpolated(double d) {
        // clamp la capete
        if (d <= distIn[0]) return rpm[0];
        int last = distIn.length - 1;
        if (d >= distIn[last]) return rpm[last];

        // cauta intervalul
        for (int i = 0; i < last; i++) {
            double d0 = distIn[i];
            double d1 = distIn[i + 1];

            if (d >= d0 && d <= d1) {
                double r0 = rpm[i];
                double r1 = rpm[i + 1];

                // t in [0..1]
                double t = (d - d0) / (d1 - d0);
                return r0 + t * (r1 - r0);
            }
        }

        // fallback (nu ar trebui sa ajunga aici)
        return rpm[last];
    }
}
