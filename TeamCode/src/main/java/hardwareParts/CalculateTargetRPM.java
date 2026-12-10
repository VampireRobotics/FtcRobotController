package hardwareParts;

import com.acmerobotics.dashboard.config.Config;

import util.FieldCoords;

/**
 * Distanta -> RPM pentru BIOBUZZ (aruncare in CELL-ul ridicat al HIVE-ului).
 *
 * RPM-ul este mereu interpolat din tabelul distIn / rpm.
 * Calibrare: pune RPM_MANUAL > 0, trage din mai multe distante, noteaza perechile
 * (Dist(in), RPM care intra) in tabel, apoi RPM_MANUAL = 0.
 */
@Config
public class CalculateTargetRPM {
    public static double DESCHIDERE_JOS_IN = 54.0;
    public static double DESCHIDERE_SUS_IN = 69.0;
    public static double INALTIME_LANSARE_IN = 11.0;
    public static double DIAMETRU_ROATA_IN = 2.83;
    public static double EFICIENTA = 0.45;
    public static double UNGHI_APROAPE_DEG = 70.0;
    public static double UNGHI_MEDIU_DEG = 60.0;
    public static double DIST_APROAPE_IN = 44.0;
    public static double RPM_MANUAL = 0.0;
    public static double RPM_OFFSET = 0.0;

    /**
     * Tabel distanta (inch) -> RPM. Distantele acopera ce se poate pe teren (cel mult ~105 in).
     * RPM-urile initiale sunt cele din calcul cu parametrii de mai sus, NU masurate.
     */
    // Distante 3D (flywheel -> mijlocul deschiderii). Convertite din vechile distante orizontale
    // 24,36,43.9,44,54,64,76,88,100,108 cu dh = 50.5 in. De recalibrat cu RPM_MANUAL.
    public static double[] distIn = {
            55.9, 62.0, 66.9, 67.0, 73.9, 81.5, 91.3, 101.5, 112.0, 119.2
    };

    public static double[] rpm = {3300, 3300, 3400, 3500, 3800, 4000, 4200, 4400, 4600, 4600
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
    /** true: distanta din tabel e masurata de la flywheel (3D) la mijlocul deschiderii. */
    public static boolean DIST_3D = true;
    public double distanceRPM = 0.0;          // folosita pentru tabelul RPM
    private double distantaOrizontala = 0.0;  // pe podea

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

        // distanta orizontala (pe podea, de la centrul robotului) si distanta 3D
        // de la punctul de iesire (flywheel, INALTIME_LANSARE_IN) pana la mijlocul deschiderii
        double dx = txTP - xTP;
        double dy = tyTP - yTP;
        distantaOrizontala = Math.hypot(dx, dy);
        double dh = (DESCHIDERE_JOS_IN + DESCHIDERE_SUS_IN) / 2.0 - INALTIME_LANSARE_IN;
        distanceRPM = DIST_3D ? Math.hypot(distantaOrizontala, dh) : distantaOrizontala;

        // traiectoria se calculeaza mereu cu distanta orizontala
        distantaPosibila = rpmDinTraiectorie(distantaOrizontala) > 0;

        if (RPM_MANUAL > 0) {
            rpmRaw = RPM_MANUAL;
        } else {
            double baza = lookupInterpolated(distanceRPM);
            rpmRaw = baza + RPM_OFFSET;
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
    public double getDistanceOrizontala() { return distantaOrizontala; }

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
