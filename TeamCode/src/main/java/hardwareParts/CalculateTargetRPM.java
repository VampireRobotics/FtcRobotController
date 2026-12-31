package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

import util.FieldCoords;

@Config
@Configurable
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

    public static double[] distIn = {
            24, 36, 48, 60, 72, 84, 96, 108, 120
    };

    public static double[] rpm = {3090, 3400, 3650, 3700, 3750, 3800, 3700, 3700, 3700
    } ;//3300, 3400, 3500, 3600, 3700, 3800, 3900, 4000, 4200

    private static final double G_IN_S2 = 386.09;

    private double xTP = 0.0;
    private double yTP = 0.0;
    private double headingDegTP = 0.0;

    private double txTP = 0.0;
    private double tyTP = 0.0;

    public static boolean DIST_3D = false;
    public double distanceRPM = 0.0;
    private double distantaOrizontala = 0.0;

    private double rpmRaw = 0.0;
    private double rpmFiltered = 0.0;
    private boolean primaCitire = true;
    private boolean distantaPosibila = false;
    private boolean inFataCosului = false;

    private double alpha = 0.8;

    public void updateFromTurela(double x, double y, double headingDeg) {
        this.xTP = x;
        this.yTP = y;
        this.headingDegTP = headingDeg;
    }

    public void updateTarget(double tx, double ty) {
        this.txTP = tx;
        this.tyTP = ty;

        double dx = txTP - xTP;
        double dy = tyTP - yTP;
        distantaOrizontala = Math.hypot(dx, dy);
        double dh = (DESCHIDERE_JOS_IN + DESCHIDERE_SUS_IN) / 2.0 - INALTIME_LANSARE_IN;
        distanceRPM = DIST_3D ? Math.hypot(distantaOrizontala, dh) : distantaOrizontala;

        distantaPosibila = rpmDinTraiectorie(distantaOrizontala) > 0;

        if (RPM_MANUAL > 0) {
            rpmRaw = RPM_MANUAL;
        } else {
            double baza = lookupInterpolated(distanceRPM);
            rpmRaw = baza + RPM_OFFSET;
        }

        if (primaCitire) {
            rpmFiltered = rpmRaw;
            primaCitire = false;
        } else {
            rpmFiltered = rpmFiltered + alpha * (rpmRaw - rpmFiltered);
        }
    }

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

    public static boolean ALIANTA_ALBASTRA = true;

    public static double SHOOTER_FWD = 2.0;
    public static double SHOOTER_LEFT = 0.0;

    public static double shooterX(double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        return x + SHOOTER_FWD * Math.cos(h) - SHOOTER_LEFT * Math.sin(h);
    }

    public static double shooterY(double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        return y + SHOOTER_FWD * Math.sin(h) + SHOOTER_LEFT * Math.cos(h);
    }

    public static boolean COS_OPUS = false;

    private int parteCos = 0;

    public void updateFromPose(double xRobot, double yRobot, double headingDeg) {
        // pozitia punctului de iesire (axa turelei = flywheel), nu centrul robotului
        double x = shooterX(xRobot, yRobot, headingDeg);
        double y = shooterY(xRobot, yRobot, headingDeg);

        if (parteCos == 0) {
            parteCos = (y >= 0) ? 1 : -1;
        } else if (y > FieldCoords.HISTEREZA_Y) {
            parteCos = 1;
        } else if (y < -FieldCoords.HISTEREZA_Y) {
            parteCos = -1;
        }

        double tx = ALIANTA_ALBASTRA ? FieldCoords.HIVE_X_BLUE : FieldCoords.HIVE_X_RED;

        int semnTinta = COS_OPUS ? -parteCos : parteCos;

        inFataCosului = y * semnTinta > FieldCoords.CELL_Y;

        updateFromTurela(x, y, headingDeg);
        updateTarget(tx, semnTinta * FieldCoords.CELL_Y);
    }

    public int getParteCos() { return parteCos; }

    public double getTargetX() { return txTP; }
    public double getTargetY() { return tyTP; }

    public boolean isDistantaPosibila() { return distantaPosibila; }

    public boolean isInFataCosului() { return inFataCosului; }

    public double getX() { return xTP; }
    public double getY() { return yTP; }
    public double getHeadingDeg() { return headingDegTP; }

    public double getRPMRaw() { return rpmRaw; }
    public double getRPM() { return rpmFiltered; }
    public double getDistance() { return distanceRPM; }
    public double getDistanceOrizontala() { return distantaOrizontala; }

    public void setFilterAlpha(double a) {
        if (a < 0.0) a = 0.0;
        if (a > 1.0) a = 1.0;
        this.alpha = a;
    }

    private double lookupInterpolated(double d) {
        // clamp la capete
        if (d <= distIn[0]) return rpm[0];
        // tabelele pot avea lungimi diferite: se folosesc doar perechile complete
        int last = Math.min(distIn.length, rpm.length) - 1;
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

        //ia ultimul rpm daca da fail ceva
        return rpm[last];
    }
}
