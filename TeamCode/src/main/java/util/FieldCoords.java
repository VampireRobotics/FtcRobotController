package util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Sistemul de coordonate al terenului BIOBUZZ (inch).
 *
 * Zero-ul: pe peretele dinspre alianta ROSIE, la jumatatea terenului luata pe verticala.
 *   X: 0..144, creste spre alianta albastra.
 *   Y: -72..+72, pozitiv spre partea opusa publicului, negativ spre public.
 *   Heading: neschimbat (0 = spre +X, creste trigonometric).
 *
 * Sistemul vechi ("stanga jos"): zero in coltul stanga-jos, vazut dinspre public.
 *
 * COSURI (manual TU11, sectiunea 9.6): structura HIVE e in centrul terenului. Fiecare alianta are
 * un HIVE cu doua CELL-uri, unul spre +Y si unul spre -Y, simetrice fata de Y = 0. Cand HIVE-ul
 * face TIP, CELL-ul de sus trece pe partea cealalta, deci tinta e aceeasi in oglinda: (x, -y).
 */
@Config
@Configurable
public class FieldCoords {

    public static final double FIELD_SIZE_IN = 144.0;

    /** Pozitia zero-ului nou, masurata in sistemul vechi (stanga jos). */
    public static final double ZERO_X_STANGA_JOS = 0.0;
    public static final double ZERO_Y_STANGA_JOS = FIELD_SIZE_IN / 2.0;

    // ===== Cosurile =====
    /** X-ul HIVE-urilor: centrul terenului (72) -/+ jumatate din 25.5 (Figura 9-10). */
    public static double HIVE_X_BLUE = 83.0;
    public static double HIVE_X_RED = 59.0;

    /**
     * |Y| al centrului deschiderii CELL-ului de sus. Estimat din Figurile 9-9 si 9-10
     * (HIVE inclinat la 30 grade). De verificat pe teren.
     */
    public static double CELL_Y = 14.0;

    /** Cat trebuie sa treaca robotul de Y = 0 ca sa se schimbe cosul (anti-tremurat turela). */
    public static double HISTEREZA_Y = 2.0;

    // ===== Elemente de teren (manual TU11, sistemul nou) =====
    /** Mijlocul terenului pe X: in AUTO rosu are x < 72, albastru x > 72 (regula G402). */
    public static final double MIJLOC_X = FIELD_SIZE_IN / 2.0;

    /**
     * Baza cadrului HIVE (Figura 9-8): 38.95 in pe X (adancime), 49.46 in pe Y (latime),
     * centrata in mijlocul terenului. Jumatati din dimensiuni.
     */
    public static double HIVE_CADRU_JUM_X = 19.5;
    public static double HIVE_CADRU_JUM_Y = 24.75;

    /**
     * Cele 4 FLOWER-uri, pe pereti, {x, y}. ESTIMATE din Figurile 9-2 si 10-2 (cate 24 in
     * fata de mijloc); de masurat pe teren.
     */
    public static final double[][] FLORI = {
            {50.0, 72.0},    // perete spate, partea rosie
            {144.0, 24.0},   // perete albastru
            {0.0, -24.0},    // perete rosu
            {94.0, -72.0},   // perete public, partea albastra
    };

    // ===== Limite teren =====
    /** Cat de mult din pozitie e ramasa in teren (robotul nu iese fizic, deci orice in afara = eroare de odometrie). */
    public static double clampX(double x) {
        return Math.max(0.0, Math.min(FIELD_SIZE_IN, x));
    }

    public static double clampY(double y) {
        double m = FIELD_SIZE_IN / 2.0;
        return Math.max(-m, Math.min(m, y));
    }

    // ===== Conversii =====
    public static double xDinStangaJos(double xStangaJos) {
        return xStangaJos - ZERO_X_STANGA_JOS;
    }

    public static double yDinStangaJos(double yStangaJos) {
        return yStangaJos - ZERO_Y_STANGA_JOS;
    }

    /** Coordonate masurate din stanga jos -> sistemul nou. Heading in radiani. */
    public static Pose dinStangaJos(double x, double y, double headingRad) {
        return new Pose(xDinStangaJos(x), yDinStangaJos(y), headingRad);
    }

    /** Sistemul nou -> stanga jos (pentru codul care inca lucreaza in sistemul vechi). */
    public static Pose inStangaJos(Pose p) {
        if (p == null) return null;
        return new Pose(p.x() + ZERO_X_STANGA_JOS, p.y() + ZERO_Y_STANGA_JOS, p.heading());
    }
}
