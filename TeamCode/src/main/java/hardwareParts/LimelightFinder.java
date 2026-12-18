package hardwareParts;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * Gaseste Limelight-ul in configuratie: intai dupa numele "limelight", altfel primul Limelight3A configurat
 * (orice nume). Arunca exceptie doar daca nu exista niciun Limelight in configuratia activa.
 */
public final class LimelightFinder {
    public static final String NUME = "limelight";

    private LimelightFinder() {}

    public static Limelight3A find(HardwareMap hw) {
        Limelight3A ll = hw.tryGet(Limelight3A.class, NUME);
        if (ll != null) return ll;
        List<Limelight3A> all = hw.getAll(Limelight3A.class);
        if (!all.isEmpty()) return all.get(0);
        throw new IllegalArgumentException("niciun Limelight3A in configuratia activa (Configure Robot -> Scan, "
                + "apoi da-i numele \"" + NUME + "\" si salveaza)");
    }
}
