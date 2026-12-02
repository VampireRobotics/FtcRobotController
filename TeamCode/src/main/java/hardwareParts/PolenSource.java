package hardwareParts;

/** Ce are nevoie PolenSearchDrive de la o sursa de polen (limelightBB sau PolenDetector). */
public interface PolenSource {
    void update();
    boolean areBila();
    double getBilaTx();
    double getBilaTy();
    double getBilaTa();
    void modBile();
    void modBlueTag();
    void modRedTag();
    void setScorAlegere(boolean on);
    void telemetrie();

    /**
     * Toate detectiile din ultimul cadru, fiecare {tx, ty, ta}. Implicit doar bila aleasa;
     * sursele care pot da mai multe suprascriu metoda (autonomia filtreaza dupa pozitie pe teren).
     */
    default java.util.List<double[]> getDetectii() {
        java.util.List<double[]> l = new java.util.ArrayList<>();
        if (areBila()) l.add(new double[]{getBilaTx(), getBilaTy(), getBilaTa()});
        return l;
    }
}
