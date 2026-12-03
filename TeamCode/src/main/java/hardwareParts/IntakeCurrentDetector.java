package hardwareParts;

/**
 * Detecteaza "intake plin" (4 POLLEN) din curentul motorului de intake:
 * cand curentul filtrat ramane peste {@link #fullAmps} fara intrerupere cel putin {@link #holdMs},
 * dupa ce a trecut socul de pornire ({@link #inrushMs}).
 *
 * Java pur (fara dependente FTC) ca sa poata fi testat offline. Valorile se seteaza din
 * campurile @Config ale autonomiei (vezi AutoBioBuzzCurent) si se calibreaza pe robot.
 */
public class IntakeCurrentDetector {

    // ===== Tunabile (se pot schimba in timpul rularii) =====
    /** Prag de curent [A] peste care consideram intake-ul "incarcat". CALIBREAZA pe robot. */
    public double fullAmps = 4.0;
    /** Cat timp continuu trebuie sa stea peste prag. */
    public long holdMs = 250;
    /** Dupa pornirea intake-ului ignoram curentul atata timp (curent de pornire). */
    public long inrushMs = 350;
    /** Histereza: dupa ce a trecut pragul, ramane "peste" pana scade sub fullAmps - hystAmps. */
    public double hystAmps = 0.5;
    /** Filtru exponential (0..1; mai mic = mai neted, mai lent). */
    public double emaAlpha = 0.35;

    // ===== Stare =====
    private double filtered = 0;
    private long activeSinceMs = -1;
    private long aboveSinceMs = -1;
    private boolean above = false;
    private boolean full = false;

    /**
     * Apeleaza in fiecare loop.
     * @param amps   curentul motorului de intake
     * @param nowMs  timpul curent
     * @param active true doar cat intake-ul merge INAINTE (la oprire / invers se reseteaza)
     */
    public void update(double amps, long nowMs, boolean active) {
        if (!active) {
            activeSinceMs = -1;
            aboveSinceMs = -1;
            above = false;
            return;
        }
        if (activeSinceMs < 0) {
            activeSinceMs = nowMs;
            filtered = amps;
        } else {
            filtered += emaAlpha * (amps - filtered);
        }
        if (full) return;                                  // latch pana la rearm()
        if (nowMs - activeSinceMs < inrushMs) return;      // socul de pornire

        above = above ? filtered > fullAmps - hystAmps : filtered > fullAmps;
        if (!above) {
            aboveSinceMs = -1;
            return;
        }
        if (aboveSinceMs < 0) aboveSinceMs = nowMs;
        if (nowMs - aboveSinceMs >= holdMs) full = true;
    }

    /** true cand curentul a stat constant ridicat (ramane true pana la {@link #rearm()}). */
    public boolean isFull() { return full; }

    public double getFiltered() { return filtered; }

    /** Dupa aruncare: se reia detectia de la zero. */
    public void rearm() {
        full = false;
        above = false;
        aboveSinceMs = -1;
        activeSinceMs = -1;
    }
}
