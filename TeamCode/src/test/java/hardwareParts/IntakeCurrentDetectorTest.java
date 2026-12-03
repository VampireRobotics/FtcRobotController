package hardwareParts;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class IntakeCurrentDetectorTest {

    private IntakeCurrentDetector det() {
        IntakeCurrentDetector d = new IntakeCurrentDetector();
        d.fullAmps = 4.0; d.holdMs = 250; d.inrushMs = 350; d.hystAmps = 0.5; d.emaAlpha = 0.5;
        return d;
    }

    /** Ruleaza `amps` de la `fromMs` la `toMs` in pasi de 10 ms. */
    private long run(IntakeCurrentDetector d, double amps, long fromMs, long toMs) {
        for (long t = fromMs; t < toMs; t += 10) d.update(amps, t, true);
        return toMs;
    }

    @Test public void freeRunningNeverTriggers() {
        IntakeCurrentDetector d = det();
        run(d, 0.5, 0, 3000);
        assertFalse(d.isFull());
    }

    @Test public void inrushIsIgnored() {
        IntakeCurrentDetector d = det();
        long t = run(d, 8.0, 0, 300);          // soc de pornire, sub INRUSH
        assertFalse(d.isFull());
        run(d, 0.5, t, 2000);
        assertFalse(d.isFull());
    }

    @Test public void shortSpikeDoesNotTrigger() {
        IntakeCurrentDetector d = det();
        long t = run(d, 0.5, 0, 1000);
        t = run(d, 8.0, t, t + 100);           // < HOLD_MS
        run(d, 0.5, t, t + 1000);
        assertFalse(d.isFull());
    }

    @Test public void sustainedHighTriggersAndLatches() {
        IntakeCurrentDetector d = det();
        long t = run(d, 0.5, 0, 1000);
        t = run(d, 7.0, t, t + 600);
        assertTrue(d.isFull());
        run(d, 0.5, t, t + 500);
        assertTrue(d.isFull());                // ramane pana la rearm
        d.rearm();
        assertFalse(d.isFull());
    }

    @Test public void stoppingIntakeResets() {
        IntakeCurrentDetector d = det();
        long t = run(d, 0.5, 0, 1000);
        t = run(d, 7.0, t, t + 150);           // inca sub HOLD_MS
        d.update(7.0, t, false);               // intake oprit
        run(d, 7.0, t + 10, t + 200);          // reporneste: din nou in inrush
        assertFalse(d.isFull());
    }
}
