package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Citeste un senzor de distanta pe un thread separat, ca bucla principala sa nu se blocheze
 * daca magistrala I2C se incurca.
 */
class AsyncDistanceReader {

    private static final long PERIOD_MS = 10;
    /** Dupa atatea citiri esuate la rand, incercam sa resetam senzorul. */
    private static final int ERRORS_BEFORE_RESET = 10;

    private final DistanceSensor sensor;
    private final LinearOpMode opMode;
    private final Thread thread;

    private volatile boolean running = false;
    private volatile double distanceCm = Double.MAX_VALUE;
    private volatile long lastUpdateNanos = 0;
    private volatile int resetCount = 0;

    AsyncDistanceReader(DistanceSensor sensor, LinearOpMode opMode) {
        this.sensor = sensor;
        this.opMode = opMode;
        this.thread = new Thread(this::readLoop, "AsyncDistanceReader");
        this.thread.setDaemon(true);
    }

    void start() {
        running = true;
        thread.start();
    }

    void stop() {
        running = false;
        thread.interrupt();
    }

    /** Ultima distanta citita; Double.MAX_VALUE pana la prima citire reusita. */
    double getDistanceCm() {
        return distanceCm;
    }

    /** Milisecunde de la ultima citire reusita; Long.MAX_VALUE daca nu exista inca una. */
    long msSinceUpdate() {
        long last = lastUpdateNanos;
        return last == 0 ? Long.MAX_VALUE : (System.nanoTime() - last) / 1_000_000;
    }

    int getResetCount() {
        return resetCount;
    }

    private void readLoop() {
        int errors = 0;

        // isStopRequested acopera si cazul in care OpMode-ul e oprit inainte de START
        while (running && !opMode.isStopRequested()) {
            try {
                double d = sensor.getDistance(DistanceUnit.CM);
                if (Double.isNaN(d)) {
                    errors++;
                } else {
                    distanceCm = d;
                    lastUpdateNanos = System.nanoTime();
                    errors = 0;
                }
            } catch (RuntimeException e) {
                errors++;
            }

            if (errors >= ERRORS_BEFORE_RESET) {
                errors = 0;
                resetCount++;
                try {
                    sensor.resetDeviceConfigurationForOpMode();
                } catch (RuntimeException ignored) {
                    // incercam din nou la urmatoarea serie de erori
                }
            }

            try {
                Thread.sleep(PERIOD_MS);
            } catch (InterruptedException e) {
                return;
            }
        }
    }
}
