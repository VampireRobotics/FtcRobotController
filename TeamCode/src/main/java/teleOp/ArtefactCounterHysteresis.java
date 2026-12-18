package teleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@Configurable
@TeleOp(name = "Artefact Counter (Hysteresis)", group = "Test")
public class ArtefactCounterHysteresis extends LinearOpMode {

    // Tunable via FTC Dashboard (http://192.168.43.1:8080/dash)
    public static double DETECT_THRESHOLD_CM = 10.0;
    public static long   MIN_DETECT_MS       = 20;
    public static long   COOLDOWN_MS         = 120;
    public static double DURATION_MINUTES    = 11.0;
    public static double ERROR_THRESHOLD_CM  = 250.0;
    public static long   STALE_MS            = 500;  // no fresh reading for this long = sensor stalled

    // Period boundaries in seconds from TELEOP start (absolute time minus 75s auto+transition)
    private static final double[] PERIOD_START_SEC = {
            0, 95, 105, 115, 225, 235, 245, 355, 365, 375, 485, 495, 505, 615, 625, 635
    };
    private static final String[] PERIOD_NAME = {
            "SCORING 1", "PARKING 1", "BUZZER 1",
            "SCORING 2", "PARKING 2", "BUZZER 2",
            "SCORING 3", "PARKING 3", "BUZZER 3",
            "SCORING 4", "PARKING 4", "BUZZER 4",
            "SCORING 5", "ENDGAME", "MATCH END BUZZER", "MATCH OVER"
    };

    private enum State { ARMED, DETECTING, WAIT_FOR_CLEAR }

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        DistanceSensor sensor  = hardwareMap.get(DistanceSensor.class, "distance");
        AsyncDistanceReader reader = new AsyncDistanceReader(sensor, this);
        reader.start();
        ElapsedTime detTimer   = new ElapsedTime();
        ElapsedTime matchTimer = new ElapsedTime();

        int count     = 0;
        int countAt11 = -1;
        State state   = State.ARMED;

        telemetry.addLine("Artefact Counter (Hysteresis) gata. Apasa START.");
        telemetry.update();
        waitForStart();
        matchTimer.reset();

        boolean prevBack = false;

        try {
            while (opModeIsActive()) {
                double elapsedSec    = matchTimer.seconds();
                String currentPeriod = getPeriodName(elapsedSec);

                if (countAt11 == -1 && elapsedSec >= DURATION_MINUTES * 60.0) {
                    countAt11 = count;
                }

                boolean back = gamepad1.back;
                if (back && !prevBack) {
                    count     = 0;
                    countAt11 = -1;
                    matchTimer.reset();
                    state = State.ARMED;
                }
                prevBack = back;

                // During buzzer windows no artefacts move — freeze counting (dead time)
                boolean isBuzzer = currentPeriod.contains("BUZZER");
                if (isBuzzer) {
                    state = State.ARMED;
                    sendStatus(telemetry, dashboard, count, countAt11, elapsedSec, currentPeriod, "PAUZA (buzzer)");
                    sleep(20);
                    continue;
                }

                // Read is done on a background thread — this never blocks, even if the I2C bus glitches
                double dist = reader.getDistanceCm();

                // Sensor thread stalled (I2C hung under vibration) — keep timer/count alive, don't count
                if (reader.msSinceUpdate() > STALE_MS) {
                    sendTelemetry(telemetry, dashboard, count, countAt11, elapsedSec,
                            "SENZOR BLOCAT (recuperari " + reader.getResetCount() + ")", state);
                    sleep(20);
                    continue;
                }

                if (dist > ERROR_THRESHOLD_CM) {
                    sendTelemetry(telemetry, dashboard, count, countAt11, elapsedSec,
                            "EROARE SENZOR (recuperari " + reader.getResetCount() + ")", state);
                    sleep(20);
                    continue;
                }

                boolean discPresent = dist < DETECT_THRESHOLD_CM;

                switch (state) {
                    case ARMED:
                        if (discPresent) {
                            detTimer.reset();
                            state = State.DETECTING;
                        }
                        break;

                    case DETECTING:
                        if (!discPresent) {
                            state = State.ARMED;
                        } else if (detTimer.milliseconds() >= MIN_DETECT_MS) {
                            count++;
                            detTimer.reset();
                            state = State.WAIT_FOR_CLEAR;
                        }
                        break;

                    case WAIT_FOR_CLEAR:
                        if (!discPresent && detTimer.milliseconds() >= COOLDOWN_MS) {
                            state = State.ARMED;
                        }
                        break;
                }

                sendTelemetry(telemetry, dashboard, count, countAt11,
                        elapsedSec, String.format("%.1f", dist), state);

                sleep(20); // ~50Hz main loop
            }
        } finally {
            reader.stop(); // always kill the reader thread, even on interrupt/exception
        }
    }

    private void sendTelemetry(Telemetry t, FtcDashboard dashboard,
                               int count, int countAt11, double elapsedSec,
                               String dist, State state) {
        String period     = getPeriodName(elapsedSec);
        String periodLeft = formatTime(getSecsLeftInPeriod(elapsedSec));

        t.addData("NUMAR ARTEFACTE", count);
        t.addData("Timp", formatTime(elapsedSec));
        t.addData("Perioada", period);
        t.addData("Ramas in perioada", periodLeft);
        if (countAt11 >= 0) t.addData("La 11 minute", countAt11);
        t.addData("Distanta (cm)", dist);
        t.addData("Stare", state);
        t.addData("---", "BACK = reset");
        t.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("NUMAR ARTEFACTE", count);
        packet.put("Timp", formatTime(elapsedSec));
        packet.put("Perioada", period);
        packet.put("Ramas in perioada", periodLeft);
        if (countAt11 >= 0) packet.put("La 11 minute", countAt11);
        packet.put("Distanta (cm)", dist);
        packet.put("Stare", state.toString());
        dashboard.sendTelemetryPacket(packet);
    }

    private void sendStatus(Telemetry t, FtcDashboard dashboard,
                            int count, int countAt11, double elapsedSec,
                            String period, String status) {
        t.addData("NUMAR ARTEFACTE", count);
        t.addData("Timp", formatTime(elapsedSec));
        t.addData("Perioada", period);
        if (countAt11 >= 0) t.addData("La 11 minute", countAt11);
        t.addData("Senzor", status);
        t.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("NUMAR ARTEFACTE", count);
        packet.put("Timp", formatTime(elapsedSec));
        packet.put("Perioada", period);
        if (countAt11 >= 0) packet.put("La 11 minute", countAt11);
        packet.put("Senzor", status);
        dashboard.sendTelemetryPacket(packet);
    }

    private String getPeriodName(double sec) {
        for (int i = PERIOD_START_SEC.length - 1; i >= 0; i--) {
            if (sec >= PERIOD_START_SEC[i]) return PERIOD_NAME[i];
        }
        return PERIOD_NAME[0];
    }

    private double getSecsLeftInPeriod(double sec) {
        for (int i = PERIOD_START_SEC.length - 1; i >= 0; i--) {
            if (sec >= PERIOD_START_SEC[i]) {
                double end = (i < PERIOD_START_SEC.length - 1)
                        ? PERIOD_START_SEC[i + 1]
                        : DURATION_MINUTES * 60.0;
                return Math.max(0, end - sec);
            }
        }
        return 0;
    }

    private String formatTime(double seconds) {
        int m = (int) (seconds / 60);
        int s = (int) (seconds % 60);
        return String.format("%02d:%02d", m, s);
    }
}
