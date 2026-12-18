package teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import hardwareParts.TurelaBioBuzz;
import hardwareParts.hbeBiobuzz;

/**
 * Calibrare Zero HBE: gaseste diferenta dintre 0-ul DIN FABRICA al HBE si 0-ul NOSTRU (turela drept in fata).
 *
 * Pasi:
 *   1. START: turela merge singura la cel mai apropiat 0 din fabrica (HBE = 0 mV) si se opreste (motor liber).
 *      TRIANGLE / Y = du-te din nou la 0-ul din fabrica.
 *   2. Muta turela CU MANA pana e exact drept in fata (0-ul adevarat al turelei).
 *   3. CROSS / X = salveaza: media a 50 de citiri devine hbeBiobuzz.ZERO_OFFSET_DEG, scrisa pe hub
 *      (biobuzz_gains.json, sectiunea "hbeZero", folosita automat de TurelaBioBuzz) + afisata ca s-o pui in cod.
 *   4. CIRCLE / B = test: turela merge la 0-ul nostru (calibrat), ca sa verifici ca e drept in fata.
 *   Orice comanda de miscare se opreste daca misti un stick sau dupa 4 s.
 *
 * Motorul ramane FLOAT cand nu merge singur, ca sa poata fi miscat cu mana.
 */
@Configurable
@TeleOp(name = "Calibrare Zero HBE", group = "calibrare")
public class CalibrareZeroHBE extends LinearOpMode {

    public static double MAX_POWER = 0.35;
    /** Gata cand e la sub atatea grade de HBE de tinta (~0.35 grade de turela). */
    public static double DONE_HBE_DEG = 2.0;
    /** Siguranta: nu se misca mai mult de atat (grade turela) intr-o comanda (sens gresit = fuge spre urmatorul 0). */
    public static double MAX_TRAVEL_DEG = 40.0;
    public static double TIMEOUT_S = 4.0;
    public static double GLITCH_HBE_DEG = 45.0;

    private DcMotor motor;
    private hbeBiobuzz hbe;

    // unghi HBE filtrat de glitch-uri + desfasurat (rotatii numarate), pentru miscare si siguranta
    private double lastGood = Double.NaN;
    private double unwrapped = 0;
    private int suspect = 0;

    private String status = "";

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry()); // si in Panels
        motor = hardwareMap.get(DcMotor.class, "motorTurela");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(DcMotorSimple.Direction.REVERSE); // ca in TurelaBioBuzz
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
        hbe = new hbeBiobuzz(hardwareMap); // incarca si offset-ul salvat, daca exista

        while (!isStarted() && !isStopRequested()) {
            read();
            telemetry.addLine("Calibrare Zero HBE. START = turela merge la 0-ul din fabrica.");
            telemetry.addLine("Turela trebuie sa fie la < ~30 deg de fata ca sa nu treaca prin limite.");
            show();
        }
        if (isStopRequested()) return;

        driveTo(0.0, "0-ul din fabrica");

        boolean prevX = false, prevY = false, prevB = false;
        while (opModeIsActive()) {
            read();
            boolean x = gamepad1.x || gamepad1.cross;
            boolean y = gamepad1.y || gamepad1.triangle;
            boolean b = gamepad1.b || gamepad1.circle;

            if (x && !prevX) saveZero();
            if (y && !prevY) driveTo(0.0, "0-ul din fabrica");
            if (b && !prevB) {
                if (hbeBiobuzz.isCalibrated()) driveTo(hbeBiobuzz.ZERO_OFFSET_DEG, "0-ul nostru");
                else status = "Nu e calibrat inca: apasa X la 0-ul adevarat.";
            }
            prevX = x; prevY = y; prevB = b;

            telemetry.addLine("Muta turela CU MANA exact drept in fata, apoi X / CROSS = salveaza.");
            telemetry.addLine("Y / TRIANGLE = la 0-ul din fabrica   B / CIRCLE = test la 0-ul nostru");
            show();
        }
        motor.setPower(0);
    }

    /** Citire HBE + desfasurare cu filtru de glitch (salturile de la trecerea prin 0 mV). */
    private void read() {
        hbe.update();
        double raw = hbe.getRawDeg();
        if (Double.isNaN(lastGood)) { lastGood = raw; return; }
        double d = hbeBiobuzz.wrap180(raw - lastGood);
        if (Math.abs(d) <= GLITCH_HBE_DEG || ++suspect >= 3) {
            unwrapped += d;
            lastGood = raw;
            suspect = 0;
        }
    }

    /** Duce turela (cu motorul) la cel mai apropiat punct unde HBE arata targetFactoryDeg, apoi motor liber. */
    private void driveTo(double targetFactoryDeg, String nume) {
        double start = unwrapped;
        long t0 = System.nanoTime();
        int inside = 0;
        double first = TurelaBioBuzz.ENCODER_DIR * hbeBiobuzz.wrap180(targetFactoryDeg - lastGood)
                / TurelaBioBuzz.HBE_RAPORT;
        if (Math.abs(first) > MAX_TRAVEL_DEG) {
            // la 1:1 0-ul din fabrica poate fi oriunde, chiar in spatele robotului: nu plecam spre el singuri
            status = String.format("%s e la %.0f deg de turela de aici (> %.0f): nu merg singur, muta cu mana.",
                    nume, first, MAX_TRAVEL_DEG);
            return;
        }
        status = "Merge la " + nume + "...";
        while (opModeIsActive()) {
            read();
            double errHbe = hbeBiobuzz.wrap180(targetFactoryDeg - lastGood);
            double errTurret = TurelaBioBuzz.ENCODER_DIR * errHbe / TurelaBioBuzz.HBE_RAPORT;
            double movedTurret = Math.abs(unwrapped - start) / TurelaBioBuzz.HBE_RAPORT;
            double t = (System.nanoTime() - t0) / 1e9;

            if (Math.abs(errHbe) < DONE_HBE_DEG) {
                if (++inside >= 10) { status = "Ajuns la " + nume + "."; break; }
            } else {
                inside = 0;
            }
            if (movedTurret > MAX_TRAVEL_DEG) {
                status = "OPRIT: s-a miscat > " + MAX_TRAVEL_DEG + " deg fara sa ajunga (ENCODER_DIR / MOTOR_DIR gresit?)";
                break;
            }
            if (t > TIMEOUT_S) { status = "OPRIT: timeout (frecare mare?). Muta cu mana."; break; }
            if (Math.abs(gamepad1.left_stick_x) + Math.abs(gamepad1.left_stick_y)
                    + Math.abs(gamepad1.right_stick_x) + Math.abs(gamepad1.right_stick_y) > 0.3) {
                status = "Oprit din stick.";
                break;
            }

            double u = TurelaBioBuzz.kP * errTurret + TurelaBioBuzz.kS * Math.signum(errTurret);
            if (Math.abs(errHbe) < DONE_HBE_DEG) u = 0;
            u = Range.clip(u, -MAX_POWER, MAX_POWER);
            motor.setPower(u * TurelaBioBuzz.MOTOR_DIR);

            telemetry.addData("Merge la", "%s: eroare %.1f deg HBE (%.2f deg turela), putere %.2f",
                    nume, errHbe, errTurret, u);
            show();
        }
        motor.setPower(0);
    }

    private void saveZero() {
        motor.setPower(0);
        double offset = hbe.readAveragedRawDeg(50);
        boolean ok = hbeBiobuzz.setAndSaveZero(offset);
        String line = String.format("ZERO_OFFSET_DEG = %.2f; ZERO_CALIBRATED = true;  (%.1f mV)",
                hbeBiobuzz.ZERO_OFFSET_DEG, hbeBiobuzz.zeroOffsetMv());
        RobotLog.ii("CalibrareZeroHBE", line);
        status = (ok ? "SALVAT pe hub. " : "NU s-a putut scrie pe hub! ") + "Pune in hbeBiobuzz.java: " + line;
    }

    private void show() {
        double fs = hbeBiobuzz.fullScaleMv();
        telemetry.addData("HBE", "%.1f mV (din %.0f) = %.2f deg din fabrica", hbe.getMv(), fs, hbe.getRawDeg());
        if (hbeBiobuzz.isCalibrated()) {
            double rel = hbeBiobuzz.toOurDeg(lastGood);
            telemetry.addData("Zero nostru", "%.2f deg din fabrica = %.1f mV",
                    hbeBiobuzz.ZERO_OFFSET_DEG, hbeBiobuzz.zeroOffsetMv());
            telemetry.addData("Fata de 0-ul nostru", "%.1f deg HBE = %.2f deg turela",
                    rel, TurelaBioBuzz.ENCODER_DIR * rel / TurelaBioBuzz.HBE_RAPORT);
        } else {
            telemetry.addLine("Zero nostru: NECALIBRAT");
        }
        telemetry.addData("Miscare de la START", "%.1f deg turela",
                TurelaBioBuzz.ENCODER_DIR * unwrapped / TurelaBioBuzz.HBE_RAPORT);
        telemetry.addData("Miscare HBE de la START", "%.1f deg HBE (HBE_RAPORT = %.3f)",
                unwrapped, TurelaBioBuzz.HBE_RAPORT);
        if (!status.isEmpty()) telemetry.addLine(status);
        telemetry.update();
    }
}
