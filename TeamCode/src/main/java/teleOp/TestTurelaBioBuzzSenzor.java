package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

import hardwareParts.TurelaBioBuzz;

/**
 * Test doar pentru senzorul turelei (HBE analogic, portul "absolutehbe"), FARA putere pe motor: motorul e liber (FLOAT), turela se
 * misca cu mana. Turela drept in fata la INIT (devine 0).
 *
 * Verifici:
 *   - unghiul CRESTE cand fata turelei se roteste spre STANGA robotului (trigonometric, vazut de sus);
 *     daca scade -> TurelaBioBuzz.ENCODER_DIR = -1;
 *   - la 90 de grade reali de turela citesti ~90 (altfel HBE_RAPORT gresit);
 *   - dupa ce o misti mult si o aduci inapoi drept in fata, unghiul revine la ~0;
 *   - "fortate" ramane 0 cat timp viteza max nu trece de "sigura" (altfel s-au pierdut rotatii).
 * CROSS = re-zero (turela trebuie sa fie drept in fata).
 *
 * Fiecare citire se scrie in /sdcard/FIRST/turela_senzor.csv (suprascris la fiecare pornire):
 * t_ms, tensiune, unghi HBE, unghi HBE total, unghi turela, viteza turela,
 * flag (0 normal, 1 ignorat = glitch, 2 salt acceptat).
 * Il copiezi cu Android Studio (Device Explorer) sau: adb pull /sdcard/FIRST/turela_senzor.csv
 */
@TeleOp(name = "Test Turela BioBuzz Senzor", group = "test")
public class TestTurelaBioBuzzSenzor extends LinearOpMode {

    @Override
    public void runOpMode() {
        TurelaBioBuzz turela = new TurelaBioBuzz(hardwareMap);
        turela.motorTurela.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turela.motorTurela.setPower(0);
        turela.init();

        double maxVel = 0, minDeg = 0, maxDeg = 0, vMin = 99, vMax = -99;

        File logFile = new File(AppUtil.FIRST_FOLDER, "turela_senzor.csv");
        BufferedWriter log = null;
        try {
            log = new BufferedWriter(new FileWriter(logFile, false));
            log.write("t_ms,volt,hbe_raw_deg,hbe_total_deg,turela_deg,turela_dps,flag\n");
        } catch (IOException e) {
            log = null;
        }
        long t0 = System.nanoTime();

        while (!isStopRequested()) {
            if (gamepad1.crossWasPressed()) {
                turela.init();
                maxVel = 0; minDeg = 0; maxDeg = 0; vMin = 99; vMax = -99;
            }

            turela.readAngleDeg();      // doar citire, fara controler
            turela.setRawPower(0);      // motorul nu primeste niciodata putere

            if (log != null) {
                try {
                    log.write(String.format(Locale.US, "%.2f,%.4f,%.1f,%.1f,%.2f,%.1f,%d\n",
                            (System.nanoTime() - t0) / 1e6, turela.voltage, turela.hbeRawDeg, turela.hbeTotalDeg,
                            turela.angleDeg, turela.turretVelDegS, turela.lastSampleFlag));
                } catch (IOException e) {
                    log = null;
                }
            }

            maxVel = Math.max(maxVel, Math.abs(turela.turretVelDegS));
            minDeg = Math.min(minDeg, turela.angleDeg);
            maxDeg = Math.max(maxDeg, turela.angleDeg);
            vMin = Math.min(vMin, turela.voltage);
            vMax = Math.max(vMax, turela.voltage);

            telemetry.addLine("Motor FARA putere. Misca turela cu mana. CROSS = re-zero (turela drept in fata).");
            telemetry.addData("Log", log != null ? logFile.getAbsolutePath() : "NU se poate scrie");
            telemetry.addData("HBE_RAPORT / ENCODER_DIR", "%.3f / %.0f", TurelaBioBuzz.HBE_RAPORT, TurelaBioBuzz.ENCODER_DIR);
            telemetry.addData("HBE tensiune / unghi", "%.3f V / %.1f deg", turela.voltage, turela.hbeRawDeg);
            telemetry.addData("V min / max", "%.3f / %.3f", vMin, vMax);
            telemetry.addData("Rotatii HBE", turela.rotatii);
            telemetry.addData("Glitch-uri / fortate", "%d / %d", turela.glitchCount, turela.forcedAccepts);
            telemetry.addData("Ultim glitch: unghi HBE / V / abatere", "%.0f deg / %.3f V / %.0f deg",
                    turela.lastGlitchRawDeg, turela.lastGlitchV, turela.lastGlitchDevDeg);
            telemetry.addData("Unghi turela", "%.2f deg", turela.angleDeg);
            telemetry.addData("Unghi min / max", "%.1f / %.1f deg", minDeg, maxDeg);
            telemetry.addData("Viteza turela acum / max / sigura", "%.0f / %.0f / %.0f deg/s",
                    turela.turretVelDegS, maxVel, turela.safeTurretSpeedDegS());
            telemetry.addData("Citire HBE acum / max", "%.1f / %.1f ms", turela.sampleMs, turela.maxSampleMs);
            telemetry.update();
        }
        if (log != null) {
            try { log.close(); } catch (IOException ignored) { }
        }
    }
}
