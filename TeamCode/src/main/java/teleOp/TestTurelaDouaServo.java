package teleOp;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Test pentru turela 360 pe doua servouri (servoTurela1 + servoTurela2, aceeasi pozitie la ambele).
 * Unghiurile sunt fata de zero (servo 0.0, cu fata spre spatele robotului): 0 .. 360 grade, intr-un singur sens.
 * ATENTIE: la INIT turela merge pe zero.
 *
 * Gamepad 1 (PlayStation):
 *   X (cross) = zero | patrat = UNGHI_PATRAT | cerc = UNGHI_CERC
 *   triunghi = UNGHI_TRIUNGHI | dpad sus = UNGHI_SUS
 *   dpad stanga/dreapta = -/+ PAS_FIN | L1/R1 = -/+ PAS_MARE
 *   dpad jos = stop (ramane la unghiul comandat acum)
 */
@Config
@Configurable
@TeleOp(name = "TestTurelaDouaServo", group = "Test")
public class TestTurelaDouaServo extends LinearOpMode {

    /** Pozitia servo la care turela e pe zero. */
    public static double POZ_ZERO = 0.0;
    /** Cate grade face TURELA cand servoul merge de la 0 la 1. De masurat pe robot! */
    public static double GRADE_CURSA = 360.0;

    public static double UNGHI_PATRAT = 90.0;
    public static double UNGHI_CERC = 180.0;
    public static double UNGHI_TRIUNGHI = 270.0;
    public static double UNGHI_SUS = 360.0;

    /** Limite software, in grade. */
    public static double UNGHI_MIN = 0.0;
    public static double UNGHI_MAX = 360.0;

    public static double PAS_FIN = 2.0;
    public static double PAS_MARE = 15.0;

    /** Viteza rampei, in grade pe secunda. */
    public static double VITEZA = 180.0;

    @Override
    public void runOpMode() {
        Servo s1 = hardwareMap.get(Servo.class, "servoTurela1");
        Servo s2 = hardwareMap.get(Servo.class, "servoTurela2");

        double tinta = 0.0;
        double comanda = 0.0;
        s1.setPosition(pozitie(comanda));
        s2.setPosition(pozitie(comanda));

        telemetry.addLine("Turela pe zero. Apasa START.");
        telemetry.update();
        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed()) tinta = 0.0;
            if (gamepad1.squareWasPressed()) tinta = UNGHI_PATRAT;
            if (gamepad1.circleWasPressed()) tinta = UNGHI_CERC;
            if (gamepad1.triangleWasPressed()) tinta = UNGHI_TRIUNGHI;
            if (gamepad1.dpadUpWasPressed()) tinta = UNGHI_SUS;

            if (gamepad1.dpadLeftWasPressed()) tinta -= PAS_FIN;
            if (gamepad1.dpadRightWasPressed()) tinta += PAS_FIN;
            if (gamepad1.leftBumperWasPressed()) tinta -= PAS_MARE;   // L1
            if (gamepad1.rightBumperWasPressed()) tinta += PAS_MARE;  // R1

            if (gamepad1.dpadDownWasPressed()) tinta = comanda;
            tinta = Math.max(UNGHI_MIN, Math.min(UNGHI_MAX, tinta));

            double pasMax = Math.abs(VITEZA) * timer.seconds();
            timer.reset();
            comanda += Range.clip(tinta - comanda, -pasMax, pasMax);

            double poz = pozitie(comanda);
            s1.setPosition(poz);
            s2.setPosition(poz);

            telemetry.addData("Tinta (grade)", "%.1f", tinta);
            telemetry.addData("Comanda (grade)", "%.1f", comanda);
            telemetry.addData("Pozitie servo", "%.3f", poz);
            telemetry.addLine("X=zero  patrat/cerc/triunghi/dpad sus=unghiuri");
            telemetry.addLine("dpad st/dr=pas fin  L1/R1=pas mare  dpad jos=stop");
            telemetry.update();
        }
    }

    /** Grade turela -> pozitie servo (0..1). */
    private static double pozitie(double grade) {
        return Math.max(0.0, Math.min(1.0, POZ_ZERO + grade / GRADE_CURSA));
    }
}
