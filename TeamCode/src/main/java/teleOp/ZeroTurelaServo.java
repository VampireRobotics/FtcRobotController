package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Pune ambele servouri ale turelei pe 0.0 (zero, cu fata spre spatele robotului) si le tine acolo.
 * ATENTIE: turela se misca de la INIT.
 */
@TeleOp(name = "ZeroTurelaServo")
public class ZeroTurelaServo extends LinearOpMode {

    private static final double POZ_ZERO = 0.0;

    @Override
    public void runOpMode() {
        Servo s1 = hardwareMap.get(Servo.class, "servoTurela1");
        Servo s2 = hardwareMap.get(Servo.class, "servoTurela2");

        s1.setPosition(POZ_ZERO);
        s2.setPosition(POZ_ZERO);

        telemetry.addData("Ambele servouri pe", POZ_ZERO);
        telemetry.update();

        waitForStart();

        // Retrimitem dupa START, apoi tinem pozitia pana la STOP.
        s1.setPosition(POZ_ZERO);
        s2.setPosition(POZ_ZERO);
        while (opModeIsActive()) idle();
    }
}
