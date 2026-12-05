package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="testPozServo")
public class testPozServo extends LinearOpMode {

    private static final String SERVO_NAME = "servo";

    @Override
    public void runOpMode() throws InterruptedException {

        Servo servo = hardwareMap.get(Servo.class, SERVO_NAME);
        double pozCurenta = 0.5;
        servo.setPosition(pozCurenta);
        servo.setPosition(0);
        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.crossWasPressed()) {
                pozCurenta = 0.25;
                servo.setPosition(pozCurenta);
            } else if (gamepad1.squareWasPressed()) {
                pozCurenta = 0.5;
                servo.setPosition(pozCurenta);
            } else if (gamepad1.triangleWasPressed()) {
                pozCurenta = 0.75;
                servo.setPosition(pozCurenta);
            } else if (gamepad1.circleWasPressed()) {
                pozCurenta = 1;
                servo.setPosition(pozCurenta);
            } else if(gamepad1.rightBumperWasPressed()) {
                servo.setPosition(0.35);
            }

            telemetry.addData("Servo", SERVO_NAME);
            telemetry.addData("Pozitie", "%.2f", pozCurenta);
            telemetry.addLine("Cross=0.0  Patrat=0.25  Triunghi=0.5  Cerc=1.0");
            telemetry.update();
        }
    }
}
