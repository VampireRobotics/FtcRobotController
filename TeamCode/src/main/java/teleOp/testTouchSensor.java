package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.TouchSensor;

@TeleOp(name = "testTouchSensor")
public class testTouchSensor extends LinearOpMode {
    private TouchSensor touchSensor;

    @Override
    public void runOpMode() {
        touchSensor = hardwareMap.get(TouchSensor.class, "senzorTouch");

        waitForStart();

        while (opModeIsActive()) {
            // Active-low: getState() is false when pressed, true when not pressed
            boolean isPressed = !touchSensor.isPressed();

            if (isPressed) {
                telemetry.addData("Touch Sensor", "Not Pressed");
            }
            else {
                telemetry.addData("Touch Sensor", "PRESSED");
            }
            telemetry.update();
        }
    }
}
