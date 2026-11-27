package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "testTouchSensor")
public class testTouchSensor extends LinearOpMode {
    private DigitalChannel touchSensor;

    @Override
    public void runOpMode() {
        touchSensor = hardwareMap.get(DigitalChannel.class, "touch_sensor");
        touchSensor.setMode(DigitalChannel.Mode.INPUT);

        waitForStart();

        while (opModeIsActive()) {
            // Active-low: getState() is false when pressed, true when not pressed
            boolean isPressed = !touchSensor.getState();

            if (isPressed) {
                telemetry.addData("Touch Sensor", "PRESSED");
            } else {
                telemetry.addData("Touch Sensor", "Not Pressed");
            }
            telemetry.update();
        }
    }
}
