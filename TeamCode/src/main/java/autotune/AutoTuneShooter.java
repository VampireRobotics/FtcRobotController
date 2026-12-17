package autotune;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Fully automatic calibration: INIT shows the checklist, START runs it, passing gains are saved and loaded. */
//@Disabled
@TeleOp(name = "AutoTune Shooter", group = "AutoTune")
public class AutoTuneShooter extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new ShooterTune());
    }
}
