package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Fully automatic calibration: INIT shows the checklist, START runs it, passing gains are saved and loaded. */
@TeleOp(name = "AutoTune Transfer", group = "AutoTune")
public class AutoTuneTransfer extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TransferTune());
    }
}
