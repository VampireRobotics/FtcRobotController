package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-tune doar pentru kI al turelei; celelalte gain-uri raman cum sunt. Salveaza doar daca trece. */
@TeleOp(name = "AutoTune Turret kI", group = "AutoTune")
public class AutoTuneTurretKI extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTune(TurretTune.Mode.KI));
    }
}
