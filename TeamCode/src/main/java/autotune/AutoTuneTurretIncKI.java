package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** turelaIncremental: doar kI; celelalte gain-uri raman cum sunt. Salveaza doar daca trece. */
@TeleOp(name = "AutoTune Turret Inc kI", group = "AutoTune")
public class AutoTuneTurretIncKI extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTuneIncremental(TurretTuneIncremental.Mode.KI));
    }
}
