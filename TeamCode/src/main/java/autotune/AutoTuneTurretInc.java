package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-tune complet pentru turelaIncremental (doar encoderul motorului). Salveaza in "turretIncremental" daca trece. */
@TeleOp(name = "AutoTune Turret Inc", group = "AutoTune")
public class AutoTuneTurretInc extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTuneIncremental());
    }
}
