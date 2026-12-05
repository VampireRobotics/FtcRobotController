package hardwareParts;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ShooterPSVRed extends ShooterPSV {

    public ShooterPSVRed(HardwareMap hw, Telemetry tel, CalculateTargetRPM calc) {
        super(hw, tel, calc);
        CalculateTargetRPM.ALIANTA_ALBASTRA = false;
    }
}
