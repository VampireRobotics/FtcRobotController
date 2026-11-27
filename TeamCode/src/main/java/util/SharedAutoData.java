package util;

public class SharedAutoData {
    public static boolean hasPose = false;
    public static double lastX = 0.0;
    public static double lastY = 0.0;
    public static double lastHeadingRad = 0.0; // store radians (cleaner)

    // zero-ul turelei (unghiul encoderului cu turela drept in fata), citit la initul autonomiei
    public static boolean hasTurretZero = false;
    public static double turretZeroDeg = 0.0;
}
