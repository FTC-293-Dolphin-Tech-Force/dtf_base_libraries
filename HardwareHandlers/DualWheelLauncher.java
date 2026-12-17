package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;


public class DualWheelLauncher {


    public static double TICKS_PER_REV = 28;
    public static double MAX_RPM = 6000;
    public static double P = 3.0, I = 0.0, D = 0.0;

    DcMotorEx[] motors = new DcMotorEx[2];
    double targetRPM = 0;
    boolean launching;



    public DualWheelLauncher(HardwareMap map, String[] motorNames, boolean[] reversed) {
        double F = 32767.0 / (MAX_RPM * TICKS_PER_REV / 60.0);
        PIDFCoefficients coeffs = new PIDFCoefficients(P, I, D, F);
        for (int x = 0; x < motors.length; x++) {
            motors[x] = setUpMotor(map, motorNames[x], reversed[x], coeffs);
        }
    }

    public DcMotorEx setUpMotor(HardwareMap map, String motorName, boolean isReversed, PIDFCoefficients pidf) {
        DcMotorEx motor = map.get(DcMotorEx.class, motorName);
        if (isReversed) motor.setDirection(DcMotorEx.Direction.REVERSE);
        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        return motor;
    }

    public void setLauncherRPM(double rpm) { targetRPM = rpm; }

    public void incrementSpeed(double rpm) { targetRPM += rpm; }

    public void launch() { launching = true; }

    public void stopLaunching() { launching = false; }

    public void update() {
        double ticksPerSecond = launching ? targetRPM * TICKS_PER_REV / 60.0 : 0;
        for (DcMotorEx motor : motors) motor.setVelocity(ticksPerSecond);
    }

    public double getVelocitySetpoint() { return launching ? targetRPM : 0; }

    public double[] getVelocityFeedback() {
        return new double[]{motors[0].getVelocity() * 60.0 / TICKS_PER_REV,
                motors[1].getVelocity() * 60.0 / TICKS_PER_REV};
    }
}
