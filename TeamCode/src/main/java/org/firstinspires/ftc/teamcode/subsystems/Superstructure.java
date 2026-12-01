package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;

@Config
public class Superstructure {
    public static final Flywheel flywheel = new Flywheel();
    public static final Gate gate = new Gate();
    public static final Feeder feeder = new Feeder();
    public static final Intake intake = new Intake();

    public static double RPM = 1900.0;

    private static boolean isShooting = false;

    public static boolean flywheelIdleMode = true;

    public static double flywheelIdleRPM = 1500.0;

    public static void init(HardwareMap hardwareMap) {
        flywheel.init(hardwareMap);
        gate.init(hardwareMap);
        feeder.init(hardwareMap);
        intake.init(hardwareMap);
    }

    public static void periodic() {
        if (flywheelIdleMode && !isShooting) {
            flywheel.setSetpointRPM(flywheelIdleRPM);
        }

        flywheel.periodic();
        gate.periodic();
        feeder.periodic();
        intake.periodic();
    }

    public static void read() {
        flywheel.read();
        gate.read();
        feeder.read();
        intake.read();
    }

    public static void write() {
        flywheel.write();
        gate.write();
        feeder.write();
        intake.write();
    }

    public static void reset() {
        flywheel.reset();
        gate.reset();
        feeder.reset();
        intake.reset();
        flywheelIdleMode = true;
        isShooting = false;
    }

    public static void setShootSystem(){
        isShooting = true;
        gate.open();
        flywheel.setSetpointRPM(RPM);
        if(flywheel.IsAtSetpoint()){
            if(gate.isOpen()){
                feeder.setFeederMotor(0.8);
                intake.setIntakeMotor(0.8);
            }
        }
    }

    public static void startIntake(){
        intake.setIntakeMotor(0.8);
        feeder.setFeederMotor(0.8);
    }

    public static void stopShooting(){
        gate.close();
        isShooting = false;
        feeder.setFeederMotor(0.0);
        intake.setIntakeMotor(0.0);
    }
}