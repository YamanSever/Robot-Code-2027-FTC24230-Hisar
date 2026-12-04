package org.firstinspires.ftc.teamcode.red.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.Constants;

@TeleOp(name = "redTeleop")
public class redTeleop extends OpMode {
    private TelemetryManager panels;
    private Follower follower;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(0); // kırmızı

        // BURAYA OTONOMDAN GELECEK POSE GİRİLECEK
        follower.setPose(new Pose(0, 0, 0));

        Superstructure.reset();
    }

    @Override
    public void loop() {
        Superstructure.read();

        if(gamepad1.right_bumper){
            Superstructure.setShootSystem();
        }else if(gamepad1.left_bumper){
            Superstructure.startIntake();
        }else {
            Superstructure.stopSystem();
        }

        double turn = Superstructure.aiming ? Superstructure.aimTurn : -gamepad1.right_stick_x;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turn,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        Superstructure.updateLight();
        Superstructure.periodic();
        Superstructure.write();

        panels.update(telemetry);
    }

    @Override
    public void stop() {
        Superstructure.vision.stop();
    }
}