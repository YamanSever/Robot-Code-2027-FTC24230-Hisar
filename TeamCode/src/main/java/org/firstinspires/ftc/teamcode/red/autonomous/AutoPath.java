package org.firstinspires.ftc.teamcode.red.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.Constants;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPath              = poseFactory.of(56, 7, 90);
    private final Pose shootPose              = poseFactory.of(56, 10, 90);
    private final Pose flowerFrontPoseStart   = poseFactory.of(56, 10, 90);
    private final Pose flowerFrontPose        = poseFactory.of(23, 46.5, 180);
    private final Pose flowerPoseStart        = poseFactory.of(23, 46.5, 180);
    private final Pose flowerPose             = poseFactory.of(13, 46.5, 180);
    private final Pose backPoseStart          = poseFactory.of(13, 46.5, 180);
    private final Pose backPose               = poseFactory.of(23, 46.5, 180);
    private final Pose shoot2PoseStart        = poseFactory.of(23, 46.5, 180);
    private final Pose shoot2Pose             = poseFactory.of(33, 119, 300);
    private final Pose flowerFront2PoseStart  = poseFactory.of(33, 119, 300);
    private final Pose flowerFront2Pose       = poseFactory.of(47, 119, 90);
    private final Pose flower2Pose            = poseFactory.of(47, 130, 90);
    private final Pose back2PoseStart         = poseFactory.of(47, 130, 90);
    private final Pose back2Pose              = poseFactory.of(47, 119.1869, 90);
    private final Pose shoot3PoseStart        = poseFactory.of(47, 119.1869, 90);
    private final Pose shoot3Pose             = poseFactory.of(58, 125, 270);
    private final Pose parkPoseStart          = poseFactory.of(58, 125, 270);
    private final Pose parkPose               = poseFactory.of(15, 95, 270);

    // ---- Ayarlar ----
    private static final double SHOOT_TIME_SEC    = 3.0;  // feeder başladıktan sonra atış süresi
    private static final double SHOOT_TIMEOUT_SEC = 6.0;  // hedef bulunamazsa atışı bırak
    private static final double DRIVE_TIMEOUT_SEC = 5.0;  // robot bir yere takılırsa sonraki adıma geç
    private static final double ARRIVE_TOL_IN     = 0.5;  // hedefe varış toleransı (inç)

    // ---- Adım tanımı ----
    private enum StepType { DRIVE, SHOOT }
    private enum Mech { OFF, INTAKE }

    private static class Step {
        final String name;
        final StepType type;
        final Path path;
        final Mech mech;

        Step(String name, StepType type, Path path, Mech mech) {
            this.name = name; this.type = type; this.path = path; this.mech = mech;
        }
        static Step drive(String name, Path path, Mech mech) { return new Step(name, StepType.DRIVE, path, mech); }
        static Step shoot(String name) { return new Step(name, StepType.SHOOT, null, Mech.OFF); }
    }

    private final List<Step> steps = new ArrayList<>();
    private int stepIndex = 0;
    private final ElapsedTime stepTimer = new ElapsedTime();

    private boolean feedStarted = false;
    private final ElapsedTime feedTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPath);
        follower.update();

        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(0); // kırmızı
        Superstructure.reset();
        Superstructure.manualMode = false;

        buildSteps();

        waitForStart();

        stepIndex = 0;
        startStep();

        while (opModeIsActive()) {
            Superstructure.read();

            if (stepIndex < steps.size()) {
                Step step = steps.get(stepIndex);
                if (step.type == StepType.DRIVE) {
                    runDrive(step);
                } else {
                    runShoot();
                }
            } else {
                // Otonom bitti
                Superstructure.stopSystem();
                Superstructure.intake.armUp();
            }

            follower.update();
            Scheduler.execute();

            Superstructure.updateLight();
            Superstructure.periodic();
            Superstructure.write();

            telemetry.addData("step", stepIndex < steps.size()
                    ? (stepIndex + 1) + "/" + steps.size() + " " + steps.get(stepIndex).name
                    : "DONE");
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("tv", Superstructure.vision.tv);
            telemetry.addData("tx", Superstructure.vision.tx);
            telemetry.addData("locked", Superstructure.isLocked());
            telemetry.addData("RPM", Superstructure.flywheel.getShooterRPM());
            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
            }
            telemetry.update();
        }

        Superstructure.vision.stop();
    }

    // ---- Adım listesi ----
    private void buildSteps() {
        steps.add(Step.drive("shootPose",        shootPose(),        Mech.OFF));
        steps.add(Step.shoot("shoot 1"));

        steps.add(Step.drive("flowerFrontPose",  flowerFrontPose(),  Mech.OFF));
        steps.add(Step.drive("flowerPose",       flowerPose(),       Mech.INTAKE));
        steps.add(Step.drive("backPose",         backPose(),         Mech.INTAKE));
        steps.add(Step.drive("shoot2Pose",       shoot2Pose(),       Mech.OFF));
        steps.add(Step.shoot("shoot 2"));

        steps.add(Step.drive("flowerFront2Pose", flowerFront2Pose(), Mech.OFF));
        steps.add(Step.drive("flower2Pose",      flower2Pose(),      Mech.INTAKE));
        steps.add(Step.drive("back2Pose",        back2Pose(),        Mech.INTAKE));
        steps.add(Step.drive("shoot3Pose",       shoot3Pose(),       Mech.OFF));
        steps.add(Step.shoot("shoot 3"));

        steps.add(Step.drive("parkPose",         parkPose(),         Mech.OFF));
    }

    // ---- Adım geçişleri ----
    private void startStep() {
        stepTimer.reset();
        feedStarted = false;
        Scheduler.reset();   // önceki komutu bitir
        if (stepIndex < steps.size()) {
            Step step = steps.get(stepIndex);
            if (step.type == StepType.DRIVE) {
                schedule(follow(follower, step.path));
            }
        }
    }

    private void nextStep() {
        stepIndex++;
        startStep();
    }

    private void applyMech(Mech mech) {
        if (mech == Mech.INTAKE) {
            Superstructure.intake.armDown();
            Superstructure.startIntake();
        } else {
            Superstructure.stopSystem();
            Superstructure.intake.armUp();
        }
    }

    private void runDrive(Step step) {
        applyMech(step.mech);

        boolean arrived = stepTimer.seconds() > 0.2
                && follower.distanceToEndpoint() < ARRIVE_TOL_IN;
        boolean timedOut = stepTimer.seconds() > DRIVE_TIMEOUT_SEC;

        if (arrived || timedOut) {
            nextStep();
        }
    }

    private void runShoot() {
        Superstructure.intake.armUp();
        Superstructure.setShootSystem();   // RPM haritası + kilit kontrolü

        // Şasiyi sadece döndür
        double turn = Superstructure.aiming ? Superstructure.aimTurn : 0.0;
        DrivePowers powers = ManualDrive.fieldCentric(0.0, 0.0, turn, follower.pose().heading());
        ManualDrive.driveOrHold(follower, powers);

        boolean feeding = Superstructure.isLocked()
                && Superstructure.flywheel.IsAtSetpoint()
                && Superstructure.gate.isOpen();
        if (feeding && !feedStarted) {
            feedStarted = true;
            feedTimer.reset();
        }

        boolean shotDone = feedStarted && feedTimer.seconds() > SHOOT_TIME_SEC;
        boolean timedOut = stepTimer.seconds() > SHOOT_TIMEOUT_SEC;

        if (shotDone || timedOut) {
            Superstructure.stopSystem();
            nextStep();
        }
    }

    // ---- Yollar ----
    public Path shootPose() {
        return Paths.line(startPath, shootPose).linear(startPath, shootPose);
    }

    public Path flowerFrontPose() {
        return Paths.line(flowerFrontPoseStart, flowerFrontPose).linear(flowerFrontPoseStart, flowerFrontPose);
    }

    public Path flowerPose() {
        return Paths.line(flowerPoseStart, flowerPose).linear(flowerPoseStart, flowerPose);
    }

    public Path backPose() {
        return Paths.line(backPoseStart, backPose).linear(backPoseStart, backPose);
    }

    public Path shoot2Pose() {
        return Paths.line(shoot2PoseStart, shoot2Pose).linear(shoot2PoseStart, shoot2Pose);
    }

    public Path flowerFront2Pose() {
        return Paths.line(flowerFront2PoseStart, flowerFront2Pose).linear(flowerFront2PoseStart, flowerFront2Pose);
    }

    public Path flower2Pose() {
        return Paths.line(flowerFront2Pose, flower2Pose).tangent();
    }

    public Path back2Pose() {
        return Paths.line(back2PoseStart, back2Pose).linear(back2PoseStart, back2Pose);
    }

    public Path shoot3Pose() {
        return Paths.line(shoot3PoseStart, shoot3Pose).linear(shoot3PoseStart, shoot3Pose);
    }

    public Path parkPose() {
        return Paths.line(parkPoseStart, parkPose).linear(parkPoseStart, parkPose);
    }
}