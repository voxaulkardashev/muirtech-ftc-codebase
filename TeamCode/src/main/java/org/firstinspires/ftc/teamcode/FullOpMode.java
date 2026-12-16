package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.subsystems.MecanicTest;

@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends LinearOpMode {

    // ==================== TUNING CONSTANTS ====================
    private static final double NORMAL_SPEED = 1.0;
    private static final double SLOW_SPEED   = 0.35;
    private static final double TURN_SCALE   = 0.8;
    private static final double DEADZONE     = 0.05;

    // ==================== SUBSYSTEMS & STATE ====================
    private MecanumDrive drive;
    private MecanicTest wheelTest;
    private Odometry odometry = null;
    private Vision vision = null;

    private String odometryProblem = "disabled in code";
    private String visionProblem   = "disabled in code";

    private boolean fieldCentricWanted = true;
    private boolean odometryWasWorking = false;
    private double forwardHeadingOffset = 0;

    @Override
    public void runOpMode() {
        initHardware();

        // Wait for START while displaying sensor health on the Driver Station
        while (opModeInInit()) {
            boolean odoOk = updateOdometry();
            boolean visionOk = updateVision(odoOk ? odometry.getHeading() : 0);

            telemetry.addData("Status", "Initialized. Keep robot STILL until START.");
            telemetry.addData("Drive", "OK");
            telemetry.addData("Odometry", formatStatus(odoOk, odometry != null, odometryProblem, "Ready"));
            telemetry.addData("Vision", formatStatus(visionOk, vision != null, visionProblem, "Ready"));
            wheelTest.addTelemetry(telemetry);
            telemetry.addLine("\nPoint robot AWAY from driver before pressing START.");
            telemetry.update();
        }

        // Lock in starting direction as "forward" when match starts
        if (updateOdometry()) {
            forwardHeadingOffset = odometry.getHeadingRadians();
            odometryWasWorking = true;
        }

        // ==================== MAIN MATCH LOOP ====================
        while (opModeIsActive()) {
            boolean odoOk = updateOdometry();
            boolean visionOk = updateVision(odoOk ? odometry.getHeading() : 0);

            checkOdometryDropout(odoOk);
            handleDriverButtons(odoOk);
            handleDriving(odoOk);
            handleMechanisms();
            updateTelemetry(odoOk, visionOk);
        }

        // Clean shutdown
        wheelTest.stop();
        drive.stop();
        if (vision != null) {
            try { vision.stop(); } catch (Exception ignored) { }
        }
    }

    // ==================== LOOP HELPER METHODS ====================

    private void initHardware() {
        // Required: crashes immediately if drive motors are misconfigured
        drive = new MecanumDrive(hardwareMap);
        wheelTest = new MecanicTest(drive);

        // Optional: uncomment these blocks once Pinpoint & Limelight are mounted
        /*
        try {
            odometry = new Odometry(hardwareMap);
        } catch (Exception e) {
            odometryProblem = "not in robot config";
        }

        try {
            vision = new Vision(hardwareMap);
            vision.start();
        } catch (Exception e) {
            visionProblem = "not in robot config";
        }
        */
    }

    private void checkOdometryDropout(boolean odoOk) {
        if (odometryWasWorking && !odoOk) {
            gamepad1.rumbleBlips(3); // Alert driver of sensor disconnect
        }
        odometryWasWorking = odoOk;
    }

    private void handleDriverButtons(boolean odoOk) {
        // Y: Toggle Field-Centric vs Robot-Centric
        if (gamepad1.yWasPressed()) {
            fieldCentricWanted = !fieldCentricWanted;
        }

        // Back: Reset "forward" direction to current robot heading
        if (gamepad1.backWasPressed() && odoOk) {
            forwardHeadingOffset = odometry.getHeadingRadians();
            gamepad1.rumble(200);
        }

        // X: Start or cancel the 2-second wheel spin test
        if (gamepad1.dpad_upWasPressed()) {
            if (wheelTest.isRunning()) {
                wheelTest.stop();
            } else {
                wheelTest.start();
            }
        }
    }

    private void handleDriving(boolean odoOk) {
        double speed = gamepad1.right_bumper ? SLOW_SPEED : NORMAL_SPEED;

        double forward = -applyDeadzone(gamepad1.left_stick_y) * speed;
        double strafe  =  applyDeadzone(gamepad1.left_stick_x) * speed;
        double turn    =  applyDeadzone(gamepad1.right_stick_x) * TURN_SCALE * speed;

        // If the wheel test is running, let it control the motors unless the driver touches a stick
        if (wheelTest.isRunning()) {
            if (forward != 0 || strafe != 0 || turn != 0) {
                wheelTest.stop(); // Safety override: driver took back control
            } else {
                wheelTest.update();
                return;
            }
        }

        if (fieldCentricWanted && odoOk) {
            double heading = odometry.getHeadingRadians() - forwardHeadingOffset;
            drive.driveFieldCentric(forward, strafe, turn, heading);
        } else {
            drive.drive(forward, strafe, turn);
        }
    }

    private void handleMechanisms() {
        // TODO: Add Gamepad 2 controls for intake, lift, or claw here
    }

    private void updateTelemetry(boolean odoOk, boolean visionOk) {
        String driveMode = (fieldCentricWanted && odoOk) ? "FIELD-centric" : "ROBOT-centric";
        if (fieldCentricWanted && !odoOk) {
            driveMode += " (Odo fallback)";
        }

        telemetry.addData("Drive Mode", driveMode);
        telemetry.addData("Speed", gamepad1.right_bumper ? "SLOW (35%)" : "NORMAL (100%)");
        telemetry.addData("Odometry", formatStatus(odoOk, odometry != null, odometryProblem, "OK"));
        telemetry.addData("Vision", formatStatus(visionOk, vision != null, visionProblem, "OK"));

        wheelTest.addTelemetry(telemetry);
        drive.addTelemetry(telemetry);
        if (odoOk) {
            odometry.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    // ==================== SENSOR & MATH UTILITIES ====================

    private boolean updateOdometry() {
        if (odometry == null) return false;
        try {
            odometry.update();
            if (odometry.isReady()) {
                odometryProblem = "";
                return true;
            }
            odometryProblem = odometry.getStatus().toString();
        } catch (Exception e) {
            odometryProblem = "read error";
        }
        return false;
    }

    private boolean updateVision(double headingDegrees) {
        if (vision == null) return false;
        try {
            if (!vision.isConnected()) {
                visionProblem = "not connected";
                return false;
            }
            vision.update(headingDegrees);
            visionProblem = "";
            return true;
        } catch (Exception e) {
            visionProblem = "read error";
        }
        return false;
    }

    private static String formatStatus(boolean ok, boolean present, String problem, String okText) {
        if (ok) return okText;
        return (present ? "PROBLEM (" : "MISSING (") + problem + ")";
    }

    private static double applyDeadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }
}
