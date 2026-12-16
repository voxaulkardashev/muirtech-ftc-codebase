package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class MecanicTest {

    private static final double SPIN_POWER   = 0.3;  // 30% power, gentle
    private static final double SPIN_SECONDS = 2.0;

    private final MecanumDrive drive;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean running = false;
    private boolean finished = false;

    public MecanicTest(MecanumDrive drive) {
        this.drive = drive;
    }

    /** Call once when you want the 2-second wheel spin test to begin. */
    public void start() {
        timer.reset();
        running = true;
        finished = false;
        drive.drive(SPIN_POWER, 0, 0);
    }

    /** Call repeatedly inside your OpMode's while(opModeIsActive()) loop. */
    public void update() {
        if (!running) return;

        if (timer.seconds() < SPIN_SECONDS) {
            drive.drive(SPIN_POWER, 0, 0);
        } else {
            stop();
            finished = true;
        }
    }

    /** Immediately halts the test. */
    public void stop() {
        drive.stop();
        running = false;
    }

    public boolean isRunning()  { return running; }
    public boolean isFinished() { return finished; }

    public void addTelemetry(Telemetry telemetry) {
        if (running) {
            telemetry.addData("Wheel Test", "Spinning (%.1f / %.1f s)", timer.seconds(), SPIN_SECONDS);
        } else if (finished) {
            telemetry.addData("Wheel Test", "Complete - wheels stopped");
        } else {
            telemetry.addData("Wheel Test", "Ready");
        }
    }
}
