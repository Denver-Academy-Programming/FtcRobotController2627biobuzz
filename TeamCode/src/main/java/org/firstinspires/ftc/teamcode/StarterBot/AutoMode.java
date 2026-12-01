/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.StarterBot;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Simple autonomous for the goBILDA BIOBUZZ StarterBot (2 rear drive motors, no webcam).
 *
 *   1. (optional) wait a start delay so we don't run into our alliance partner
 *   2. (optional) shoot the preload straight ahead at LAUNCHER_DEFAULT_POWER -> set the robot up aimed at the HIVE
 *   3. drive off the starting line to score AUTO LEAVE
 *
 * Leaving is a timed drive: it drives at LEAVE_POWER for the drive time picked during INIT.
 *
 * Options can be changed on gamepad1 OR gamepad2 during INIT, before pressing START (shown on telemetry).
 * If the buttons don't respond, the gamepad isn't bound: press START + A on it.
 *   Dpad up/down     start delay +/- 1 second
 *   Dpad left/right  leave direction (forward / backward)
 *   Bumpers L/R      drive time -/+ 0.25 second
 *   Y                shoot preload on/off (drive-only auto if the shooter is broken)
 */
@Autonomous(name = "StarterBot Auto", group = "StarterBot")
public class AutoMode extends LinearOpMode {

    // Tune these on the practice field.
    private static final double SHOOT_TIME_SEC = 4.0;      // how long to feed (enough to empty the hopper)
    private static final double LEAVE_POWER = 0.4;
    private static final double DRIVE_TIME_DEFAULT_SEC = 1.0; // starting value, change it on the gamepad in INIT
    private static final double DRIVE_TIME_STEP_SEC = 0.25;
    private static final double DRIVE_TIME_MAX_SEC = 10.0;

    private final StarterBotHardware robot = new StarterBotHardware();
    private final ElapsedTime timer = new ElapsedTime();

    private int startDelaySec = 0;
    private boolean leaveForward = false; // backward = away from the HIVE we just shot into
    private boolean shoot = true;
    private double driveTimeSec = DRIVE_TIME_DEFAULT_SEC;

    // What actually happened, shown at the end so the drive team can see why auto did what it did.
    private String shootResult = "skipped";
    private String leaveResult = "not run";

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);

        // Let the drive team pick options while waiting for START.
        while (opModeInInit()) {
            if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) startDelaySec = Math.min(startDelaySec + 1, 15);
            if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) startDelaySec = Math.max(startDelaySec - 1, 0);
            if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()
                    || gamepad2.dpadLeftWasPressed() || gamepad2.dpadRightWasPressed()) leaveForward = !leaveForward;
            if (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed())
                driveTimeSec = Math.min(driveTimeSec + DRIVE_TIME_STEP_SEC, DRIVE_TIME_MAX_SEC);
            if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed())
                driveTimeSec = Math.max(driveTimeSec - DRIVE_TIME_STEP_SEC, 0);
            if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) shoot = !shoot;

            String missing = robot.missing();
            if (!missing.isEmpty()) telemetry.addData("MISSING (check config names)", missing);
            telemetry.addLine("Ready. Change options with the gamepad BEFORE pressing START");
            telemetry.addLine("(no response? press START + A on the gamepad to bind it)");
            telemetry.addData("Start delay (dpad up/down)", "%d s", startDelaySec);
            telemetry.addData("Drive time (bumpers L/R)", "%.2f s", driveTimeSec);
            telemetry.addData("Leave direction (dpad L/R)", leaveForward ? "FORWARD" : "BACKWARD");
            telemetry.addData("Shoot preload (Y)", shoot ? "YES  power %.3f" : "NO",
                    StarterBotHardware.LAUNCHER_DEFAULT_POWER);
            telemetry.addData("Battery", "%.1f V", robot.batteryVoltage());
            telemetry.update();
        }
        if (isStopRequested()) return;

        waitSeconds(startDelaySec, "Start delay");
        if (shoot) shootPreload();
        leave();

        robot.stopAll();

        // Keep the summary on screen until the period ends instead of jumping straight back to INIT.
        while (opModeIsActive()) {
            telemetry.addData("Auto", "Done - press STOP");
            telemetry.addData("Shoot", shootResult);
            telemetry.addData("Leave", leaveResult);
            telemetry.update();
            sleep(50);
        }
    }

    private void shootPreload() {
        robot.setLauncherPower(StarterBotHardware.LAUNCHER_DEFAULT_POWER);
        waitSeconds(StarterBotHardware.LAUNCHER_SPINUP_SEC, "Spinning up");

        double peakRpm = 0;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_TIME_SEC) {
            peakRpm = Math.max(peakRpm, robot.launcherRpm());
            robot.setLauncherPower(StarterBotHardware.LAUNCHER_DEFAULT_POWER); // re-apply voltage compensation
            robot.setFeeder(1);
            robot.setIntake(StarterBotHardware.INTAKE_SHOOT_BOOST);
            telemetry.addData("Auto", "Shooting %.1f  (%.0f RPM)", SHOOT_TIME_SEC - timer.seconds(), robot.launcherRpm());
            telemetry.update();
        }

        robot.setFeeder(0);
        robot.setIntake(0);
        robot.setLauncherPower(0);
        shootResult = String.format("fed %.1f s at power %.3f, peak %.0f RPM (0 = no encoder)",
                Math.min(timer.seconds(), SHOOT_TIME_SEC), StarterBotHardware.LAUNCHER_DEFAULT_POWER, peakRpm);
    }

    private void leave() {
        double power = leaveForward ? LEAVE_POWER : -LEAVE_POWER;

        robot.resetDriveEncoders();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < driveTimeSec) {
            robot.drive(power, 0);
            telemetry.addData("Auto", "Leaving: %.1f / %.2f s", timer.seconds(), driveTimeSec);
            telemetry.update();
        }
        robot.drive(0, 0);
        leaveResult = String.format("%s for %.2f s at power %.2f (encoders read %.1f in, 0 = unplugged)",
                leaveForward ? "forward" : "backward", Math.min(timer.seconds(), driveTimeSec), LEAVE_POWER,
                robot.averageDriveInches());
    }

    private void waitSeconds(double seconds, String label) {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Auto", "%s: %.1f", label, seconds - timer.seconds());
            telemetry.update();
        }
    }
}
