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

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Driver-controlled OpMode for the goBILDA BIOBUZZ StarterBot (2 rear drive motors, no webcam).
 *
 * CONTROLS (gamepad1 = driver, gamepad2 = optional operator; mechanism buttons work on either)
 *   Left stick Y        Drive forward / back
 *   Right stick X       Turn
 *   Left bumper (hold)  Slow mode for lining up with the HIVE / FLOWER
 *
 *   Y                   Launcher on / off (pre-spin while driving to the HIVE)
 *   B                   Launcher off
 *   A                   Intake on / off (spins on its own, separate from the transition)
 *   Right bumper (hold) SHOOT: turns the launcher on if needed, runs the transition once it has spun up
 *   X (hold)            Intake + transition backwards to clear a jam
 *
 *   Dpad up / down      Launcher power +/- 0.01   (shots long -> down, short -> up)
 *   Dpad right / left   Launcher power +/- 0.05
 *                       Copy the final value into StarterBotHardware.LAUNCHER_DEFAULT_POWER (auto uses it too).
 */
@TeleOp(name = "StarterBot TeleOp", group = "StarterBot")
public class StarterBotTeleOp extends OpMode {

    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double STICK_DEADZONE = 0.05;

    private final StarterBotHardware robot = new StarterBotHardware();
    private final ElapsedTime launcherTimer = new ElapsedTime(); // time since the launcher was turned on
    private boolean launcherOn = false;
    private boolean intakeOn = false;

    private double big_boy_necter = 0.5;
    private double little_girl_pollen = 0.6;
    private double launcherPower = StarterBotHardware.LAUNCHER_DEFAULT_POWER;

    @Override
    public void init() {
        robot.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        String missing = robot.missing();
        telemetry.addData("Status", missing.isEmpty() ? "Ready" : "Running without some hardware");
        if (!missing.isEmpty()) telemetry.addData("MISSING (check config names)", missing);
        telemetry.addData("Battery", "%.1f V", robot.batteryVoltage());
    }

    @Override
    public void loop() {
        // ---------------- Launcher power tuning ----------------
        double step = StarterBotHardware.LAUNCHER_POWER_STEP;
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) launcherPower += step;
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) launcherPower -= step;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) launcherPower += 5 * step;
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) launcherPower -= 5 * step;

        if (gamepad1.a || gamepad2.a) launcherPower = big_boy_necter;
        if (gamepad1.b || gamepad2.b) launcherPower = little_girl_pollen;

        launcherPower = StarterBotHardware.clip(launcherPower, 0, StarterBotHardware.LAUNCHER_MAX_POWER);

        // ---------------- Drive ----------------
        double forward = deadzone(-gamepad1.left_stick_y); // stick forward is negative
        double turn = deadzone(gamepad1.right_stick_x);
        double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
        robot.drive(forward * scale, turn * scale);

        // ---------------- Launcher ----------------
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) setLauncher(!launcherOn);
        robot.setLauncherPower(launcherOn ? launcherPower : 0);

        boolean spunUp = launcherOn && launcherTimer.seconds() >= StarterBotHardware.LAUNCHER_SPINUP_SEC;

        // ---------------- Intake (independent of the transition) ----------------
        boolean intake_in = gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed;
        boolean intake_out = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed;
        double intakePower = intake_in ? -StarterBotHardware.INTAKE_POWER : (intake_out ? StarterBotHardware.INTAKE_POWER : 0);
        robot.setIntake(intakePower);

        // ---------------- Transition ----------------
        double transitionPower = 0;
        boolean trans_servo_girl_in = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean trans_servo_boy_out = gamepad1.left_bumper || gamepad2.left_bumper;
        if (trans_servo_girl_in) {
            transitionPower = -1;
        } else if (trans_servo_boy_out) {
            transitionPower = 1;
        }
        robot.setTransition(transitionPower);

        // ---------------- Telemetry ----------------
        String missing = robot.missing();
        if (!missing.isEmpty()) telemetry.addData("MISSING (check config names)", missing);
        telemetry.addData("Drive", gamepad1.left_bumper ? "SLOW" : "normal");
        telemetry.addData("Launcher", "%s  %s", launcherOn ? "ON" : "off", spunUp ? "READY" : "");
        telemetry.addData("Launcher power (dpad)", "%.3f", launcherPower);
        telemetry.addData("Launcher speed", "%.0f RPM (0 = no encoder, that's OK)", robot.launcherRpm());
        telemetry.addData("Battery", "%.1f V", robot.batteryVoltage());
        telemetry.addData("Intake (A)", "%s  %.2f", intakeOn ? "ON" : "off", intakePower);
        telemetry.addData("Transition", "%.2f", transitionPower);
    }

    @Override
    public void stop() {
        robot.stopAll();
    }

    private void setLauncher(boolean on) {
        if (on && !launcherOn) launcherTimer.reset();
        launcherOn = on;
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
    }
}
