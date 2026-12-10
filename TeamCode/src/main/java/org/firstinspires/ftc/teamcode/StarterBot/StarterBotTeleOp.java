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
    private boolean diddy_blood = false; // set to true to have gamepad 2 and gamepad 1 have the same controls. set to false to have gamepad 2 have debug controls
    private double launcherPower = StarterBotHardware.LAUNCHER_DEFAULT_POWER;
    double scale = 1;
    boolean launcher_reverse = false;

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
        // ---------------- DEBUG ----------------
        if (!diddy_blood && gamepad2.dpadDownWasPressed()) scale -= 0.2;
        if (!diddy_blood && gamepad2.dpadUpWasPressed()) scale += 0.2;

        // ---------------- Launcher power tuning ----------------
        double step = StarterBotHardware.LAUNCHER_POWER_STEP;
        if (gamepad1.dpadUpWasPressed() || (diddy_blood ? gamepad2.dpadUpWasPressed():false)) launcherPower += step;
        if (gamepad1.dpadDownWasPressed() || (diddy_blood ? gamepad2.dpadDownWasPressed():false)) launcherPower -= step;
        if (gamepad1.dpadRightWasPressed() || (diddy_blood ? gamepad2.dpadRightWasPressed():false)) launcherPower += 5 * step;
        if (gamepad1.dpadLeftWasPressed() || (diddy_blood ? gamepad2.dpadLeftWasPressed():false)) launcherPower -= 5 * step;

        if (gamepad1.a || (diddy_blood ? gamepad2.a:false)) launcherPower = big_boy_necter;
        if (gamepad1.b || (diddy_blood ? gamepad2.b:false)) launcherPower = little_girl_pollen;

        launcherPower = StarterBotHardware.clip(launcherPower, 0, StarterBotHardware.LAUNCHER_MAX_POWER);

        // ---------------- Drive ----------------
        double forward = deadzone(-gamepad1.left_stick_y); // stick forward is negative
        double turn = deadzone(gamepad1.right_stick_x);
        robot.drive(forward * scale, turn * scale);

        // ---------------- Launcher ----------------
        if (gamepad1.yWasPressed() || (diddy_blood ? gamepad2.yWasPressed():false)) setLauncher(!launcherOn);
        launcher_reverse = gamepad1.xWasPressed() || (diddy_blood ? gamepad2.xWasPressed() : false);
        robot.setLauncherPower(launcherOn ? (launcher_reverse ? -launcherPower : launcherPower) : 0);

        boolean spunUp = launcherOn && launcherTimer.seconds() >= StarterBotHardware.LAUNCHER_SPINUP_SEC;

        // ---------------- Intake (independent of the transition) ----------------
        boolean intake_in = gamepad1.right_trigger_pressed || (diddy_blood ? gamepad2.right_trigger_pressed:false);
        boolean intake_out = gamepad1.left_trigger_pressed || (diddy_blood ? gamepad2.left_trigger_pressed:false);
        double intakePower = intake_in ? -StarterBotHardware.INTAKE_POWER : (intake_out ? StarterBotHardware.INTAKE_POWER : 0);
        robot.setIntake(intakePower);

        // ---------------- Transition ----------------
        double transitionPower = 0;
        boolean trans_servo_girl_in = gamepad1.right_bumper || (diddy_blood ? gamepad2.right_bumper:false);
        boolean trans_servo_boy_out = gamepad1.left_bumper || (diddy_blood ? gamepad2.left_bumper:false);
        if (trans_servo_girl_in) {
            transitionPower = -1;
        } else if (trans_servo_boy_out) {
            transitionPower = 1;
        }
        robot.setTransition(transitionPower);

        // ---------------- Telemetry ----------------
        String missing = robot.missing();
        if (!missing.isEmpty()) telemetry.addData("MISSING (check config names)", missing);
        telemetry.addData("Debug", diddy_blood ? "Off" : "On");
        telemetry.addData("Scale", scale);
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
