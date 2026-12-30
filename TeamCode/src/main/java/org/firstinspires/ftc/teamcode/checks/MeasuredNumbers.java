package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Measured;

/**
 * Shows every number the test programs measured, ready to type into Settings.java.
 * Hold X and Y together for two seconds to throw them all away and go back to Settings.java.
 */
@TeleOp(name = "9 Measured Numbers", group = "2 Tests")
public class MeasuredNumbers extends OpMode {
    private double heldSince = Double.NaN;

    @Override
    public void init() {
        Measured.load();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press PLAY to see the numbers. You can forget them there too.");
    }

    @Override
    public void loop() {
        if (gamepad1.x && gamepad1.y) {
            if (Double.isNaN(heldSince)) heldSince = getRuntime();
            if (getRuntime() - heldSince > 2) Measured.forgetAll();
        } else {
            heldSince = Double.NaN;
        }
        telemetry.addLine(Measured.count() == 0 ? "No measured numbers. Everything comes from Settings.java."
                : "Hold X and Y for 2 seconds to forget all of these:");
        if (Measured.count() > 0) telemetry.addLine("(That erases Turret Tune too, and then the robot has to be switched off and on. Only one number wrong? Just do that check again.)");
        for (String line : Measured.list()) telemetry.addLine(line);
        if (Measured.count() > 0) telemetry.addLine("To keep them, type them into Settings.java. The Aim ones go in aim/AimSettings.java.");
        if (!Measured.getProblem().isEmpty()) telemetry.addLine("! " + Measured.getProblem());
    }
}
