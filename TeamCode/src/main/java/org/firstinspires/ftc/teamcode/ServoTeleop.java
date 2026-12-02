
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BrakesSubsystem;

@TeleOp(name = "Brake Test")
public class ServoTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {

        BrakesSubsystem brakes = new BrakesSubsystem(hardwareMap);

        double position = 0.0;

        brakes.setPosition(position);

        boolean lastRight = false;
        boolean lastLeft = false;


        waitForStart();

        while (opModeIsActive()) {

            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;

            if (right && !lastRight) {
                position += 0.1;
            }

            if (left && !lastLeft) {
                position -= 0.1;
            }

            // Keep servo position between 0 and 1
            position = Math.max(0.0, Math.min(1.0, position));

            brakes.setPosition(position);

            lastRight = right;
            lastLeft = left;

            telemetry.addData("Servo Position", "%.1f", position);
            telemetry.update();
        }
    }
}
