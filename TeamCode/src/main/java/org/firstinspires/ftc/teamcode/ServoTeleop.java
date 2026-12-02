
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BrakesSubsystem;

@TeleOp(name = "Brake Test")
public class ServoTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {

        // Create subsystem
        BrakesSubsystem brakes =
                new BrakesSubsystem(hardwareMap);

        // Initialize brakes
        brakes.initialize();

        boolean brakeEngaged = false;
        boolean lastButtonState = false;

        telemetry.addLine("Brake System Ready");
        telemetry.addLine("Press A to toggle brakes");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            boolean buttonPressed = gamepad1.a;

            // Detect new button press
            if (buttonPressed && !lastButtonState) {

                brakeEngaged = !brakeEngaged;

                if (brakeEngaged) {
                    brakes.engage();
                } else {
                    brakes.release();
                }
            }

            lastButtonState = buttonPressed;

            telemetry.addData(
                    "Brake Status",
                    brakeEngaged ? "ENGAGED" : "RELEASED"
            );

            telemetry.update();
        }
    }
}
