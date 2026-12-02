package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;

import org.firstinspires.ftc.teamcode.subsystems.BrakesSubsystem;

@TeleOp(name = "Brake Test")
public class ServoTeleop extends CommandOpMode {

    private BrakesSubsystem brakes;


    @Override
    public void initialize() {

        brakes = new BrakesSubsystem(hardwareMap);

        telemetry.addLine("Ready");
        telemetry.addLine("Right +0.1");
        telemetry.addLine("Left = -0.1");
        telemetry.update();
    }

    @Override
    public void run() {

        super.run();

        boolean right = gamepad1.dpad_right;
        boolean left = gamepad1.dpad_left;

        if (right) {
            brakes.adjustPosition(0.1);
        }

        if (left ) {
            brakes.adjustPosition(-0.1);
        }


        telemetry.addData("Servo Position", "%.1f", brakes.getPosition());
        telemetry.update();

        idle();
    }
}