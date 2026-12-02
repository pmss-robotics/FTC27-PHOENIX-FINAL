package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.seattlesolvers.solverslib.command.SubsystemBase;

public class BrakesSubsystem extends SubsystemBase {

    private final Servo brakeLeft;
    private final Servo brakeRight;

    private double position = 0.0;

    public BrakesSubsystem(HardwareMap hardwareMap) {
        brakeLeft = hardwareMap.get(Servo.class, "brakeLeft");
        brakeRight = hardwareMap.get(Servo.class, "brakeRight");

        setPosition(position);
    }

    public void adjustPosition(double amount) {
        position += amount;
        position = Math.max(0.0, Math.min(1.0, position));

        setPosition(position);
    }

    public void setPosition(double position) {
        this.position = Math.max(0.0, Math.min(1.0, position));

        brakeLeft.setPosition(this.position);
        brakeRight.setPosition(this.position);
    }

    public double getPosition() {
        return position;
    }
}