
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class BrakesSubsystem {

    private final Servo brakeLeft;
    private final Servo brakeRight;

    public BrakesSubsystem(HardwareMap hardwareMap) {

        brakeLeft = hardwareMap.get(Servo.class, "brakeLeft");
        brakeRight = hardwareMap.get(Servo.class, "brakeRight");
    }

    // Initialize both brakes
    public void initialize() {
        release();
    }

    // Engage both brakes
    public void engage() {
        brakeLeft.setPosition(1.0);
        brakeRight.setPosition(1.0);
    }

    // Release both brakes
    public void release() {
        brakeLeft.setPosition(0.0);
        brakeRight.setPosition(0.0);
    }
    public void setPosition(double position) {
        brakeLeft.setPosition(position);
        brakeRight.setPosition(position);
    }
}
