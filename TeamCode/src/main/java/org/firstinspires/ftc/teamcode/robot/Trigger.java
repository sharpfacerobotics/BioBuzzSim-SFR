package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Configurable
public class Trigger {
    private DcMotorEx triggerMotor;
    private double lastVel = Double.NaN;
    private double ep = 0.001;

    public Trigger(DcMotorEx triggerMotor) {
        this.triggerMotor = triggerMotor;
    }

    // call every loop while the driver is holding the fire button
    // goodShooterConfig -> launcher velocity (or voltage) is in range
    // goodTurretConfig  -> turret is aimed
    public boolean fire(boolean goodShooterConfig, boolean goodTurretConfig) {
        boolean inGoodRange = goodShooterConfig && goodTurretConfig;

        if (inGoodRange) {
            setVel(2380);
        } else {
            stopFiring();
        }
        return inGoodRange;
    }
    public void reverse() {
        setVel(-2800);
    }

    public boolean triggerIsFiring() {
        return lastVel > 0.0;
    }

    public void stopFiring() {
        setVel(0);
    }

    public void setVel(double vel) {
        if (Math.abs(vel - lastVel) > ep || (vel == 0.0 && lastVel != 0.0) || Double.isNaN(lastVel)) {
            triggerMotor.setVelocity(vel);
            lastVel = vel;
        }
    }
}