package frc.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class Funnel2 extends SubsystemBase {

    private final Funnel2IO io;

    public Funnel2(Funnel2IO io) {
        this.io = io;
    }

    public void setFunnelVoltage() {
        io.setFunnelVoltage(IntakeConstants.kFunnelVoltage);
    }

    public void stop() {
        io.stop();
    }

    public void start() {
        io.setFunnelVoltage(IntakeConstants.kFunnelVoltage);
    }
}
