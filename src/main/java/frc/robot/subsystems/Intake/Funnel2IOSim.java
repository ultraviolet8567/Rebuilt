package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;

public class  Funnel2IOSim implements Funnel2IO {

    @Override
	public void start() {

	}

	@Override
	public void setFunnelVoltage(double volts) {

    }
		
	@Override
	public void stop() {
		setFunnelVoltage(0.0);
	}
}
    

