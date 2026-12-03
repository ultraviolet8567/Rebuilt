 import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CAN;
import frc.robot.Constants.IntakeConstants;



public class Funnel2 {
    private final TalonFX funnel;
    private final TalonFXConfiguration funnelConfig;
    public Funnel2() {
       funnel = new TalonFX(CAN.kFunnelPort);
       funnelConfig = new TalonFXConfiguration();
funnelMotor = new TalonFX(CAN.kFunnelPort);
        funnelMotorConfig = new TalonFXConfiguration();
        funnelMotorConfig.withCurrentLimits(
                new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(Amps.of(40))
                        .withStatorCurrentLimitEnable(true));
        funnelMotorConfig.withMotorOutput(
                new MotorOutputConfigs()
                        .withInverted(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake));

        funnelMotor.getConfigurator().apply(funnelMotorConfig);
    }

    public void setFunnelVoltage(double voltage) {
        voltage = mathUtil.clamp(voltage, -IntakeConstants.kFunnelVoltage, IntakeConstants.kFunnelVoltage)
        voltage *= IntakeConstants.kFunnelInverted ? 1 : -1;
        setFunnelVoltage(voltage);
    }


public void stop() {
    setFunnelVoltage(0);
}
public void start() { 
    setFunnelVoltage(IntakeConstants.kFunnelVoltage);
}

}
