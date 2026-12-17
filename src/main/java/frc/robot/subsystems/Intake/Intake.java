package frc.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
    private final Funnel2 funnel;
    private final Pivot pivot;

    public Intake() {
        System.out.println("[Init] Creating Intake");

        funnel = new Funnel2(new Funnel2IOSparkMax());
        pivot = new Pivot();
    }

    public Funnel2 getFunnel() {
        return funnel;
    }

    public Pivot getPivot() {
        return pivot;
    }
}
