package frc.robot.subsystems.shooter;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.controls.Follower;
// import frc.robot.util.AlertUtils;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.LinearSystemId;

public class Shooter extends SubsystemBase {
    private static final String CanBusName = "CANivore";
    private static final int LeaderID = 39;
    private static final int FollowerID = 48;

    private static final AngularVelocity ToleranceRPM = RotationsPerSecond.of(100);
    private static final AngularVelocity DropThreshold = RotationsPerSecond.of(200);

    private final TalonFX m_leader = new TalonFX(LeaderID, CanBusName);
    private final TalonFX m_follower = new TalonFX(FollowerID, CanBusName);
    private final DigitalInput m_beamBreak = new DigitalInput(0);

    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withSlot(0);

    private boolean m_isRunning = false;
    private AngularVelocity targetRPM = RotationsPerSecond.of(3000);

    private boolean m_wasAtSpeed = false;
    private boolean m_recovering = false;
    private double m_dropStartTime = 0;
    private double m_recoveryTimeSec = 0;

    private final TalonFXSimState m_leaderSim = m_leader.getSimState ();
    private final FlywheelSim m_flywheelSim = new FlywheelSim(
        LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(2), 0.004, 1),
        DCMotor.getKrakenX60(2));

    public Shooter() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.Slot0.kV = 0.12;
        config.Slot0.kP = 0.1;

        m_leader.getConfigurator().apply(config);
        m_follower.getConfigurator().apply(config);
        m_follower.setControl(new Follower(LeaderID, MotorAlignmentValue.Opposed));

        SmartDashboard.putNumber("Shooter/TargetRPM", targetRPM.in(RPM));
    }
    public void start() {
        m_isRunning= true;
        m_wasAtSpeed = false;
        m_recovering = false;
    }
    public void toggle() {
        if(m_isRunning) {
            stop();
        } else {
            start();
        }
    }

    public void stop() {
        m_isRunning = false;
        m_wasAtSpeed = false;
        m_recovering = false;
        m_leader.stopMotor();
    }

    public AngularVelocity getVelocityRPM() {
        return RotationsPerSecond.of(m_leader.getVelocity().getValueAsDouble()*60);
    }

    public boolean isBeamBreakBroken() {
        return !m_beamBreak.get();
    }

    @Override
    public void periodic() {
        targetRPM = RotationsPerSecond.of(SmartDashboard.getNumber("Shooter/TargetRPM", targetRPM.in(RPM)));

        AngularVelocity currentRPM = getVelocityRPM();
        

        if(m_isRunning) {
            m_leader.setControl(m_velocityRequest.withVelocity(targetRPM.in(RPM)/60));

            boolean atSpeed = Math.abs(targetRPM.in(RPM) - currentRPM.in(RPM)) <= ToleranceRPM.in(RPM);

            if(atSpeed) {
                if(m_recovering) {
                    m_recoveryTimeSec = Timer.getFPGATimestamp() - m_dropStartTime;
                    m_recovering = false;
                }
                m_wasAtSpeed = true;
            } else if(m_wasAtSpeed && (targetRPM.in(RPM)-currentRPM.in(RPM) >= DropThreshold.in(RPM) && !m_recovering)) {
                m_dropStartTime = Timer.getFPGATimestamp();
                m_recovering = true;
            }
        }

        SmartDashboard.putNumber("Shooter/ActualRPM", m_leader.getVelocity().getValueAsDouble() * 60);
        SmartDashboard.putNumber("Shooter/SetpointRPM", m_isRunning ? targetRPM.in(RPM) : 0);
        SmartDashboard.putBoolean("Shooter/BeamBreakTriggered", !m_beamBreak.get());
        SmartDashboard.putNumber("Shooter/LastRecoveryTimeSec", m_recoveryTimeSec);
    }

    @Override
    public void simulationPeriodic() {
        m_leaderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        m_flywheelSim.setInputVoltage(m_leaderSim.getMotorVoltage());
        m_flywheelSim.update(0.020);
        m_leaderSim.setRotorVelocity(m_flywheelSim.getAngularVelocityRPM()/60);
    }
}
