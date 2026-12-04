package frc.robot.subsystems;

import static frc.robot.Constants.BallConstants.*;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import com.ctre.phoenix.motorcontrol.can.VictorSPX;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class BallSubsystem extends SubsystemBase {

  private final DoubleSolenoid intakeSolenoid;
  private final DoubleSolenoid winchSolenoid;

  private final VictorSPX intakeMotor;
  private final TalonSRX winchMotor;

  private final DigitalInput catapultSensor;

  // Compressor connected to a PH with a default CAN ID (1)
  private final Compressor compressor;

  public BallSubsystem() {
    intakeSolenoid =
        new DoubleSolenoid(PneumaticsModuleType.CTREPCM, INTAKE_OUT_CHANNEL, INTAKE_IN_CHANNEL);
    winchSolenoid =
        new DoubleSolenoid(
            PneumaticsModuleType.CTREPCM, WINCH_ENGAGE_CHANNEL, WINCH_DISENGAGE_CHANNEL);

    intakeSolenoid.set(DoubleSolenoid.Value.kReverse);
    winchSolenoid.set(DoubleSolenoid.Value.kReverse);

    intakeMotor = new VictorSPX(INTAKE_MOTOR_CANID);
    winchMotor = new TalonSRX(WINCH_MOTOR_CANID);

    catapultSensor = new DigitalInput(CATAPULT_SENSOR_DIO);

    compressor = new Compressor(1, PneumaticsModuleType.CTREPCM);
    compressor.disable(); // disable on start
  }

  @Override
  public void periodic() {
    if (!isCatapultExtended() && winchMotor.getMotorOutputPercent() < 0) {
      winchMotor.set(ControlMode.PercentOutput, 0);
    }
  }

  public void startIntake() {
    /*
    check if launching/not reloaded
    extend, run motors
     */

    if (isCatapultExtended()) {
      System.out.println("Aborting intake!");
      stopIntake();
      return;
    }

    if (intakeSolenoid.get() != DoubleSolenoid.Value.kForward)
      intakeSolenoid.set(DoubleSolenoid.Value.kForward);
    intakeMotor.set(ControlMode.PercentOutput, 1);
  }

  public void stopIntake() {
    intakeSolenoid.set(DoubleSolenoid.Value.kReverse);
    intakeMotor.set(ControlMode.PercentOutput, 0);
  }

  public void launch() {
    /*
    move intake out of way. Priority over intake
    release winch
    move intake back ???
     */

    stopIntake();
    winchSolenoid.set(DoubleSolenoid.Value.kReverse);
  }

  public void setWinchSpeed(double value) {
    if (isCatapultExtended()) {
      winchMotor.set(ControlMode.PercentOutput, value);
    } else {
      winchMotor.set(ControlMode.PercentOutput, 0);
    }
  }

  public void stopAll() {
    stopIntake();
    winchMotor.set(ControlMode.PercentOutput, 0);
  }

  public boolean isCatapultExtended() {
    return catapultSensor.get();
  }

  public boolean getCompressorEnabled() {
    return compressor.isEnabled();
  }

  public void enableCompressor() {
    compressor.enableDigital();
    System.out.println("Compressor enabled");
  }

  public void disableCompressor() {
    compressor.disable();
    System.out.println("Compressor disabled");
  }
}
