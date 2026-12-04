package frc.robot.commands.catapult;

import frc.robot.commands.LoggingCommand;
import frc.robot.subsystems.BallSubsystem;

public class IntakeCommand extends LoggingCommand {

  private final BallSubsystem ballSubsystem;

  public IntakeCommand(BallSubsystem ballSubsystem) {
    this.ballSubsystem = ballSubsystem;
    addRequirements(ballSubsystem);
  }

  @Override
  public void initialize() {
    logCommandStart();
  }

  @Override
  public void execute() {
    ballSubsystem.startIntake();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    ballSubsystem.stopIntake();
  }
}
