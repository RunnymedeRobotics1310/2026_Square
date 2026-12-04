package frc.robot.commands.catapult;

import frc.robot.commands.LoggingCommand;
import frc.robot.subsystems.BallSubsystem;

public class LaunchCommand extends LoggingCommand {

  private final BallSubsystem ballSubsystem;

  public LaunchCommand(BallSubsystem ballSubsystem) {

    this.ballSubsystem = ballSubsystem;

    addRequirements(ballSubsystem);
  }

  @Override
  public void initialize() {
    logCommandStart();
    ballSubsystem.launch();
  }

  @Override
  public void execute() {}

  @Override
  public boolean isFinished() {
    return true;
  }

  @Override
  public void end(boolean interrupted) {}
}
