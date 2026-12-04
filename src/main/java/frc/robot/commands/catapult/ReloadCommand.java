package frc.robot.commands.catapult;

import frc.robot.commands.LoggingCommand;
import frc.robot.subsystems.BallSubsystem;

public class ReloadCommand extends LoggingCommand {

  private final BallSubsystem ballSubsystem;

  public ReloadCommand(BallSubsystem ballSubsystem) {

    this.ballSubsystem = ballSubsystem;

    addRequirements(ballSubsystem);
  }

  @Override
  public void initialize() {
    logCommandStart();
  }

  @Override
  public void execute() {
    ballSubsystem.setWinchSpeed(-0.3);
  }

  @Override
  public boolean isFinished() {
    System.out.println("done");
    return !ballSubsystem.isCatapultExtended();
  }

  @Override
  public void end(boolean interrupted) {
    ballSubsystem.setWinchSpeed(0);
  }
}
