package frc.robot.test;

import org.wpilib.command2.Command;

public interface SelfTestable {

  // Conservative test -- lower speeds/range
  Command selfTestSlow();

  // Full speed test at normal operating range
  Command selfTestFast();
}
