// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/TimedRobot.h>
#include "frc/PowerDistribution.h"
#include "frc/DriverStation.h"
#include "frc/RobotController.h"
#include <frc/smartdashboard/SmartDashboard.h>
#include <wpi/print.h>

#include <networktables/NetworkTable.h> //change the instances everywhere from smartdash to NT
#include <networktables/NetworkTableInstance.h>

#include <frc/DataLogManager.h>
#include <units/time.h>

#include "Constants.h"
#include "SubsystemManager.h"

#include "subsystems/Joystick.h"
#include "subsystems/Drivetrain.h"
#include "subsystems/CoralMech.h"
#include "subsystems/Vision/Vision.h"
#include "subsystems/AlgaeMech.h"
#include "auto/Autonomous.h"
#include "RobotStateMachine.h"
#include "subsystems/Climber.h"
#include "subsystems/Led.h"
#include "util/Loopcount.h"
#include "subsystems/Elevator.h"

class Robot : public frc::TimedRobot
{
public:
  Robot();

  void RobotInit() override;
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void AutonomousPeriodic() override;

  void TeleopInit() override;
  void TeleopPeriodic() override;

  void DisabledInit() override;
  void DisabledPeriodic() override;

  // void TestInit() override;
  // void TestPeriodic() override;
  // void SimulationInit() override;
  // void SimulationPeriodic() override;

  void ServiceDash(bool isRobotDisabled);
  void LocalReset();

  frc::DriverStation::Alliance GetAlliance() { return m_alliance; };

private:
  frc::DriverStation::Alliance m_alliance;

  Loopcount *m_count;

  frc::PowerDistribution *m_pdp;

  SubsystemManager *m_subsystemManager;

  std::shared_ptr<nt::NetworkTable> m_robotTable;

  int m_testingSwerveCount = 0;
  bool m_do360spin = false;
  bool m_do180spin = false;
  int m_360Count = 0;
  int m_180Count = 0;

  Drivetrain *m_drivetrain;
  CoralMech *m_coralMech;
  Joystick *m_userInput;
  Vision *m_vision;
  AlgaeMech *m_algaeMech;
  Led *m_led;
  RobotStateMachine *m_robotStateMachine;
  Autonomous *m_autonomous;

  Elevator *m_elevator;
  Climber *m_climber;
};
