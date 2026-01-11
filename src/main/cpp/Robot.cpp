// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.h"

Robot::Robot() : TimedRobot(units::second_t{Constants::LOOPTIME}) {}

/**
 * @brief Resets all variables and subsystem variables to their default values
 *
 */
void Robot::LocalReset()
{
  printf("Running LocalReset\n");
  // * Global loop count
  m_count->ResetLoopCount();

  m_180Count = 0;
  m_360Count = 0;
  // * If alliance is not set, set it to the default value
  m_alliance = frc::DriverStation::GetAlliance().value_or(Constants::DEFAULT_ALLIANCE);

  m_subsystemManager->ResetAll();
  m_robotStateMachine->Reset();

  m_pdp->SetSwitchableChannel(false);

  printf("LocalReset complete\n");
}

void Robot::RobotInit()
{
  printf("Running RobotInit\n");
  // * Enable logging
  frc::DataLogManager::Start();
  frc::DataLogManager::LogNetworkTables(true);

  // * Network Tables
  nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
  m_robotTable = ntInstance.GetTable("Robot");

  // * Loop count
  m_count = Loopcount::GetInstance();

  // * PDP
  m_pdp = new frc::PowerDistribution(Constants::CAN::PDP_MODULE, frc::PowerDistribution::ModuleType::kRev);

  // * Subsystems
  m_subsystemManager = new SubsystemManager();

  // fix soon
  m_drivetrain = Drivetrain::GetInstance();
  m_userInput = Joystick::GetInstance();
  m_coralMech = CoralMech::GetInstance();
  m_vision = Vision::GetInstance();
  m_algaeMech = AlgaeMech::GetInstance();
  m_climber = Climber::GetInstance();
  m_elevator = Elevator::GetInstance();
  m_led = Led::GetInstance();

  m_subsystemManager->AddSubsystems({m_drivetrain, m_userInput, m_coralMech, m_algaeMech, m_vision, m_elevator, m_climber, m_led});

  m_robotStateMachine = RobotStateMachine::GetInstance();

  // * Autonomous
  m_autonomous = Autonomous::GetInstance();
  m_autonomous->UpdateAutoSelection();
  
  // added to make sure elevator is in stow position at start, but keeps at previous pos between auto and teleop
  m_elevator->GoToNormalStow();

  LocalReset();
  m_robotStateMachine->Reset();

  printf("RobotInit complete\n");
}

/**
 * This function is called every 20 ms, no matter the mode. Use
 * this for items like diagnostics that you want ran during disabled,
 * autonomous, teleoperated and test.
 *
 * <p> This runs after the mode specific periodic functions, but before
 * LiveWindow and SmartDashboard integrated updating.
 */
void Robot::RobotPeriodic() {}

/**
 * This autonomous (along with the chooser code above) shows how to select
 * between different autonomous modes using the dashboard. The sendable chooser
 * code works with the Java SmartDashboard. If you prefer the LabVIEW Dashboard,
 * remove all of the chooser code and uncomment the GetString line to get the
 * auto name from the text box below the Gyro.
 *
 * You can add additional auto modes by adding additional comparisons to the
 * if-else structure below with additional strings. If using the SendableChooser
 * make sure to add them to the chooser code above as well.
 */
void Robot::AutonomousInit()
{
  // TO BE IMPLEMENTED WITH AUTO CODE
  LocalReset();
  m_drivetrain->GyroReset();

  m_drivetrain->SetGyroHeading(180.0);

  m_drivetrain->EnableGyro();
  m_pdp->SetSwitchableChannel(true);
  m_robotStateMachine->SetAutoMode();
  // m_drivetrain->SetIsAutonomous(true);
}

void Robot::AutonomousPeriodic()
{
  m_count->IncrementLoopCount();
  m_subsystemManager->AnalyzeAll();

  m_autonomous->RunAuto(); //(implemented with auto)

  double xdot, ydot, psidot;
  m_drivetrain->GetChassisSpeeds(xdot, ydot, psidot);

  m_robotStateMachine->Update(xdot, ydot, psidot);

  m_drivetrain->SetChassisSpeeds(xdot, ydot, psidot);

  m_subsystemManager->RunPeriodicAll();
  ServiceDash(true);
}

void Robot::TeleopInit()
{
  LocalReset();
  m_pdp->SetSwitchableChannel(true);

  m_robotStateMachine->SetTeleopMode();
  // lower command model when in autonomous (not currently fully implemented)
  // m_drivetrain->SetIsAutonomous(false);
}

void Robot::TeleopPeriodic()
{
  m_count->IncrementLoopCount();
  m_subsystemManager->AnalyzeAll();

  double xdot, ydot, psidot;
  xdot = m_userInput->GetFlightCtrl_CMD_X();
  ydot = m_userInput->GetFlightCtrl_CMD_Y();
  psidot = m_userInput->GetFlightCtrl_CMD_R();

  // * Drive control convert to field right off the bat
  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::FIELD_ROBOT_SWITCH))
  {
    m_drivetrain->ToFieldCoordinates(&xdot, &ydot);
    m_drivetrain->SetZeroVelDebugModeOff();
  }
  else
  {
    m_drivetrain->SetZeroVelDebugModeOff();
  }

  // * Gamepad Actions

  // DPAD -> L1 through L4
  if (m_userInput->GetDpadUpPushed())
  {
    m_robotStateMachine->ElevatorL4();
  }
  else if (m_userInput->GetDpadRightPushed())
  {
    m_robotStateMachine->ElevatorL3();
  }
  else if (m_userInput->GetDpadDownPushed())
  {
    m_robotStateMachine->ElevatorL2();
  }
  else if (m_userInput->GetDpadLeftPushed())
  {
    m_robotStateMachine->ElevatorL1();
  }
  else
  {
    m_robotStateMachine->ElevatorStow();
  }

  // Buttons -> Mode Selection
  if (m_userInput->GetGamepadButton(Constants::GamepadButtons::ELEVATOR_STOW_BUTTON))
  {
    // m_robotStateMachine->ElevatorStow();
    m_robotStateMachine->StowReset();
  }
  else if (m_userInput->GetGamepadButton(Constants::GamepadButtons::REEF_MODE_BUTTON))
  {
    m_robotStateMachine->SetReefMode();
  }
  else if (m_userInput->GetGamepadButton(Constants::GamepadButtons::PROCESSOR_MODE_BUTTON))
  {
    m_robotStateMachine->SetProcessorMode();
  }
  else if (m_userInput->GetGamepadButton(Constants::GamepadButtons::BARGE_MODE_BUTTON))
  {
    m_robotStateMachine->SetBargeMode();
  }
  else if (m_userInput->GetFlightCtrlButton(15))
  {
    m_robotStateMachine->SetClimbMode();
  }
  else
  {
    m_robotStateMachine->NormalStowFalse();
  }

  // Trigger -> Intake and Eject
  if (m_userInput->GetGamepadButton(Constants::GamepadButtons::INTAKE_BUTTON))
  {
    m_robotStateMachine->IntakeAction();
  }
  else if (m_userInput->GetGamepadButton(Constants::GamepadButtons::EJECT_ACTION_BUTTON))
  {
    m_robotStateMachine->EjectAction();
  }
  else
  {
    m_robotStateMachine->IdleAction();
  }

  // Trigger -> Switch Left and Right
  if (m_userInput->GetGamepadButton(Constants::GamepadButtons::SWITCH_LEFT_BUTTON))
  {
    m_robotStateMachine->SwitchLeft();
  }
  else if (m_userInput->GetGamepadButton(Constants::GamepadButtons::SWITCH_RIGHT_BUTTON))
  {
    m_robotStateMachine->SwitchRight();
  }
  else
  {
    m_robotStateMachine->SwitchIdle();
  }

  // Flight Controller Actions
  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::RESET_GYRO_BUTTON))
  {
    m_drivetrain->GyroReset();
  }

  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::GYRO_BUTTON_SWITCH))
  {
    m_drivetrain->EnableGyro();
  }
  else
  {
    m_drivetrain->DisableGyro();
  }

  // Climber
  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::CLIMBER_UP_BUTTON))
  {
    m_robotStateMachine->ClimbUp();
  }
  else if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::CLIMBER_DOWN_BUTTON))
  {
    m_robotStateMachine->ClimbDown();
  }
  else
  {
    m_robotStateMachine->ClimbIdle();
  }

  // if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::CS1_ALIGN_BUTTON))
  // {
  // }
  // else if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::CS2_ALIGN_BUTTON))
  // {
  // }
  // else
  // {
  //   // dont run the alignment and set the bool vals to false
  // }

  // // temp swerve test
  // if (m_userInput->GetFlightCtrlButton(6))
  // {
  //   xdot = 10.0;
  //   m_testingSwerveCount++;
  //   if (m_testingSwerveCount >= 150)
  //   {
  //     xdot = 0.0;
  //   }
  // }
  // else
  // {
  //   m_testingSwerveCount = 0;
  // }

  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::SWERVE_360_BUTTON))
  {
    m_do360spin = true;
  }

  if (m_do360spin)
  {
    psidot = -300.0;
    m_testingSwerveCount++;
    // if (m_testingSwerveCount > 93)
    if (m_testingSwerveCount > 62)
    {
      m_testingSwerveCount = 0;
      psidot = 0.0;
      m_do360spin = false;
    }
  }

  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::SWERVE_180_BUTTON))
  {
    m_do180spin = true;
  }

  if (m_do180spin)
  {
    psidot = 200.0;
    m_testingSwerveCount++;
    if (m_testingSwerveCount > 47)
    {
      m_testingSwerveCount = 0;
      psidot = 0.0;
      m_do180spin = false;
    }
  }

  if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::VISION_BUTTON1))
  {
    m_robotStateMachine->AlignRobot();
  }
  else if (m_userInput->GetFlightCtrlButton(Constants::FlightCtrlButtons::VISION_BUTTON2))
  {
    m_vision->BargeDriveControl(&xdot, &ydot, &psidot, X_B_GOAL, Y_B_GOAL, 50.0, 50.0);
  }
  else
  {
    m_robotStateMachine->NoAlign();
  }

  // if (m_userInput->GetFlightCtrlButton(10))
  // {
  //   m_vision->CoralStationDriveControl(&xdot, &ydot, &psidot, X_B_GOAL, Y_B_GOAL, 50.0, 50.0);
  // }

  // //temp elevator level tuning
  // double cmd = m_userInput->GetFlightCtrl_Slider();
  // cmd = (cmd + 1) * 30.0;
  // cmd = MathUtil::Limit(0.0, 60.0, cmd);
  // frc::SmartDashboard::PutNumber("mtr cmd temp", cmd);
  // m_elevator->Move(cmd);
  // if (m_userInput->FlightCtrlBtnPushed(17))
  // {
  //   m_elevator->Move(30.0);
  // }
  // else if (m_userInput->FlightCtrlBtnPushed(17))
  // {
  //   m_elevator->Move(16.4);
  // }

  m_robotStateMachine->Update(xdot, ydot, psidot);

  // Global actions
  m_drivetrain->SetChassisSpeeds(xdot, ydot, psidot);
  m_subsystemManager->RunPeriodicAll();
  m_subsystemManager->UpdateDashAll();
  m_robotStateMachine->UpdateDash();
}

void Robot::DisabledInit()
{
  printf("Running Disabled init\n");
  LocalReset();
  m_autonomous->Reset();
  m_autonomous->UpdateAutoSelection();
  printf("Disabled init complete");
}

void Robot::DisabledPeriodic()
{
  m_count->IncrementLoopCount();
  m_subsystemManager->AnalyzeAll();
  m_autonomous->UpdateAutoSelection();

  // * LED STUFF TO IMPLEMENT *
  if (frc::DriverStation::IsDSAttached())
  {
    // m_led->DisplayConnected();
    m_led->DisplayBlank();
  }
  else
  {
    m_led->DisplayDisconnected();
  }
  m_led->Periodic();

  ServiceDash(true);
}

// void Robot::TestInit() {}

// void Robot::TestPeriodic() {}

// void Robot::SimulationInit() {}

// void Robot::SimulationPeriodic() {}

/**
 * @brief Updates the NetworkTables and telemetry with values
 *
 */
void Robot::ServiceDash(bool isRobotDisabled)
{
  frc::SmartDashboard::PutNumber("Loopcount", m_count->GetLoopCount());
  frc::SmartDashboard::PutNumber("CANUtilization", (frc::RobotController::GetCANStatus().percentBusUtilization * 100));
  frc::SmartDashboard::PutBoolean("Alliance", m_alliance);
  m_subsystemManager->UpdateDashAll();
  m_robotStateMachine->UpdateDash();

  // frc::SmartDashboard::PutNumberArray("Pose/RobotState", m_robotState->GetPose().GetPoseAsArray());
}

#ifndef RUNNING_FRC_TESTS
int main()
{
  return frc::StartRobot<Robot>();
}
#endif
