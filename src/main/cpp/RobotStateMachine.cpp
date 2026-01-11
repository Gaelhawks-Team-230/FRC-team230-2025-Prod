#include "RobotStateMachine.h"

/**
 * @brief Get instance of RobotStateMachine
 *
 * @return RobotStateMachine*
 */
RobotStateMachine *RobotStateMachine::GetInstance()
{
    if (m_robotStateMachine == nullptr)
    {
        m_robotStateMachine = new RobotStateMachine();
    }
    return m_robotStateMachine;
}

/**
 * @brief Construct a new Robot State Machine:: Robot State Machine object
 */
RobotStateMachine::RobotStateMachine()
{
    m_algaeMech = AlgaeMech::GetInstance();
    m_vision = Vision::GetInstance();
    m_driveTrain = Drivetrain::GetInstance();
    m_coralMech = CoralMech::GetInstance();
    m_loopCount = Loopcount::GetInstance();
    m_climber = Climber::GetInstance();
    m_elevator = Elevator::GetInstance();
    m_led = Led::GetInstance();

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_stateMachineTable = ntInstance.GetTable("RobotStateMachine");
    m_algaeTable = ntInstance.GetTable("AlgaeMech");
    m_coralTable = ntInstance.GetTable("CoralMech");
    m_ReefCamTable = ntInstance.GetTable("Vision/230_Bottom");
    m_BargeCamTable = ntInstance.GetTable("Vision/230_Top");
    m_VisionTable = ntInstance.GetTable("Vision");

    Reset();
}

/**
 * @brief Reset the Robot State Machine
 */
void RobotStateMachine::Reset()
{
    m_robotMode = RobotMode::kReef;
    m_robotAction = RobotAction::kIdleAction;
    m_elevatorState = ElevatorState::kStow;
    m_switchState = SwitchState::kIdle;
    m_climbMode = ClimbMode::kIdleClimb;

    m_align_robot = false;
    m_isAutonomous = false;

    m_has_coral = true;
    // m_has_coral = false;
    m_has_algae = false;
    m_last_has_algae = false;
    m_last_has_coral = false;

    m_has_reefVision = false;
    m_has_bargeVision = false;

    m_reefL1Stage = 0;
    m_reefL2Stage = 0;
    m_reefL3Stage = 0;
    m_reefL4Stage = 0;
    m_reefIntakeStage = 0;

    m_bargeEjectStage = 0;
    m_processorEjectStage = 0;
    m_absStowStage = 0;

    m_algaeL1Stage = 0;
    m_algaeL2Stage = 0;
    m_algaeIntakeStage = 0;

    m_dist2Target = 0.0;

    m_algae_eject_count = 0;
    m_coral_eject_count = 0;

    m_isAutonomous = false;
}

void RobotStateMachine::Update(double &xdot, double &ydot, double &psidot)
{
    m_has_reefVision = m_ReefCamTable->GetBoolean("HasTarget", false);
    m_has_bargeVision = m_BargeCamTable->GetBoolean("HasTarget", false);
    m_dist2Target = m_VisionTable->GetNumber("dist2Target", 0.0);

    m_last_has_algae = m_has_algae;
    m_last_has_coral = m_has_coral;
    m_has_algae = m_algaeTable->GetBoolean("Has Algae", false);
    m_has_coral = m_coralTable->GetBoolean("Has Coral", false);

    m_elevatorIsAtL1 = m_elevator->IsAtL1();
    m_elevatorIsAtL2 = m_elevator->IsAtL2();
    m_elevatorIsAtL3 = m_elevator->IsAtL3();
    m_elevatorIsAtL4 = m_elevator->IsAtL4();
    m_elevatorIsAtCoralStation = m_elevator->IsAtCoralStation();
    m_elevatorIsAtProcessor = m_elevator->IsAtProcessor();
    m_elevatorIsAtBarge = m_elevator->IsAtBarge();
    m_elevatorIsAtNormalStow = m_elevator->IsAtNormalStow();
    m_elevatorIsAtAbsoluteStow = m_elevator->IsAtAbsoluteStow();

    HandleLEDs();

    switch (m_robotMode)
    {
    case RobotMode::kReef:
        HandleReefMode(xdot, ydot, psidot);
        break;
    case RobotMode::kProcessor:
        HandleProcessorMode(xdot, ydot, psidot);
        break;
    case RobotMode::kBarge:
        HandleBargeMode(xdot, ydot, psidot);
        break;
    case RobotMode::kClimb:
        HandleClimbMode();
        break;
    default:
        break;
    }

    HandleSwitchState();

    HandleRobotAlignment(xdot, ydot, psidot);

    HandleNormalStow();
}

/**
 * @brief Function to drop off L1 Coral at the reef
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::ReefL1(double &xdot, double &ydot, double &psidot)
{
    m_elevator->GoToL1();
    m_coralMech->MoveWristToDropoffL1();
}

/**
 * Function to drop off the L2 coral at the reef and pickup the L1 algae
 */
void RobotStateMachine::ReefL2(double &xdot, double &ydot, double &psidot)
{
    m_elevator->GoToL2();
    m_coralMech->MoveWristToDropoff();
}

/**
 * Function to drop off the L3 coral at the reef and pickup the L2 algae
 */
void RobotStateMachine::ReefL3(double &xdot, double &ydot, double &psidot)
{
    m_elevator->GoToL3();
    m_coralMech->MoveWristToDropoff();
    // m_algaeMech->WristToIntakePos();
}

/**
 * Function to drop off the L4 coral at the reef
 */
void RobotStateMachine::ReefL4(double &xdot, double &ydot, double &psidot)
{
    m_elevator->GoToL4();
    m_coralMech->MoveWristToDropoffL4();
}

/**
 * @brief function to intake coral from the coral station
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::ReefIntake(double &xdot, double &ydot, double &psidot)
{
    if (m_isAutonomous)
    {
        m_vision->BargeDriveControl(&xdot, &ydot, &psidot, X_BARGE_GOAL, Y_BARGE_GOAL, REEF_X_VEL_LIMIT, REEF_Y_VEL_LIMIT);
    }
    m_elevator->GoToCoralStation();
    m_algaeMech->WristToStow();
    m_coralMech->MoveWristToPickup();
    m_coralMech->IntakeCoral();
}

/**
 * Function to intake the lower level algae from the reef
 */
void RobotStateMachine::AlgaeL1(double &xdot, double &ydot, double &psidot)
{
    m_algaeMech->IntakeAlgae();
    m_elevator->GoToL3();
    m_algaeMech->WristToIntakePos();
}

/**
 * Function to intake the upper level algae from the reef
 */
void RobotStateMachine::AlgaeL2(double &xdot, double &ydot, double &psidot)
{
    m_algaeMech->IntakeAlgae();
    m_elevator->GoToL2Algae();
    m_algaeMech->WristToIntakePos();
}

/**
 * Function to intake algae from the ground
 */
void RobotStateMachine::GroundIntakeAlgae(double &xdot, double &ydot, double &psidot)
{
    switch (m_algaeIntakeStage)
    {
    case 0:
        if (m_has_algae)
        {
            m_algaeIntakeStage = 0;
            break;
        }
        m_algaeMech->IntakeAlgae();
        m_elevator->GoToNormalStow();
        m_algaeMech->WristToIntakePos();
        if (m_elevator->IsAtNormalStow() && m_algaeMech->WristAtIntake(3.0))
        {
            m_algaeIntakeStage++;
            break;
        }
        break;
    case 1:
        m_algaeMech->IntakeAlgae();
        m_elevator->GoToAbsoluteStow();
        if (m_elevator->IsAtAbsoluteStow())
        {
            m_algaeIntakeStage++;
        }
        break;
    case 2:
        m_algaeMech->IntakeAlgae();
        if (m_has_algae)
        {
            m_algaeIntakeStage++;
            break;
        }
        break;
    case 3:
        m_elevator->GoToNormalStow();
        m_algaeMech->WristToProcessorPos();
        if (m_elevator->IsAtNormalStow() && m_algaeMech->WristAtProcessor())
        {
            m_algaeIntakeStage = 0;
            break;
        }
        break;
    default:
        break;
    }
}

/**
 * @brief function to shoot algae into the processor
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::ProcessorEject(double &xdot, double &ydot, double &psidot)
{
    switch (m_processorEjectStage)
    {
    case 0:
        m_elevator->GoToNormalStow();
        m_algaeMech->WristToProcessorPos();
        if (m_elevator->IsAtNormalStow() && m_algaeMech->WristAtProcessor())
        {
            m_processorEjectStage++;
            break;
        }
    case 1:
        m_algaeMech->ProcessorEject();
        if (!m_has_algae)
        {
            m_processorEjectStage++;
        }
        break;
    case 2:
        m_elevator->GoToNormalStow();
        m_algaeMech->WristToStow();
        if (m_elevator->IsAtNormalStow())
        {
            m_processorEjectStage = 0;
        }
        break;
    default:
        break;
    }
}

/**
 * @brief function to shoot algae into the barge
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::BargeEject(double &xdot, double &ydot, double &psidot)
{
    m_elevator->GoToBarge();
    if (m_elevator->IsPast30Inches())
    {
        m_coralMech->MoveWristToDropoffBarge();
        m_algaeMech->WristToShootPos();
    }
    else
    {
        m_coralMech->MoveWristToPickup();
        m_algaeMech->WristToProcessorPos();
    }
}

/**
 * @brief Intermediary function to handle the reef mode
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::HandleReefMode(double &xdot, double &ydot, double &psidot)
{
    if (m_robotAction == RobotAction::kIntakeAction) // intake coral from the station
    {
        ReefIntake(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kEjectAction && m_elevatorState == ElevatorState::kL1)
    {
        m_coralMech->EjectCoralL1();
    }
    else if (m_robotAction == RobotAction::kEjectAction)
    {
        m_coralMech->EjectCoral();
    }
    else if (m_elevatorState == ElevatorState::kL1) // drop off coral on L1
    {
        ReefL1(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL2) // drop off coral on L2
    {
        ReefL2(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL3) // drop off coral on L3 and intake algae underneath it
    {
        ReefL3(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL4) // drop off coral on L4
    {
        ReefL4(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kStow) // stow pos for reef mode
    {
        m_reefL1Stage = 0;
        m_reefL2Stage = 0;
        m_reefL3Stage = 0;
        m_reefL4Stage = 0;
        m_elevator->GoToNormalStow();
        m_coralMech->MoveWristToPickup();
        m_coralMech->IdleCoral();
        // only move the algae wrist to stow if we don't have algae (this logic is in the algae mech class)
        m_algaeMech->WristToStow();
        m_algaeMech->IdleEject();
    }
}

/**
 * @brief Intermediary function to handle the processor mode
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::HandleProcessorMode(double &xdot, double &ydot, double &psidot)
{
    if (m_elevatorState == ElevatorState::kL2) // intake algae L1
    {
        AlgaeL1(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL3) // intake algae L2
    {
        AlgaeL2(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL1)
    {
        m_elevator->GoToL3();
        m_algaeMech->WristToIntakePos();
        m_coralMech->MoveWristToDropoff();
        m_algaeMech->IntakeAlgae();
        if (m_robotAction == RobotAction::kEjectAction)
        {
            m_coralMech->EjectCoral();
        }
        else
        {
            m_coralMech->IdleCoral();
        }
    }
    else if (m_robotAction == RobotAction::kIntakeAction) // intake algae from the ground
    {
        GroundIntakeAlgae(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kEjectAction) // eject algae into processor
    {
        ProcessorEject(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kIdleAction) // what processor does when in mode but no button pressed
    {
        m_processorEjectStage = 0;
        m_algaeIntakeStage = 0;
        m_algaeL1Stage = 0;
        m_algaeL2Stage = 0;
        m_algaeMech->IdleEject();
        m_coralMech->IdleCoral();
    }
    else if (m_elevatorState == ElevatorState::kStow)
    {
        m_algaeMech->IdleEject();
    }
}

/**
 * @brief Intermediary function to handle the barge mode
 *
 * @param xdot
 * @param ydot
 * @param psidot
 */
void RobotStateMachine::HandleBargeMode(double &xdot, double &ydot, double &psidot)
{
    if (m_elevatorState == ElevatorState::kL2) // intake algae L1
    {
        AlgaeL1(xdot, ydot, psidot);
    }
    else if (m_elevatorState == ElevatorState::kL3) // intake algae L2
    {
        AlgaeL2(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kIntakeAction) // intake algae from the ground
    {
        GroundIntakeAlgae(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kEjectAction) // eject algae into barge
    {
        m_algaeMech->EjectAlgae();
    }
    else if (m_elevatorState == ElevatorState::kL4) // barge shot
    {
        BargeEject(xdot, ydot, psidot);
    }
    else if (m_robotAction == RobotAction::kIdleAction)
    {
        m_bargeEjectStage = 0;
        m_algaeIntakeStage = 0;
        m_algaeL1Stage = 0;
        m_algaeL2Stage = 0;
        m_algaeMech->IdleEject();
        m_coralMech->IdleCoral();
    }
}

/**
 * @brief Intermediary function to handle the climb mode
 *
 */
void RobotStateMachine::HandleClimbMode()
{
    m_elevator->GoToAbsoluteStow();
    m_coralMech->MoveWristToPickup();
    m_algaeMech->WristToStow();
    switch (m_climbMode)
    {
    case ClimbMode::kClimbUp:
        m_climber->ClimberOn();
        m_climber->ClimbUp();
        m_goToAbsoluteStow = true;
        break;
    case ClimbMode::kClimbDown:
        m_climber->ClimberOn();
        m_climber->ClimbDown();
        m_goToAbsoluteStow = true;
        break;
    case ClimbMode::kIdleClimb:
        // m_climber->ClimberOff();
        // m_climber->ClimberIdle();
        break;
    default:
        break;
    }
}

/**
 * @brief Intermediary function to handle the normal stow
 *
 */
void RobotStateMachine::HandleNormalStow()
{
    if (m_go_to_NormStow)
    {
        m_elevator->GoToNormalStow();
        m_algaeMech->WristToStow();
        m_coralMech->MoveWristToPickup();
        m_coralMech->IdleCoral();
        m_algaeMech->IdleEject();
        m_goToAbsoluteStow = false;
    }
}

/**
 * @brief Intermediary function to handle the switch state
 *
 */
void RobotStateMachine::HandleSwitchState()
{
    if (m_switchState == SwitchState::kLeft)
    {
        m_coralMech->MoveSwitchLeft();
    }
    else if (m_switchState == SwitchState::kRight)
    {
        m_coralMech->MoveSwitchRight();
    }
}

/**
 * @brief Intermediary function to handle the robot alignment
 *
 * @param psidot
 */
void RobotStateMachine::HandleRobotAlignment(double &xdot, double &ydot, double &psidot)
{
    if (m_align_robot)
    {
        if (m_has_reefVision && m_isAutonomous)
        {
            m_vision->ReefDriveControl(&xdot, &ydot, &psidot, X_REEF_GOAL, Y_REEF_GOAL, 50.0, REEF_Y_VEL_LIMIT); //REEF_X_VEL_LIMIT
        }
        else if (m_has_bargeVision && m_isAutonomous)
        {
            m_vision->CoralStationDriveControl(&xdot, &ydot, &psidot, X_BARGE_GOAL, Y_BARGE_GOAL, REEF_X_VEL_LIMIT, REEF_Y_VEL_LIMIT);
        }
        else if (m_has_reefVision)
        {
            m_vision->ReefDriveControl(&xdot, &ydot, &psidot, X_REEF_GOAL, Y_REEF_GOAL, 50.0, REEF_Y_VEL_LIMIT);
        }
        else if (m_has_bargeVision)
        {
            m_vision->CoralStationDriveControl(&xdot, &ydot, &psidot, X_BARGE_GOAL, Y_BARGE_GOAL, REEF_X_VEL_LIMIT, REEF_Y_VEL_LIMIT);
        }
    }
}

void RobotStateMachine::HandleLEDs()
{
    if (m_robotMode == RobotMode::kReef)
    {
        m_led->DisplayReefMode();
        if (m_has_reefVision || m_has_bargeVision)
        {
            m_led->DisplayHasVisionTarget();
        }
    }
    else if (m_robotMode == RobotMode::kProcessor)
    {
        m_led->DisplayProcessorMode();
        if (m_has_reefVision)
        {
            m_led->DisplayHasVisionTarget();
        }
    }
    else if (m_robotMode == RobotMode::kBarge)
    {
        m_led->DisplayBargeMode();
        if (m_has_reefVision)
        {
            m_led->DisplayHasVisionTarget();
        }
    }
    else if (m_robotMode == RobotMode::kClimb)
    {
        m_led->DisplayDisconnected();
    }
    if (m_align_robot)
    {
        m_led->DisplayVisionAlignment();
    }
    if ((m_last_has_algae && !m_has_algae) || (m_last_has_coral && !m_has_coral) /*|| (m_has_algae && !m_last_has_algae) || (m_has_coral && !m_last_has_coral)*/)
    {
        m_LEDstayOn = true;
        m_LEDcount = 0;
    }
    if (m_LEDstayOn && m_LEDcount < 40)
    {
        m_led->DisplayConnected();
        m_LEDcount++;
    }
    else
    {
        m_LEDstayOn = false;
    }
    if (m_coralTable->GetBoolean("Intake Stalled", false) || m_algaeTable->GetBoolean("Intake Stalled", false))
    {
        m_led->DisplayConnected();
    }
    if (m_dist2Target < 1.0 && m_dist2Target > 0.0 && m_has_reefVision && m_align_robot || m_dist2Target < 1.0 && m_dist2Target > 0.0 && m_has_bargeVision && m_robotMode == RobotMode::kBarge)
    {
        m_led->DisplayConnected();
    }
}

/**
 * @brief Convert RobotMode to string
 */
std::string RobotStateMachine::RobotModeToString(RobotMode mode)
{
    switch (mode)
    {
    case RobotMode::kReef:
        return "Reef";
    case RobotMode::kProcessor:
        return "Processor";
    case RobotMode::kBarge:
        return "Barge";
    case RobotMode::kClimb:
        return "Climb";
    default:
        return "Unknown";
    }
}

/**
 * @brief Convert RobotAction to string
 */
std::string RobotStateMachine::RobotActionToString(RobotAction action)
{
    switch (action)
    {
    case RobotAction::kIdleAction:
        return "Idle";
    case RobotAction::kIntakeAction:
        return "Intake";
    case RobotAction::kEjectAction:
        return "Eject";
    default:
        return "Unknown";
    }
}

/**
 * @brief Convert ElevatorState to string
 */
std::string RobotStateMachine::ElevatorStateToString(ElevatorState state)
{
    switch (state)
    {
    case ElevatorState::kStow:
        return "Stow";
    case ElevatorState::kL1:
        return "L1";
    case ElevatorState::kL2:
        return "L2";
    case ElevatorState::kL3:
        return "L3";
    case ElevatorState::kL4:
        return "L4";
    default:
        return "Unknown";
    }
}

/**
 * @brief Convert SwitchState to string
 */
std::string RobotStateMachine::SwitchStateToString(SwitchState state)
{
    switch (state)
    {
    case SwitchState::kLeft:
        return "Left";
    case SwitchState::kRight:
        return "Right";
    default:
        return "Unknown";
    }
}

/**
 * @brief Convert ClimbMode to string
 */
std::string RobotStateMachine::ClimbModeToString(ClimbMode mode)
{
    switch (mode)
    {
    case ClimbMode::kClimbUp:
        return "ClimbUp";
    case ClimbMode::kClimbDown:
        return "ClimbDown";
    case ClimbMode::kIdleClimb:
        return "IdleClimb";
    default:
        return "Unknown";
    }
}

/**
 * @brief Update the dashboard
 */
void RobotStateMachine::UpdateDash()
{
    m_stateMachineTable->PutString("RobotMode", RobotModeToString(m_robotMode));
    m_stateMachineTable->PutString("RobotAction", RobotActionToString(m_robotAction));
    m_stateMachineTable->PutString("ElevatorState", ElevatorStateToString(m_elevatorState));
    m_stateMachineTable->PutString("SwitchState", SwitchStateToString(m_switchState));
    m_stateMachineTable->PutString("ClimbMode", ClimbModeToString(m_climbMode));
    // m_stateMachineTable->PutBoolean("AlignToBarge", m_align_to_barge);
    // m_stateMachineTable->PutBoolean("AlignToReef", m_align_to_reef);
    m_stateMachineTable->PutBoolean("HasCoral", m_has_coral);
    m_stateMachineTable->PutBoolean("HasAlgae", m_has_algae);
    m_stateMachineTable->PutBoolean("Has Reef Target", m_has_reefVision);
    m_stateMachineTable->PutBoolean("Has Barge Target", m_has_bargeVision);
    m_stateMachineTable->PutBoolean("Align Robot", m_align_robot);
    m_stateMachineTable->PutBoolean("GoToAbsoluteStow", m_goToAbsoluteStow);
    m_stateMachineTable->PutBoolean("GoToNormalStow", m_go_to_NormStow);
    m_stateMachineTable->PutBoolean("IsAutonomous", m_isAutonomous);

    m_stateMachineTable->PutBoolean("is at l2", m_elevator->IsAtL2());
    m_stateMachineTable->PutBoolean("ispast30inch", m_elevator->IsPast30Inches());

    m_stateMachineTable->PutNumber("m_reefL1Stage", m_reefL1Stage);
    m_stateMachineTable->PutNumber("m_reefL2Stage", m_reefL2Stage);
    m_stateMachineTable->PutNumber("m_reefL3Stage", m_reefL3Stage);
    m_stateMachineTable->PutNumber("m_reefL4Stage", m_reefL4Stage);
    m_stateMachineTable->PutNumber("m_reefIntakeStage", m_reefIntakeStage);
}

RobotStateMachine *RobotStateMachine::m_robotStateMachine = nullptr;