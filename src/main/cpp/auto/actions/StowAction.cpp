#include "auto/actions/StowAction.h"

/**
 * @brief Construtor
 * 
 * @param time how long the action should run for
 * @param scoreLeft sets the scoring mode to left if true
 */
StowAction::StowAction(double time): WaitForTimeAction(time)
{
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_elevator = Elevator::GetInstance();
    m_coralMech = CoralMech::GetInstance();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->ElevatorStow(); 
    m_robotStateMachine->NoAlign();
    
    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_VisionTable = ntInstance.GetTable("Vision");

}

void StowAction::Periodic()
{
    m_robotStateMachine->IdleAction();
    m_robotStateMachine->NormalStowFalse();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->ElevatorStow();
    m_robotStateMachine->NoAlign();   

    WaitForTimeAction::Periodic();
}