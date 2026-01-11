#include "auto/actions/AlignAction.h"

/**
 * @brief Construtor
 * 
 * @param time how long the action should run for
 * @param scoreLeft sets the scoring mode to left if true
 */
AlignAction::AlignAction(double time): WaitForTimeAction(time)
{
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_elevator = Elevator::GetInstance();
    m_coralMech = CoralMech::GetInstance();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->AlignRobot(); 
    
    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_VisionTable = ntInstance.GetTable("Vision");

}

void AlignAction::Periodic()
{
    m_robotStateMachine->IdleAction();
    m_robotStateMachine->NormalStowFalse();
    m_robotStateMachine->SetReefMode(); 
    m_robotStateMachine->AlignRobot();   

    WaitForTimeAction::Periodic();
}