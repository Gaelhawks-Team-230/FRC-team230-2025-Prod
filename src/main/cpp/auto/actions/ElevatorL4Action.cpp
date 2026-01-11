#include "auto/actions/ElevatorL4Action.h"

/**
 * @brief Construtor
 * 
 * @param time how long the action should run for
 * @param scoreLeft sets the scoring mode to left if true
 */
ElevatorL4Action::ElevatorL4Action(double time): WaitForTimeAction(time)
{
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_elevator = Elevator::GetInstance();
    m_coralMech = CoralMech::GetInstance();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->ElevatorL4(); 
    
    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_VisionTable = ntInstance.GetTable("Vision");

}

void ElevatorL4Action::Periodic()
{
    m_robotStateMachine->IdleAction();
    m_robotStateMachine->NormalStowFalse();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->ElevatorL4();    

    WaitForTimeAction::Periodic();
}