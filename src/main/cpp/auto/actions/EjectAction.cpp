#include "auto/actions/EjectAction.h"
#include "auto/actions/ScoreL4.h"

EjectAction::EjectAction(double time): WaitForTimeAction(time)
{
    m_coralMech = CoralMech::GetInstance();
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_robotStateMachine->SetReefMode();
    m_robotStateMachine->ElevatorL4();

}

void EjectAction::Periodic()
{
    // m_robotStateMachine->NormalStowFalse();
    m_robotStateMachine->ElevatorL4();
    m_robotStateMachine->SetReefMode();
    // m_coralMech->EjectCoral();
    m_robotStateMachine->EjectAction();
    WaitForTimeAction::Periodic();
}