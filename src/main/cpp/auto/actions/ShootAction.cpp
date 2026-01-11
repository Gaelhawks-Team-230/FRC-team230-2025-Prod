#include "auto/actions/ShootAction.h"

ShootAction::ShootAction(double time): WaitForTimeAction(time)
{
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_robotStateMachine->SetBargeMode();
}

void ShootAction::Periodic()
{
    m_robotStateMachine->EjectAction();
    // m_robotStateMachine->ShootAction(); NEEDS TO BE ADDED
    WaitForTimeAction::Periodic();
}