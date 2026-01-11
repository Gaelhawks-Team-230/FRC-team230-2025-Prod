#include "auto/actions/MoveSwitchAction.h"
#include "auto/actions/ScoreL4.h"

MoveSwitchAction::MoveSwitchAction(double time, bool moveSwitchRight): WaitForTimeAction(time)
{
    m_coralMech = CoralMech::GetInstance();
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_robotStateMachine->SetReefMode();
    m_moveSwitchRight = moveSwitchRight;
    m_firstPass = true;

}

void MoveSwitchAction::Periodic()
{

    if (m_firstPass)
    {
        if (m_moveSwitchRight)
        {
            m_robotStateMachine->SwitchRight();
            m_firstPass = false;
        }
        else
        {
            m_robotStateMachine->SwitchLeft();
            m_firstPass = false;
        }
    }
    else
    {
        m_robotStateMachine->SwitchIdle();
    }

    WaitForTimeAction::Periodic();
}