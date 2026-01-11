#include "auto/actions/IntakeAction.h"

IntakeAction::IntakeAction(double time): WaitForTimeAction(time)
{
    m_robotStateMachine = RobotStateMachine::GetInstance();
    m_coralMech = CoralMech::GetInstance();
    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_coralTable = ntInstance.GetTable("CoralMech");


    m_robotStateMachine->SetReefMode();
}

void IntakeAction::Periodic()
{
    m_has_coral = m_coralTable->GetBoolean("Has Coral", false);
    m_robotStateMachine->IntakeAction();
    WaitForTimeAction::Periodic();
}

/**
 * @brief this will override the default behavior of the WaitForTimeAction's IsActionComplete. 
 *        Causing the action to be stopped early if the coral is detected before the action time 
 *        runs out.
 * 
 * @return true 
 * @return false 
 */
bool IntakeAction::IsActionComplete()
{
    return m_has_coral;
}
