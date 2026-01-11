#include "auto/actions/WaitForTimeAction.h"

WaitForTimeAction::WaitForTimeAction(double time)
{
    m_time = time;
}

void WaitForTimeAction::Periodic()
{
    m_elapsedTime = Action::GetCount() * Constants::LOOPTIME;
}

bool WaitForTimeAction::IsActionComplete()
{
    // printf("elapsed time: %f\n", m_elapsedTime);
    return (m_elapsedTime > (m_time + (Constants::LOOPTIME / 2.0)));
}