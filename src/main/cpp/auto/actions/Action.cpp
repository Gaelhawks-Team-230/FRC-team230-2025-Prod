#include "auto/actions/Action.h"

void Action::Run()
{
    if (!m_started)
    {
        Start();
        m_started = true;
    }
    if (!IsActionComplete())
    {
        Periodic();
        m_count++;
    }
    if (IsActionComplete() && !m_finished)
    {
        Finish();
        m_finished = true;
    }
}