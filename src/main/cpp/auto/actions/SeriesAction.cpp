#include "auto/actions/SeriesAction.h"

SeriesAction::SeriesAction(std::vector<Action *> actions)
{
    m_actions = actions;
}

void SeriesAction::Periodic()
{
    if (m_currentActionIndex < (int)m_actions.size())
    {
        Action *action = m_actions[m_currentActionIndex];
        if (!action->IsActionComplete())
        {
            action->Run();
        }
        else
        {
            m_currentActionIndex++;
        }
    }
}

bool SeriesAction::IsActionComplete()
{
    return m_currentActionIndex >= (int)m_actions.size();
}