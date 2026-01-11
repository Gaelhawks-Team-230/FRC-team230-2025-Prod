#include "auto/actions/ParallelAction.h"

ParallelAction::ParallelAction(std::vector<Action *> actions)
{
    m_actions = actions;
}

void ParallelAction::Periodic()
{
    for (Action *action : m_actions)
    {
        action->Run();
    }
}

bool ParallelAction::IsActionComplete()
{
    for (Action *action : m_actions)
    {
        if (!action->IsActionComplete())
        {
            return false;
        }
    }
    return true;
}