#pragma once

#include <vector>

#include "auto/actions/Action.h"

/**
 * @brief Sequential action, running all sub-actions in sequence
 *
 */
class SeriesAction : public Action
{
public:
    SeriesAction(std::vector<Action *> actions);

    void Periodic();

    bool IsActionComplete();

private:
    std::vector<Action *> m_actions;
    int m_currentActionIndex = 0;
};