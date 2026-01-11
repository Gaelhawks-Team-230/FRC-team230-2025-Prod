#pragma once

#include "auto/actions/Action.h"
#include "Constants.h"

class WaitForTimeAction : public Action
{
public:
    WaitForTimeAction(double time);

    void Periodic();
   
    bool IsActionComplete();

private:
    double m_time;
    double m_elapsedTime = 0.0;
};