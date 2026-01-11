#pragma once

#include "auto/actions/WaitForTimeAction.h"
#include "subsystems/CoralMech.h"
#include "RobotStateMachine.h"

class MoveSwitchAction : public WaitForTimeAction
{
private:
    RobotStateMachine *m_robotStateMachine;

    CoralMech *m_coralMech;
    bool m_moveSwitchRight;
    bool m_firstPass;

public:
    MoveSwitchAction(double time, bool moveSwitchRight);
    void Periodic();
};