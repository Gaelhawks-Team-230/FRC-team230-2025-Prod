#pragma once

#include "auto/actions/WaitForTimeAction.h"
#include "subsystems/CoralMech.h"
#include "RobotStateMachine.h"

class EjectAction : public WaitForTimeAction
{
private:
    RobotStateMachine *m_robotStateMachine;

    CoralMech *m_coralMech;

public:
    EjectAction(double time);
    void Periodic();
};