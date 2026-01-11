#pragma once

#include "auto/modes/AutoMode.h"
#include "auto/actions/TrajectoryAction.h"
#include "subsystems/Drivetrain.h"

class Leave : public AutoMode
{
public:
    /**
     * @brief Solely backs up to get "Leave" points.
     *
     */
    Leave();
    Drivetrain *m_drivetrain;
};