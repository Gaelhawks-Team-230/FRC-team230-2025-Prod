#pragma once

#include "auto/modes/AutoMode.h"
#include "auto/actions/TrajectoryAction.h"
#include "auto/actions/ElevatorL4Action.h"
#include "auto/actions/AlignAction.h"
#include "auto/actions/EjectAction.h"
#include "auto/actions/IntakeAction.h"
#include "auto/actions/StowAction.h"
#include "auto/actions/MoveSwitchAction.h"
#include "auto/actions/ParallelAction.h"
#include "auto/actions/MoveSwitchAction.h"
#include "auto/actions/SeriesAction.h"
#include "subsystems/Drivetrain.h"


class Score3L4Left : public AutoMode
{
public:
    /**
     * @brief Solely backs up to get "Leave" points.
     *
     */
    Score3L4Left();
    Drivetrain *m_drivetrain;

};