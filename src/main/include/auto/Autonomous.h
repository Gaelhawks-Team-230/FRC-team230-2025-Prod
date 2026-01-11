#pragma once

#include <optional>

#include <frc/smartdashboard/SendableChooser.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/Timer.h>
#include <frc/Errors.h>

#include "auto/modes/AutoMode.h"
#include "auto/modes/DoNothing.h"
#include "auto/modes/Leave.h"
#include "auto/modes/Score1L4.h"
#include "auto/modes/Score3L4.h"
#include "auto/modes/Score3L4Left.h"
#include "auto/modes/Score2L4.h"
#include "auto/modes/Score2L4Left.h"
#include "auto/modes/Score3L4Test.h"

#include "RobotStateMachine.h"

#include "auto/modes/AutoMode.h"
#include "Constants.h"

// format: "n Note Desc [Start Pos] {Note #s}"
const std::string kAutoNameDefault = "Do Nothing";
const std::string kAutoPathA = "Leave";
const std::string kAutoPathB = "Score 1 Center";
const std::string kAutoPathC = "Score 2 Right";
const std::string kAutoPathD = "Score 2 Left";
const std::string kAutoPathE = "Score 3 Right";
const std::string kAutoPathF = "Score 3 Left";
const std::string kAutoPathG = "Score 3 Test";

class Autonomous
{
public:
    static Autonomous *GetInstance();

    void UpdateAutoSelection();
    void Reset();
    void RunAuto();

    /**
     * @brief Get the Auto Initial Robot Heading object
     *
     * @return std::optional<double> heading in degrees
     */
    std::optional<double> GetAutoInitialRobotHeading()
    {
        if (m_autoMode)
            return m_autoMode->GetInitialRobotHeading();
        else
            return std::nullopt;
    }

private:
    Autonomous();
    AutoMode *GetAutoSelection();

    static Autonomous *m_autonomous;
    RobotStateMachine *m_robotStateMachine;

    frc::SendableChooser<std::string> m_chooser;
    std::string m_autoSelected;
    std::string m_lastSelected;
    AutoMode *m_autoMode;

    frc::Timer m_timer;
    bool m_autoTimerStarted = false;
    bool m_autoModeCompleteMessagePrinted = false;
    bool m_autoModeOvertimeWarningPrinted = false;
};