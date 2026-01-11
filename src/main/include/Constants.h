#pragma once

#include "frc/DriverStation.h"
#include <frc/geometry/Pose3d.h>

namespace Constants
{

    const double LOOPTIME = 0.02;

    const double DMIN = (1.0 / 1025.0);
    const double DMAX = (1024.0 / 1025.0);

    const frc::DriverStation::Alliance DEFAULT_ALLIANCE = frc::DriverStation::Alliance::kRed;

    const bool CTRE_FACTORY_RESET = false;
    const bool SWERVE_CALIBRATION_MODE = false;
    const bool SWERVE_SYS_ID = false;

    namespace Swerve
    {
        const double R_SFACTOR = 200.0;
        const double XY_SFACTOR = 200.0;
        const double R_SFACTOR_LOW = 100.0;
        const double XY_SFACTOR_LOW = 100.0;
    }

    namespace CAN
    {
        const int PDP_MODULE = 1;

        // * Swerve -> May change with new wiring
        // Module 1
        const int FRONT_RIGHT_DRIVE = 2;
        const int FRONT_RIGHT_STEER = 6;
        const int FRONT_RIGHT_ABSOLUTE_ENCODER = 10;
        // Module 2
        const int BACK_RIGHT_DRIVE = 3;
        const int BACK_RIGHT_STEER = 7;
        const int BACK_RIGHT_ABSOLUTE_ENCODER = 11;
        // Module 3
        const int BACK_LEFT_DRIVE = 4;
        const int BACK_LEFT_STEER = 8;
        const int BACK_LEFT_ABSOLUTE_ENCODER = 12;
        // Module 4
        const int FRONT_LEFT_DRIVE = 5;
        const int FRONT_LEFT_STEER = 9;
        const int FRONT_LEFT_ABSOLUTE_ENCODER = 13;

        // Rest of Motors
        const unsigned int LEFT_CLIMBER = 14;

        const unsigned int LEFT_ELEVATOR = 15;
        const unsigned int RIGHT_ELEVATOR = 16;

        const unsigned int CORAL_WRIST = 17;
        const unsigned int CORAL_SWITCH = 18;
        const unsigned int CORAL_INTAKE = 19;

        const unsigned int ALGAE_WRIST = 20;
        const unsigned int ALGAE_LEFT_INTAKE = 21;
        const unsigned int ALGAE_RIGHT_INTAKE = 22;

    }

    namespace DigitalIO
    {
        const unsigned int ALGAE_ENCODER = 0;
        const unsigned int CORAL_ENCODER = 1;
        const unsigned int LEFT_ELEVATOR_DUTYCYLE = 2;
        const unsigned int LEFT_ELEVATOR_QUAD1 = 3;
        const unsigned int LEFT_ELEVATOR_QUAD2 = 4;
        const unsigned int RIGHT_ELEVATOR_DUTYCYLE = 5;
        const unsigned int RIGHT_ELEVATOR_QUAD1 = 6;
        const unsigned int RIGHT_ELEVATOR_QUAD2 = 7;

        // on the mpx board
        const unsigned int LED_LIGHT_OUTPUT_1 = 15;
        const unsigned int LED_LIGHT_OUTPUT_2 = 16;
        const unsigned int LED_LIGHT_OUTPUT_3 = 17;
    }

    namespace FlightCtrlAxis
    {
        const int X_AXIS = 1;
        const int Y_AXIS = 5;
        const int Z_AXIS = 0;

        const double X_DEADBAND = 0.1;
        const double Y_DEADBAND = 0.1;
        const double R_DEADBAND = 0.1;
        const double X_SHAPING = 0.6;
        const double Y_SHAPING = 0.6;
        const double R_SHAPING = 1.0;
    }

    namespace FlightCtrlButtons
    {
        const unsigned int GYRO_BUTTON_SWITCH = 1;
        const unsigned int FIELD_ROBOT_SWITCH = 2;
        const unsigned int RESET_GYRO_BUTTON = 3;
        const unsigned int SWERVE_360_BUTTON = 6;
        const unsigned int SWERVE_180_BUTTON = 7;
        const unsigned int ABSOLUTE_STOW_BUTTON = 15;
        const unsigned int CLIMBER_UP_BUTTON = 16;
        const unsigned int CLIMBER_DOWN_BUTTON = 17;
        const unsigned int VISION_BUTTON1 = 8;
        const unsigned int VISION_BUTTON2 = 9;
    }

    namespace GamepadButtons
    {
        const unsigned int ELEVATOR_STOW_BUTTON = 1;
        const unsigned int REEF_MODE_BUTTON = 2;
        const unsigned int PROCESSOR_MODE_BUTTON = 3;
        const unsigned int BARGE_MODE_BUTTON = 4;
        const unsigned int EJECT_ACTION_BUTTON = 5;
        const unsigned int INTAKE_BUTTON = 6;
        const unsigned int SWITCH_LEFT_BUTTON = 7;
        const unsigned int SWITCH_RIGHT_BUTTON = 8;
    }

    namespace GamepadAxis
    {
        const int MANUAL_ELEVATOR_AXIS = 1; // left y axis
        // const int RIGHT_CLIMBER_AXIS = 3; // right y axis
    }

}
