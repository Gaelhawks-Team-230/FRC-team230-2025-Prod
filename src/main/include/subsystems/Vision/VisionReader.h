#pragma once

#include <photon/PhotonCamera.h>
#include <photon/targeting/PhotonPipelineResult.h>
#include <photon/targeting/PhotonTrackedTarget.h>
#include <frc/geometry/Transform3d.h>
#include <frc/geometry/Translation3d.h>
#include <frc/geometry/Rotation3d.h>

#include "frc/smartdashboard/SmartDashboard.h"

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "util/MathUtil.h"

#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

const double METERS2INCHES = 39.3701;
const double RAD2DEG = 180.0 / M_PI;
const double DEG2RAD = M_PI / 180.0;

struct Vision2DUpdate
{
    double yawCAM;
    double yawTAG;
    double xCAM;
    double yCAM;
    bool hasTarget;
    int fiducialId;
};

typedef enum
{
    kReefTags = 0,
    kProcessorTag = 1,
    kBargeTags = 2,
    kCoralStationTags = 3,
    kBargeAndCoralStationTags = 4
} Target;

class VisionReader : public Subsystem
{
public:
    VisionReader(const double p_cameraHeadingOffset, const double p_cameraPitchOffset, std::string p_cameraName);
    void LocalReset() override;
    void Analyze() override;
    void UpdateDash() override;
    void Stop() override{};
    void Periodic() override{};

    void SetTarget(Target p_target);
    Vision2DUpdate GetVisionUpdate() { return m_visionUpdate; };

private:

    std::shared_ptr<nt::NetworkTable> m_visionReaderTable;

    double m_distToTarget;

    std::string m_cameraName;
    double m_cameraHeadingOffset;
    double m_cameraPitchOffset;

    photon::PhotonCamera *m_camera;

    std::vector<int> m_targetFIDs;
    units::second_t m_latency{0_s};
    Vision2DUpdate m_visionUpdate;
};