#include "subsystems/Vision/VisionReader.h"

#include <iostream>

/**
 * @brief Construct a new April Tag 2D Vision Camera
 *
 * @param p_cameraHeadingOffset heading offset in degrees
 * @param p_cameraPitchOffset pitch offset in degrees
 * @param p_cameraName name of photon camera
 */
VisionReader::VisionReader(const double p_cameraHeadingOffset, const double p_cameraPitchOffset, std::string p_cameraName)
{
    m_cameraName = p_cameraName;
    m_cameraHeadingOffset = p_cameraHeadingOffset;
    m_cameraPitchOffset = p_cameraPitchOffset;

    m_camera = new photon::PhotonCamera(p_cameraName);

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_visionReaderTable = ntInstance.GetTable("Vision/" + m_cameraName);

    LocalReset();
}

/**
 * @brief Set the target for the camera to filter apriltags. Must be called before analyze
 *
 * @param p_target either speaker, amp, or trap
 */
void VisionReader::SetTarget(Target p_target)
{
    auto alliance = frc::DriverStation::GetAlliance().value_or(Constants::DEFAULT_ALLIANCE);
    // lookup the target and figure out which ID it is
    // if (alliance == frc::DriverStation::Alliance::kRed)
    // {
    //     switch (p_target)
    //     {
    //     case kReefTags:
    //         m_targetFIDs = {6, 7, 8, 9, 10, 11, 17, 18, 19, 20, 21, 22};
    //         // printf("set reef mode || ");
    //         break;
    //     case kProcessorTag:
    //         m_targetFIDs = {3, 16};
    //         break;
    //     case kBargeTags:
    //         m_targetFIDs = {4, 14, 5, 15};
    //         break;
    //     case kCoralStationTags:
    //         m_targetFIDs = {1, 2, 12, 13};
    //         break;
    //     case kBargeAndCoralStationTags:
    //         m_targetFIDs = {1, 2, 4, 14, 12, 13, 5, 15};
    //         break;
    //     }
    // }
    // else
    // {
    //     switch (p_target)
    //     {
    //     case kReefTags:
    //         m_targetFIDs = {17, 18, 19, 20, 21, 22};
    //         break;
    //     case kProcessorTag:
    //         m_targetFIDs = {16};
    //         break;
    //     case kBargeTags:
    //         m_targetFIDs = {5, 15};
    //         break;
    //     case kCoralStationTags:
    //         m_targetFIDs = {12, 13};
    //         break;
    //     case kBargeAndCoralStationTags:
    //         m_targetFIDs = {12, 13, 5, 15};
    //         break;
    //     }
    // }
    switch (p_target)
        {
        case kReefTags:
            m_targetFIDs = {6, 7, 8, 9, 10, 11, 17, 18, 19, 20, 21, 22};
            // printf("set reef mode || ");
            break;
        case kProcessorTag:
            m_targetFIDs = {3, 16};
            break;
        case kBargeTags:
            m_targetFIDs = {4, 14, 5, 15};
            break;
        case kCoralStationTags:
            m_targetFIDs = {1, 2, 12, 13};
            break;
        case kBargeAndCoralStationTags:
            m_targetFIDs = {1, 2, 4, 14, 12, 13, 5, 15};
            break;
        }
}

/**
 * @brief Analyze the camera's latest result and update the vision update
 *
 */
void VisionReader::Analyze()
{
    std::span<const photon::PhotonTrackedTarget> targets;
    photon::PhotonPipelineResult result = m_camera->GetLatestResult();

    m_latency = result.GetLatency();
    units::second_t timestamp = result.GetTimestamp();
    bool hasTarget = result.HasTargets();

    if (!hasTarget) // guard clause for no targets found by camera
    {
        m_visionUpdate = Vision2DUpdate{0.0, 0.0, 0.0, 0.0, false, 0};
        return;
    }

    targets = result.GetTargets();

    bool l_targetFound = false;
    photon::PhotonTrackedTarget l_selectedTarget;

    if (m_targetFIDs.size() == 1)
    {
        for (photon::PhotonTrackedTarget t : targets)
        {
            if (t.GetFiducialId() == m_targetFIDs[0])
            {
                l_selectedTarget = t;
                l_targetFound = true;
                break;
            }
        }
    }
    else if (!m_targetFIDs.empty())
    {
        // logic to find the closest target-the one with the largest area
        double maxArea = 0.0;
        for (photon::PhotonTrackedTarget t : targets)
        {
            if (std::find(m_targetFIDs.begin(), m_targetFIDs.end(), t.GetFiducialId()) != m_targetFIDs.end())
            {
                if (t.GetArea() > maxArea)
                {
                    l_selectedTarget = t;
                    maxArea = t.GetArea();
                    l_targetFound = true;
                }
            }
        }
    }
    if (!l_targetFound)
    {
        // Short-circut logic as target is not found
        m_visionUpdate = Vision2DUpdate{0.0, 0.0, 0.0, 0.0, false, 0};
        return;
    }
    frc::Transform3d cameraToTargetPose = l_selectedTarget.GetBestCameraToTarget();
    frc::Translation3d Translation = cameraToTargetPose.Translation();
    frc::Rotation3d Rotation = cameraToTargetPose.Rotation();

    // get 3d pose values from the tag
    double xCAM = Translation.X().value() * METERS2INCHES * -1.0; // x offset from tag is negative
    double yCAM = Translation.Y().value() * METERS2INCHES;
    double yawTAG = MathUtil::Wrap((Rotation.Z().value() * RAD2DEG) + 180.0);
    double yawCAM = l_selectedTarget.GetYaw();
    m_distToTarget = sqrt(xCAM * xCAM + yCAM * yCAM);

    // update the vision update
    m_visionUpdate = Vision2DUpdate{yawCAM, yawTAG, xCAM, yCAM, hasTarget, l_selectedTarget.GetFiducialId()};
}

/**
 * @brief Update the dashboard with the latest vision update
 *
 */
void VisionReader::UpdateDash()
{
    m_visionReaderTable->PutNumber("pipeline latency", m_latency.value());
    m_visionReaderTable->PutBoolean("HasTarget", m_visionUpdate.hasTarget);
    m_visionReaderTable->PutNumber("TargetFID", m_visionUpdate.fiducialId);
    m_visionReaderTable->PutNumber("BearingTAG", m_visionUpdate.yawTAG);
    // m_visionReaderTable->PutNumber("Dist2Target", m_distToTarget);
}
/**
 * @brief Reset the camera's pipeline index and latency. Create default vision update
 *
 */
void VisionReader::LocalReset()
{
    m_camera->SetPipelineIndex(2);
    m_latency = units::time::second_t{0};
    m_visionUpdate = Vision2DUpdate{0.0, 0.0, 0.0, 0.0, false, 0};
    m_distToTarget = 0.0;
}