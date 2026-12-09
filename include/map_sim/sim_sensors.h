#ifndef MAP_SIM_SENSORS_H
#define MAP_SIM_SENSORS_H

#include "map_core/targets.h"
#include "map_core/types.h"
#include "map_sim/sim_world.h"

#include <random>
#include <vector>

namespace mapsim {

struct SimConfig {
    double duration_sec = 40.0;
    double map_hz = 10.0;
    int    lidar_rays = 240;
    double lidar_max_range = 80.0;
    double range_sigma = 0.03;
    double bearing_sigma_deg = 0.15;
    double dropout_prob = 0.02;

    double pose_sigma_xy = 0.05;
    double pose_sigma_yaw_deg = 0.03;
    bool   gnss_outage = true;
    double outage_start_sec = 18.0;
    double outage_end_sec = 26.0;

    double detection_hz = 5.0;
    double camera_fov_deg = 60.0;
    double detection_max_range = 5000.0;
    double detection_sigma_base = 1.0;
    double detection_sigma_per_km = 3.0;

    int seed = 20261106;
};

struct PoseSample {
    uint64_t stamp_ns = 0;
    mapcore::Pose2D pose;
    bool geo_referenced = true;
    double sigma_xy = 0.0;
    double sigma_yaw_deg = 0.0;
};

struct SimSample {
    mapcore::SensorFrame lidar;
    std::vector<mapcore::TargetObservation> detections;
    PoseSample ins;
};

// 全模拟传感器源：LiDAR、GNSS/INS、可见光/红外目标检测。
// 后续替换真实传感器时，只需实现同样的 next() 接口。
class SimSensorSource {
public:
    SimSensorSource(const SimConfig& config, World world);

    bool next(SimSample* out);

    const World& world() const { return world_; }
    const SimConfig& config() const { return config_; }

    int frameIndex() const { return frame_index_; }
    int totalFrames() const;
    double timeSec() const;
    mapcore::Pose2D groundTruthPose(double time_sec) const;

private:
    double gaussian(double sigma);
    PoseSample simulateIns(double time_sec);
    void appendLidar(mapcore::SensorFrame* frame,
                     const mapcore::Pose2D& true_pose,
                     const mapcore::Pose2D& estimated_pose);
    void appendDetections(std::vector<mapcore::TargetObservation>* detections,
                          const mapcore::Pose2D& true_pose,
                          const mapcore::Pose2D& estimated_pose,
                          double time_sec);

    SimConfig config_;
    World world_;
    int frame_index_ = 0;
    std::mt19937 rng_;
};

} // namespace mapsim

#endif // MAP_SIM_SENSORS_H
