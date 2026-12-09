#include "map_sim/sim_sensors.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace mapsim {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double angle) {
    while (angle > kPi) angle -= 2.0 * kPi;
    while (angle < -kPi) angle += 2.0 * kPi;
    return angle;
}

double degToRad(double deg) {
    return deg * kPi / 180.0;
}

} // namespace

SimSensorSource::SimSensorSource(const SimConfig& config, World world)
    : config_(config), world_(std::move(world)), rng_(config.seed) {}

int SimSensorSource::totalFrames() const {
    return static_cast<int>(std::round(config_.duration_sec * config_.map_hz));
}

double SimSensorSource::timeSec() const {
    return static_cast<double>(frame_index_) / config_.map_hz;
}

mapcore::Pose2D SimSensorSource::groundTruthPose(double time_sec) const {
    // 平台沿 +x 匀速直线运动，速度 5 m/s。
    mapcore::Pose2D pose;
    pose.x = 5.0 * time_sec;
    pose.y = 0.0;
    pose.yaw = 0.0;
    return pose;
}

double SimSensorSource::gaussian(double sigma) {
    if (sigma <= 0.0) {
        return 0.0;
    }
    std::normal_distribution<double> dist(0.0, sigma);
    return dist(rng_);
}

PoseSample SimSensorSource::simulateIns(double time_sec) {
    PoseSample sample;
    sample.stamp_ns = static_cast<uint64_t>(std::llround(time_sec * 1.0e9));

    const mapcore::Pose2D truth = groundTruthPose(time_sec);
    mapcore::Pose2D estimated = truth;

    // GNSS 失锁区间：INS 递推产生缓慢漂移，并标记为非地理配准。
    double outage_time = 0.0;
    const bool in_outage =
        config_.gnss_outage &&
        time_sec >= config_.outage_start_sec &&
        time_sec <= config_.outage_end_sec;
    if (in_outage) {
        outage_time = time_sec - config_.outage_start_sec;
    }

    estimated.x += 0.15 * outage_time;
    estimated.y += 0.05 * outage_time;
    estimated.yaw += degToRad(0.02 * outage_time);

    estimated.x += gaussian(config_.pose_sigma_xy);
    estimated.y += gaussian(config_.pose_sigma_xy);
    estimated.yaw += degToRad(gaussian(config_.pose_sigma_yaw_deg));

    sample.pose = estimated;
    sample.geo_referenced = !in_outage;
    sample.sigma_xy = config_.pose_sigma_xy + (in_outage ? 0.3 + 0.1 * outage_time : 0.0);
    sample.sigma_yaw_deg =
        config_.pose_sigma_yaw_deg + (in_outage ? 0.05 * outage_time : 0.0);
    return sample;
}

void SimSensorSource::appendLidar(mapcore::SensorFrame* frame,
                                   const mapcore::Pose2D& true_pose,
                                   const mapcore::Pose2D& estimated_pose) {
    const int ray_count = std::max(1, config_.lidar_rays);
    const double max_range = config_.lidar_max_range;
    frame->returns.clear();
    frame->returns.reserve(static_cast<std::size_t>(ray_count));

    const double delta_yaw = estimated_pose.yaw - true_pose.yaw;
    const double cos_dy = std::cos(delta_yaw);
    const double sin_dy = std::sin(delta_yaw);

    std::uniform_real_distribution<double> unit(0.0, 1.0);

    for (int i = 0; i < ray_count; ++i) {
        const double bearing =
            true_pose.yaw + 2.0 * kPi * i / ray_count +
            degToRad(gaussian(config_.bearing_sigma_deg));
        const double dir_x = std::cos(bearing);
        const double dir_y = std::sin(bearing);

        double hit_range = 0.0;
        const Box* box = nearestBox(true_pose, dir_x, dir_y, world_.static_boxes,
                                    max_range, &hit_range);
        const bool hit = box != nullptr;

        // 回波丢失：直接丢弃该射线，不能当成自由射线。
        if (hit && unit(rng_) < config_.dropout_prob) {
            continue;
        }

        const double range = hit
            ? std::max(0.0, hit_range + gaussian(config_.range_sigma))
            : max_range;

        const double endpoint_x = true_pose.x + dir_x * range;
        const double endpoint_y = true_pose.y + dir_y * range;

        // 用估计位姿把真实观测变换到地图坐标，模拟位姿误差对地图的影响。
        const double dx = endpoint_x - true_pose.x;
        const double dy = endpoint_y - true_pose.y;

        mapcore::RayReturn ret;
        ret.x = estimated_pose.x + cos_dy * dx - sin_dy * dy;
        ret.y = estimated_pose.y + sin_dy * dx + cos_dy * dy;
        ret.z = hit ? box->z : 0.0;
        ret.hit = hit;
        ret.semantic = hit ? box->semantic : 0u;
        frame->returns.push_back(ret);
    }
}

void SimSensorSource::appendDetections(
    std::vector<mapcore::TargetObservation>* detections,
    const mapcore::Pose2D& true_pose,
    const mapcore::Pose2D& estimated_pose,
    double time_sec) {
    const double half_fov = degToRad(config_.camera_fov_deg) * 0.5;
    const double delta_yaw = estimated_pose.yaw - true_pose.yaw;
    const double cos_dy = std::cos(delta_yaw);
    const double sin_dy = std::sin(delta_yaw);

    for (const auto& target : world_.moving_targets) {
        double target_x = 0.0;
        double target_y = 0.0;
        world_.targetAt(target, time_sec, &target_x, &target_y);

        const double dx = target_x - true_pose.x;
        const double dy = target_y - true_pose.y;
        const double range = std::sqrt(dx * dx + dy * dy);
        if (range > config_.detection_max_range) {
            continue;
        }

        const double bearing = std::atan2(dy, dx);
        if (std::abs(wrapAngle(bearing - true_pose.yaw)) > half_fov) {
            continue;
        }

        const double sigma =
            config_.detection_sigma_base +
            config_.detection_sigma_per_km * range / 1000.0;

        mapcore::TargetObservation obs;
        obs.stamp_ns = static_cast<uint64_t>(std::llround(time_sec * 1.0e9));
        obs.track_id = target.id;
        obs.cls = target.cls;
        obs.x = estimated_pose.x + cos_dy * dx - sin_dy * dy +
                gaussian(sigma);
        obs.y = estimated_pose.y + sin_dy * dx + cos_dy * dy +
                gaussian(sigma);
        obs.z = target.z;
        obs.cov_xx = sigma * sigma;
        obs.cov_yy = sigma * sigma;
        obs.cov_xy = 0.0;
        obs.confidence =
            0.82f + static_cast<float>(std::uniform_real_distribution<double>(0.0, 0.12)(rng_));
        obs.source = (frame_index_ % 4 < 2) ? 1u : 2u; // 可见光/红外交替
        detections->push_back(obs);
    }
}

bool SimSensorSource::next(SimSample* out) {
    if (frame_index_ >= totalFrames()) {
        return false;
    }

    const double time_sec = this->timeSec();
    PoseSample ins = simulateIns(time_sec);
    const mapcore::Pose2D truth = groundTruthPose(time_sec);

    SimSample sample;
    sample.ins = ins;
    sample.lidar.stamp_ns = ins.stamp_ns;
    sample.lidar.pose = ins.pose;
    sample.lidar.sensor_id = 1;

    appendLidar(&sample.lidar, truth, ins.pose);

    const int detection_every = std::max(
        1, static_cast<int>(std::round(config_.map_hz / config_.detection_hz)));
    if (frame_index_ % detection_every == 0) {
        appendDetections(&sample.detections, truth, ins.pose, time_sec);
    }

    ++frame_index_;
    if (out) {
        *out = std::move(sample);
    }
    return true;
}

} // namespace mapsim
