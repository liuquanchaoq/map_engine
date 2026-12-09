#include "map_sim/sim_world.h"

#include <algorithm>
#include <cmath>

namespace mapsim {

namespace {

constexpr uint8_t kSemBuilding = 1u << 0;

} // namespace

World World::urban() {
    World world;
    // 静态障碍全部避开 y=0 的行驶走廊，避免平台“穿墙”。
    world.static_boxes = {
        {20.0, 30.0, 15.0, 35.0, 8.0, kSemBuilding},
        {60.0, 80.0, -60.0, -30.0, 15.0, kSemBuilding},
        {120.0, 130.0, 40.0, 80.0, 10.0, kSemBuilding},
        {500.0, 520.0, 100.0, 140.0, 20.0, kSemBuilding},
        {1000.0, 1030.0, -300.0, -250.0, 30.0, kSemBuilding},
        {2000.0, 2030.0, -200.0, -150.0, 40.0, kSemBuilding},
        {4800.0, 4850.0, 300.0, 350.0, 60.0, kSemBuilding},
    };

    world.moving_targets = {
        {101, 1, 300.0, 50.0, 2.0, 12.0, 0.0},   // 车辆，向东
        {102, 2, 100.0, -20.0, 1.7, 0.5, 0.8},   // 人员，慢速移动
        {103, 1, 2000.0, 200.0, 2.5, -15.0, 0.0},// 车辆，向西
        {104, 1, 4800.0, 300.0, 2.5, 0.0, -6.0}, // 远场车辆
    };
    return world;
}

void World::targetAt(const MovingTarget& target, double time_sec,
                     double* x, double* y) const {
    if (x) {
        *x = target.x0 + target.vx * time_sec;
    }
    if (y) {
        *y = target.y0 + target.vy * time_sec;
    }
}

bool rayBoxT(const mapcore::Pose2D& pose, double dir_x, double dir_y,
             const Box& box, double max_range, double* t_out) {
    double tmin = 0.0;
    double tmax = max_range;

    if (std::abs(dir_x) < 1e-9) {
        if (pose.x < box.x0 || pose.x > box.x1) return false;
    } else {
        double t1 = (box.x0 - pose.x) / dir_x;
        double t2 = (box.x1 - pose.x) / dir_x;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }

    if (std::abs(dir_y) < 1e-9) {
        if (pose.y < box.y0 || pose.y > box.y1) return false;
    } else {
        double t1 = (box.y0 - pose.y) / dir_y;
        double t2 = (box.y1 - pose.y) / dir_y;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }

    if (tmin > tmax || tmin <= 1e-6) {
        return false;
    }
    *t_out = tmin;
    return true;
}

const Box* nearestBox(const mapcore::Pose2D& pose, double dir_x, double dir_y,
                      const std::vector<Box>& boxes, double max_range,
                      double* t_out) {
    const Box* best = nullptr;
    double best_t = max_range;
    for (const auto& box : boxes) {
        double t = 0.0;
        if (rayBoxT(pose, dir_x, dir_y, box, max_range, &t) && t < best_t) {
            best_t = t;
            best = &box;
        }
    }
    if (best) {
        *t_out = best_t;
    }
    return best;
}

} // namespace mapsim
