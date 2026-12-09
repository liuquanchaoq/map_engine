#include "map_io/clf_loader.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace mapio {

namespace {

constexpr double kPi = 3.14159265358979323846;

} // namespace

ClfDataset loadClf(const std::string& path) {
    ClfDataset dataset;

    std::ifstream input(path);
    if (!input) {
        dataset.error = "无法打开文件: " + path;
        return dataset;
    }

    dataset.frames.reserve(4096);

    bool have_bounds = false;
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty()) {
            continue;
        }
        std::istringstream stream(line);
        std::string tag;
        stream >> tag;
        if (tag != "FLASER") {
            continue;
        }

        int count = 0;
        if (!(stream >> count) || count <= 0 || count > 4096) {
            continue;
        }

        std::vector<double> ranges(static_cast<std::size_t>(count), 0.0);
        bool ranges_ok = true;
        for (int i = 0; i < count; ++i) {
            if (!(stream >> ranges[i])) {
                ranges_ok = false;
                break;
            }
        }
        if (!ranges_ok) {
            continue;
        }

        std::vector<double> rest;
        double value = 0.0;
        while (stream >> value) {
            rest.push_back(value);
        }
        if (rest.size() < 3) {
            continue;
        }

        mapcore::Pose2D pose;
        pose.x = rest[0];
        pose.y = rest[1];
        pose.yaw = rest[2];

        double stamp_sec = static_cast<double>(dataset.frames.size()) / 10.0;
        if (rest.size() >= 7) {
            stamp_sec = rest[6];
        } else if (rest.size() >= 4) {
            stamp_sec = rest[3];
        }

        mapcore::SensorFrame frame;
        frame.stamp_ns = static_cast<uint64_t>(std::llround(stamp_sec * 1.0e9));
        frame.pose = pose;
        frame.sensor_id = 1;

        const double angle_min = -kPi * 0.5;
        const double angle_step = count > 1
            ? kPi / static_cast<double>(count - 1)
            : 0.0;

        for (int i = 0; i < count; ++i) {
            const double range = ranges[i];
            // SICK LMS 的 49.5–50 m 通常表示“无回波”。
            // 如果当作有效观测，会把建筑外部刷成一个 50 m 自由圆盘，掩盖真实墙体。
            if (!std::isfinite(range) || range <= 0.01 || range >= 49.5) {
                continue;
            }
            const double angle = pose.yaw + angle_min + i * angle_step;
            mapcore::RayReturn ret;
            ret.x = pose.x + range * std::cos(angle);
            ret.y = pose.y + range * std::sin(angle);
            ret.z = 0.0;
            ret.hit = true;
            ret.semantic = 0;
            frame.returns.push_back(ret);

            if (!have_bounds) {
                dataset.min_x = dataset.max_x = ret.x;
                dataset.min_y = dataset.max_y = ret.y;
                have_bounds = true;
            } else {
                dataset.min_x = std::min(dataset.min_x, ret.x);
                dataset.max_x = std::max(dataset.max_x, ret.x);
                dataset.min_y = std::min(dataset.min_y, ret.y);
                dataset.max_y = std::max(dataset.max_y, ret.y);
            }
        }

        if (frame.returns.empty()) {
            continue;
        }

        if (!have_bounds) {
            dataset.min_x = dataset.max_x = pose.x;
            dataset.min_y = dataset.max_y = pose.y;
            have_bounds = true;
        } else {
            dataset.min_x = std::min(dataset.min_x, pose.x);
            dataset.max_x = std::max(dataset.max_x, pose.x);
            dataset.min_y = std::min(dataset.min_y, pose.y);
            dataset.max_y = std::max(dataset.max_y, pose.y);
        }

        dataset.frames.push_back(std::move(frame));
    }

    if (dataset.frames.empty()) {
        dataset.error = "文件中没有可解析的 FLASER 扫描: " + path;
        return dataset;
    }

    dataset.ok = true;
    return dataset;
}

} // namespace mapio
