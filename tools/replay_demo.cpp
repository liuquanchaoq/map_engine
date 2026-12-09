#include "map_core/scheduler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace mapcore;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint8_t kSemBuilding = 1u << 0;
constexpr uint8_t kSemVehicle  = 1u << 1;

struct Box {
    double x0, x1, y0, y1, z;
    uint8_t semantic;
};

// 2D 射线与轴对齐矩形求交，返回进入矩形的参数 t。
bool rayBoxT(const Pose2D& pose, double dx, double dy, const Box& box,
             double max_range, double* t_out) {
    double tmin = 0.0;
    double tmax = max_range;

    if (std::abs(dx) < 1e-9) {
        if (pose.x < box.x0 || pose.x > box.x1) return false;
    } else {
        double t1 = (box.x0 - pose.x) / dx;
        double t2 = (box.x1 - pose.x) / dx;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }

    if (std::abs(dy) < 1e-9) {
        if (pose.y < box.y0 || pose.y > box.y1) return false;
    } else {
        double t1 = (box.y0 - pose.y) / dy;
        double t2 = (box.y1 - pose.y) / dy;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
    }

    if (tmin > tmax || tmin <= 1e-6) return false;
    *t_out = tmin;
    return true;
}

const Box* nearestBox(const Pose2D& pose, double dx, double dy,
                      const std::vector<Box>& boxes, double max_range,
                      double* t_out) {
    const Box* best_box = nullptr;
    double best_t = max_range;
    for (const auto& box : boxes) {
        double t = 0.0;
        if (rayBoxT(pose, dx, dy, box, max_range, &t) && t < best_t) {
            best_t = t;
            best_box = &box;
        }
    }
    if (best_box) {
        *t_out = best_t;
    }
    return best_box;
}

std::vector<Box> buildWorld() {
    return {
        // 近场建筑/围墙
        {20.0, 30.0, -10.0, 10.0, 8.0, kSemBuilding},
        {60.0, 80.0, 30.0, 60.0, 15.0, kSemBuilding},
        {120.0, 130.0, -80.0, -40.0, 10.0, kSemBuilding},
        {40.0, 45.0, 18.0, 23.0, 2.0, kSemVehicle},
        // 中场
        {500.0, 520.0, 100.0, 140.0, 20.0, kSemBuilding},
        {1000.0, 1030.0, -300.0, -250.0, 30.0, kSemBuilding},
        // 远场
        {2000.0, 2030.0, -200.0, -150.0, 40.0, kSemBuilding},
        {4800.0, 4850.0, 300.0, 350.0, 60.0, kSemBuilding},
    };
}

SensorFrame makeNearFrame(double t_sec, const Pose2D& pose,
                          const std::vector<Box>& boxes) {
    SensorFrame frame;
    frame.stamp_ns = static_cast<uint64_t>(t_sec * 1.0e9);
    frame.pose = pose;
    frame.sensor_id = 1;

    const int ray_count = 240;
    const double max_range = 80.0;
    frame.returns.reserve(static_cast<std::size_t>(ray_count));

    for (int i = 0; i < ray_count; ++i) {
        const double bearing = pose.yaw + 2.0 * kPi * i / ray_count;
        const double dx = std::cos(bearing);
        const double dy = std::sin(bearing);

        double t = 0.0;
        const Box* box = nearestBox(pose, dx, dy, boxes, max_range, &t);

        RayReturn ret;
        if (box) {
            ret.x = pose.x + dx * t;
            ret.y = pose.y + dy * t;
            ret.z = box->z;
            ret.hit = true;
            ret.semantic = box->semantic;
        } else {
            ret.x = pose.x + dx * max_range;
            ret.y = pose.y + dy * max_range;
            ret.z = 0.0;
            ret.hit = false;
        }
        frame.returns.push_back(ret);
    }
    return frame;
}

// 远场稀疏观测：对 200 m 以外的目标逐个指向观测，模拟远距离目标/DEM 控制点，
// 避免把 5 km 的未知区域全部标成自由。
void appendFarReturns(SensorFrame* frame, const std::vector<Box>& boxes) {
    const double max_range = 5000.0;
    for (const auto& box : boxes) {
        const double cx = (box.x0 + box.x1) * 0.5;
        const double cy = (box.y0 + box.y1) * 0.5;
        const double dx = cx - frame->pose.x;
        const double dy = cy - frame->pose.y;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist < 200.0) {
            continue;
        }

        const double ux = dx / dist;
        const double uy = dy / dist;

        // 远场模拟的是“目标位置观测”而不是穿透遮挡的激光回波，
        // 因此直接对目标自身求交，不再用最近的近场障碍做遮挡判断。
        double t = 0.0;
        if (!rayBoxT(frame->pose, ux, uy, box, max_range, &t) || t < 200.0) {
            continue;
        }

        RayReturn ret;
        ret.x = frame->pose.x + ux * t;
        ret.y = frame->pose.y + uy * t;
        ret.z = box.z;
        ret.hit = true;
        ret.semantic = box.semantic;
        frame->returns.push_back(ret);
    }
}

bool exportPgm(const TilePyramid& pyramid, int level,
               double origin_x, double origin_y, int width, int height,
               const std::string& path) {
    const double res = levelResolution(level);
    std::vector<uint8_t> pixels(static_cast<std::size_t>(width) * height, 128);

    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const double x = origin_x + (col + 0.5) * res;
            const double y = origin_y + (height - 1 - row + 0.5) * res;
            const CellValue value = pyramid.query(level, x, y, Layer::Occupancy);
            uint8_t gray = 128; // 未知
            if (value.valid) {
                if (value.value >= 0.65) {
                    gray = 0;     // 占据
                } else if (value.value <= 0.35) {
                    gray = 255;   // 自由
                } else {
                    gray = 190;   // 不确定
                }
            }
            pixels[static_cast<std::size_t>(row) * width + col] = gray;
        }
    }

    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    out << "P5\n" << width << " " << height << "\n255\n";
    out.write(reinterpret_cast<const char*>(pixels.data()),
              static_cast<std::streamsize>(pixels.size()));
    return static_cast<bool>(out);
}

// 在查询点附近找第一个占据 cell，避免因射线端点落在 cell 边界而查不到。
bool findOccupiedNear(const TilePyramid& pyramid, int level,
                      double x, double y, int radius_cells,
                      double* out_x, double* out_y, double* out_prob) {
    const double res = levelResolution(level);
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
            const double px = x + dx * res;
            const double py = y + dy * res;
            const CellValue v = pyramid.query(level, px, py, Layer::Occupancy);
            if (v.valid && v.value >= 0.65) {
                *out_x = px;
                *out_y = py;
                *out_prob = v.value;
                return true;
            }
        }
    }
    return false;
}

void printQuery(const char* label, const TilePyramid& pyramid, int level,
                double x, double y, Layer layer) {
    const CellValue v = pyramid.query(level, x, y, layer);
    std::cout << "  " << label << " L" << level << " (" << x << ", " << y
              << ") " << layerName(layer) << ": ";
    if (v.valid) {
        std::cout << v.value;
    } else {
        std::cout << "invalid";
    }
    std::cout << "\n";
}

} // namespace

int main() {
    std::cout << std::fixed << std::setprecision(3);

    EngineConfig config;
    config.publish_hz = 1.0;
    MapEngine engine(config);

    const std::vector<Box> world = buildWorld();

    const double duration_sec = 40.0;
    const double sensor_hz = 10.0;
    const double speed_mps = 5.0;
    const int total_frames = static_cast<int>(duration_sec * sensor_hz);

    std::size_t total_rays = 0;
    std::size_t total_cell_updates = 0;
    std::size_t total_occupied = 0;
    std::size_t total_dirty = 0;

    int publish_count = 0;
    double max_ingest_ms = 0.0;
    double sum_ingest_ms = 0.0;
    double max_publish_ms = 0.0;

    std::cout << "=== map_core prototype: synthetic 10 km world ===\n";
    std::cout << "duration=" << duration_sec << " s, sensor=" << sensor_hz
              << " Hz, publish=" << config.publish_hz << " Hz\n";

    for (int frame_index = 0; frame_index < total_frames; ++frame_index) {
        const double t = static_cast<double>(frame_index) / sensor_hz;
        Pose2D pose;
        pose.x = speed_mps * t;
        pose.y = 0.0;
        pose.yaw = 0.0;

        SensorFrame frame = makeNearFrame(t, pose, world);
        if (frame_index % 10 == 0) {
            appendFarReturns(&frame, world);
        }

        const auto ingest_begin = std::chrono::steady_clock::now();
        const FrameStats stats = engine.ingest(frame);
        const auto ingest_end = std::chrono::steady_clock::now();
        const double ingest_ms =
            std::chrono::duration<double, std::milli>(ingest_end - ingest_begin).count();
        max_ingest_ms = std::max(max_ingest_ms, ingest_ms);
        sum_ingest_ms += ingest_ms;

        total_rays += stats.rays;
        total_cell_updates += stats.cell_updates;
        total_occupied += stats.occupied_updates;
        total_dirty += stats.dirty_tiles;

        if (frame_index % 10 == 0) {
            const uint64_t now_ns =
                static_cast<uint64_t>(t * 1.0e9);
            MapSnapshot snapshot;
            const auto publish_begin = std::chrono::steady_clock::now();
            if (engine.tick(now_ns, &snapshot)) {
                const auto publish_end = std::chrono::steady_clock::now();
                const double publish_ms =
                    std::chrono::duration<double, std::milli>(publish_end - publish_begin).count();
                max_publish_ms = std::max(max_publish_ms, publish_ms);
                ++publish_count;
                std::cout << "  publish #" << snapshot.id
                          << "  t=" << t << "s"
                          << "  changed_tiles=" << snapshot.changed_tiles
                          << "  total_tiles=" << snapshot.total_tiles
                          << "  bytes=" << snapshot.total_bytes
                          << "  publish_ms=" << publish_ms << "\n";
            }
        }
    }

    std::cout << "\n=== metrics ===\n";
    std::cout << "frames=" << total_frames
              << "  rays=" << total_rays
              << "  cell_updates=" << total_cell_updates
              << "  occupied_updates=" << total_occupied
              << "  dirty_marks=" << total_dirty << "\n";
    std::cout << "ingest_ms avg=" << (sum_ingest_ms / total_frames)
              << "  max=" << max_ingest_ms
              << "  publish_max_ms=" << max_publish_ms
              << "  publishes=" << publish_count << "\n";
    std::cout << "tiles total=" << engine.pyramid().tileCount()
              << "  bytes=" << engine.pyramid().allocatedBytes()
              << "  (" << (engine.pyramid().allocatedBytes() / 1024.0 / 1024.0)
              << " MiB)\n";

    for (int level = 0; level < kLevelCount; ++level) {
        std::cout << "  L" << level << " res=" << levelResolution(level)
                  << "m tiles=" << engine.pyramid().tileCount(level) << "\n";
    }

    std::cout << "\n=== queries ===\n";
    double qx = 0.0, qy = 0.0, qp = 0.0;
    if (findOccupiedNear(engine.pyramid(), 0, 20.0, 0.0, 20, &qx, &qy, &qp)) {
        std::cout << "  near obstacle L0 at (" << qx << ", " << qy
                  << ") p=" << qp << "\n";
        printQuery("elevation", engine.pyramid(), 0, qx, qy, Layer::Elevation);
        printQuery("semantic", engine.pyramid(), 0, qx, qy, Layer::Semantic);
    } else {
        std::cout << "  near obstacle L0: not found\n";
    }

    if (findOccupiedNear(engine.pyramid(), 6, 4825.0, 325.0, 30, &qx, &qy, &qp)) {
        std::cout << "  far landmark L6 at (" << qx << ", " << qy
                  << ") p=" << qp << "\n";
        printQuery("elevation", engine.pyramid(), 6, qx, qy, Layer::Elevation);
        printQuery("coverage", engine.pyramid(), 6, qx, qy, Layer::Coverage);
    } else {
        std::cout << "  far landmark L6: not found\n";
    }

    if (findOccupiedNear(engine.pyramid(), 0, 42.5, 20.5, 60, &qx, &qy, &qp)) {
        std::cout << "  vehicle L0 at (" << qx << ", " << qy
                  << ") p=" << qp << "\n";
        printQuery("vehicle semantic", engine.pyramid(), 0, qx, qy, Layer::Semantic);
    } else {
        std::cout << "  vehicle L0: not found\n";
    }

    const std::string near_pgm = "build/map_L2.pgm";
    const std::string far_pgm = "build/map_L6.pgm";
    const double near_res = levelResolution(2);
    const int near_w = static_cast<int>(260.0 / near_res);
    const int near_h = static_cast<int>(120.0 / near_res);
    const double far_res = levelResolution(6);
    const int far_w = static_cast<int>(6400.0 / far_res);
    const int far_h = static_cast<int>(4800.0 / far_res);

    const bool ok_near = exportPgm(engine.pyramid(), 2, -20.0, -60.0,
                                   near_w, near_h, near_pgm);
    const bool ok_far = exportPgm(engine.pyramid(), 6, -1000.0, -1000.0,
                                  far_w, far_h, far_pgm);

    std::cout << "\n=== exports ===\n";
    std::cout << "  " << near_pgm << " (" << near_w << "x" << near_h << ") "
              << (ok_near ? "ok" : "failed") << "\n";
    std::cout << "  " << far_pgm << " (" << far_w << "x" << far_h << ") "
              << (ok_far ? "ok" : "failed") << "\n";
    return 0;
}
