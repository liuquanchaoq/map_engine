#include "map_core/scheduler.h"
#include "map_core/targets.h"
#include "map_sim/sim_prior.h"
#include "map_sim/sim_sensors.h"
#include "map_sim/sim_world.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace mapcore;
using namespace mapsim;

namespace {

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
            uint8_t gray = 128;
            if (value.valid) {
                if (value.value >= 0.55) {
                    gray = 0;
                } else if (value.value <= 0.45) {
                    gray = 255;
                } else {
                    gray = 190;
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

void evaluateStaticRecall(const TilePyramid& pyramid, const World& world) {
    int total = 0;
    int hit = 0;
    std::cout << "  static obstacle recall:\n";
    for (const auto& box : world.static_boxes) {
        const double cx = (box.x0 + box.x1) * 0.5;
        const double cy = (box.y0 + box.y1) * 0.5;
        // 用相对原点的距离选层：近场由 LiDAR 观测，远场由 DEM 先验写入。
        const double distance = std::sqrt(cx * cx + cy * cy);
        const int level = levelForRange(distance);
        const double step = std::max(1.0, levelResolution(level));

        int box_total = 0;
        int box_hit = 0;
        auto check = [&](double x, double y) {
            ++box_total;
            const CellValue v = pyramid.query(level, x, y, Layer::Occupancy);
            if (v.valid && v.value >= 0.65) {
                ++box_hit;
            }
        };

        for (double x = box.x0; x <= box.x1 + 1e-6; x += step) {
            check(x, box.y0);
            check(x, box.y1);
        }
        for (double y = box.y0; y <= box.y1 + 1e-6; y += step) {
            check(box.x0, y);
            check(box.x1, y);
        }

        total += box_total;
        hit += box_hit;
        std::cout << "    box(" << box.x0 << "," << box.y0 << ")"
                  << " dist=" << std::fixed << std::setprecision(0) << distance
                  << " L" << level
                  << " hit=" << box_hit << "/" << box_total << "\n";
    }
    std::cout << "    total=" << hit << "/" << total;
    if (total > 0) {
        std::cout << " (" << std::fixed << std::setprecision(1)
                  << (100.0 * hit / total) << "%)";
    }
    std::cout << "\n";
}

void evaluateFreeSpace(const TilePyramid& pyramid) {
    int total = 0;
    int free_cells = 0;
    for (double x = 0.0; x <= 200.0; x += 5.0) {
        ++total;
        const CellValue v = pyramid.query(0, x, 0.0, Layer::Occupancy);
        if (v.valid && v.value <= 0.35) {
            ++free_cells;
        }
    }
    std::cout << "  corridor free-space: " << free_cells << "/" << total;
    if (total > 0) {
        std::cout << " (" << std::fixed << std::setprecision(1)
                  << (100.0 * free_cells / total) << "%)";
    }
    std::cout << "\n";
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::fixed << std::setprecision(3);

    SimConfig config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration" && i + 1 < argc) {
            config.duration_sec = std::stod(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            config.seed = std::stoi(argv[++i]);
        } else if (arg == "--no-outage") {
            config.gnss_outage = false;
        }
    }

    World world = World::urban();
    SimSensorSource source(config, world);

    EngineConfig engine_config;
    engine_config.publish_hz = 1.0;
    engine_config.updater.clear_footprint = true;
    engine_config.updater.footprint_radius_m = 1.5;
    MapEngine engine(engine_config);
    TargetStore targets;

    const std::size_t prior_boxes = seedDemPrior(engine.pyramid(), world);

    std::size_t total_rays = 0;
    std::size_t total_cell_updates = 0;
    std::size_t total_occupied = 0;
    std::size_t total_dirty = 0;
    std::size_t total_detections = 0;

    int publish_count = 0;
    double max_ingest_ms = 0.0;
    double sum_ingest_ms = 0.0;
    double max_publish_ms = 0.0;

    std::cout << "=== full simulation: LiDAR + INS/GNSS + IR/visible detections ===\n";
    std::cout << "duration=" << config.duration_sec << " s"
              << "  map=" << config.map_hz << " Hz"
              << "  lidar_rays=" << config.lidar_rays
              << "  detection=" << config.detection_hz << " Hz"
              << "  outage=" << (config.gnss_outage ? "yes" : "no")
              << "  seed=" << config.seed << "\n";
    std::cout << "DEM prior seeded boxes=" << prior_boxes << "\n";

    SimSample sample;
    int frame = 0;
    while (source.next(&sample)) {
        const auto ingest_begin = std::chrono::steady_clock::now();
        const FrameStats stats = engine.ingest(sample.lidar);
        const auto ingest_end = std::chrono::steady_clock::now();
        const double ingest_ms =
            std::chrono::duration<double, std::milli>(ingest_end - ingest_begin).count();
        max_ingest_ms = std::max(max_ingest_ms, ingest_ms);
        sum_ingest_ms += ingest_ms;

        total_rays += stats.rays;
        total_cell_updates += stats.cell_updates;
        total_occupied += stats.occupied_updates;
        total_dirty += stats.dirty_tiles;

        for (const auto& det : sample.detections) {
            targets.ingest(det);
            TargetInstance instance;
            if (targets.get(det.track_id, &instance)) {
                rasterizeTarget(engine.pyramid(), sample.ins.pose, instance);
            }
            ++total_detections;
        }

        if (frame % 10 == 0) {
            MapSnapshot snapshot;
            const auto publish_begin = std::chrono::steady_clock::now();
            if (engine.tick(sample.ins.stamp_ns, &snapshot)) {
                const auto publish_end = std::chrono::steady_clock::now();
                const double publish_ms =
                    std::chrono::duration<double, std::milli>(publish_end - publish_begin).count();
                max_publish_ms = std::max(max_publish_ms, publish_ms);
                ++publish_count;
                std::cout << "  publish #" << snapshot.id
                          << "  t=" << source.timeSec() - 1.0 / config.map_hz << "s"
                          << "  changed=" << snapshot.changed_tiles
                          << "  tiles=" << snapshot.total_tiles
                          << "  bytes=" << snapshot.total_bytes
                          << "  targets=" << targets.size()
                          << "  geo=" << (sample.ins.geo_referenced ? "REF" : "DEGRADED")
                          << "  publish_ms=" << publish_ms << "\n";
            }
        }
        ++frame;
    }

    const double final_time = source.timeSec();
    const uint64_t final_ns =
        static_cast<uint64_t>(std::llround(final_time * 1.0e9));

    // 动态目标超过 5 s 未更新则删除，避免把过期目标当成当前态势。
    targets.prune(final_ns, 5000000000ull);

    std::cout << "\n=== metrics ===\n";
    std::cout << "frames=" << frame
              << "  rays=" << total_rays
              << "  cell_updates=" << total_cell_updates
              << "  occupied_updates=" << total_occupied
              << "  dirty_marks=" << total_dirty
              << "  detections=" << total_detections << "\n";
    std::cout << "ingest_ms avg=" << (sum_ingest_ms / std::max(1, frame))
              << "  max=" << max_ingest_ms
              << "  publish_max_ms=" << max_publish_ms
              << "  publishes=" << publish_count << "\n";
    std::cout << "tiles=" << engine.pyramid().tileCount()
              << "  bytes=" << engine.pyramid().allocatedBytes()
              << "  (" << (engine.pyramid().allocatedBytes() / 1024.0 / 1024.0)
              << " MiB)\n";
    for (int level = 0; level < kLevelCount; ++level) {
        std::cout << "  L" << level << " res=" << levelResolution(level)
                  << "m tiles=" << engine.pyramid().tileCount(level) << "\n";
    }

    const Pose2D truth_final = source.groundTruthPose(final_time);
    const Pose2D estimated_final = sample.ins.pose;

    std::cout << "\n=== INS / target evaluation ===\n";
    const double ins_position_error = std::sqrt(
        std::pow(estimated_final.x - truth_final.x, 2) +
        std::pow(estimated_final.y - truth_final.y, 2));
    const double ins_yaw_error_deg =
        std::abs(estimated_final.yaw - truth_final.yaw) * 180.0 / 3.14159265358979323846;
    std::cout << "  INS final: pos_err=" << ins_position_error << "m"
              << "  yaw_err=" << ins_yaw_error_deg << "deg"
              << "  geo=" << (sample.ins.geo_referenced ? "REF" : "DEGRADED")
              << "\n";
    std::cout << "  target instances active=" << targets.size() << "\n";

    for (const auto& ti : targets.snapshot()) {
        const MovingTarget* truth_target = nullptr;
        for (const auto& mt : world.moving_targets) {
            if (mt.id == ti.id) {
                truth_target = &mt;
                break;
            }
        }
        if (!truth_target) {
            continue;
        }
        double tx = 0.0;
        double ty = 0.0;
        world.targetAt(*truth_target, final_time, &tx, &ty);
        const double error = std::sqrt(std::pow(ti.x - tx, 2) + std::pow(ti.y - ty, 2));
        const double age_sec = (final_ns > ti.stamp_ns)
            ? (final_ns - ti.stamp_ns) / 1.0e9
            : 0.0;
        std::cout << "  target id=" << ti.id
                  << " class=" << targetClassName(ti.cls)
                  << " updates=" << ti.updates
                  << " age=" << age_sec << "s"
                  << " pos=(" << ti.x << ", " << ti.y << ")"
                  << " truth=(" << tx << ", " << ty << ")"
                  << " err=" << error << "m"
                  << " sigma=" << std::sqrt(ti.cov_xx) << "m\n";
    }

    // 目标语义层查询：取一个当前仍在更新的远场目标。
    {
        TargetInstance instance;
        int level = 6;
        double qx = 0.0;
        double qy = 0.0;
        if (targets.get(104, &instance)) {
            const double range = std::sqrt(
                std::pow(instance.x - truth_final.x, 2) +
                std::pow(instance.y - truth_final.y, 2));
            level = levelForRange(range);
            qx = instance.x;
            qy = instance.y;
            const CellValue sem = engine.pyramid().query(level, qx, qy, Layer::Semantic);
            std::cout << "  target 104 semantic L" << level << " at ("
                      << qx << ", " << qy << "): ";
            if (sem.valid) {
                std::cout << static_cast<int>(sem.value);
            } else {
                std::cout << "invalid";
            }
            std::cout << "\n";
        }
    }

    std::cout << "\n=== map quality ===\n";
    evaluateStaticRecall(engine.pyramid(), world);
    evaluateFreeSpace(engine.pyramid());

    const std::string target_jsonl = "build/targets.jsonl";
    const bool ok_targets = targets.exportJsonl(target_jsonl);
    const std::string near_pgm = "build/sim_map_L2.pgm";
    const std::string far_pgm = "build/sim_map_L6.pgm";
    const int near_w = static_cast<int>(260.0 / levelResolution(2));
    const int near_h = static_cast<int>(120.0 / levelResolution(2));
    const int far_w = static_cast<int>(6400.0 / levelResolution(6));
    const int far_h = static_cast<int>(4800.0 / levelResolution(6));
    const bool ok_near = exportPgm(engine.pyramid(), 2, -20.0, -60.0,
                                   near_w, near_h, near_pgm);
    const bool ok_far = exportPgm(engine.pyramid(), 6, -1000.0, -1000.0,
                                  far_w, far_h, far_pgm);

    std::cout << "\n=== exports ===\n";
    std::cout << "  " << target_jsonl << " " << (ok_targets ? "ok" : "failed") << "\n";
    std::cout << "  " << near_pgm << " (" << near_w << "x" << near_h << ") "
              << (ok_near ? "ok" : "failed") << "\n";
    std::cout << "  " << far_pgm << " (" << far_w << "x" << far_h << ") "
              << (ok_far ? "ok" : "failed") << "\n";

    return 0;
}
