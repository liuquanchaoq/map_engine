#include "map_core/targets.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace mapcore {

namespace {

uint8_t classBit(uint8_t cls) {
    switch (static_cast<TargetClass>(cls)) {
    case TargetClass::Vehicle: return 1u << 1;  // 2
    case TargetClass::Person:  return 1u << 2;  // 4
    case TargetClass::Drone:   return 1u << 3;  // 8
    default:                   return 1u << 0;  // 1，未知
    }
}

} // namespace

void TargetStore::ingest(const TargetObservation& observation) {
    auto it = targets_.find(observation.track_id);
    if (it == targets_.end()) {
        TargetInstance instance;
        instance.id = observation.track_id;
        instance.cls = observation.cls;
        instance.x = observation.x;
        instance.y = observation.y;
        instance.z = observation.z;
        instance.cov_xx = observation.cov_xx;
        instance.cov_xy = observation.cov_xy;
        instance.cov_yy = observation.cov_yy;
        instance.stamp_ns = observation.stamp_ns;
        instance.confidence = observation.confidence;
        instance.source = observation.source;
        instance.updates = 1;
        targets_.emplace(instance.id, instance);
        return;
    }

    // 简单的低通融合；真实系统应使用卡尔曼/多传感器融合。
    const double alpha = 0.65;
    TargetInstance& instance = it->second;
    instance.x = alpha * instance.x + (1.0 - alpha) * observation.x;
    instance.y = alpha * instance.y + (1.0 - alpha) * observation.y;
    instance.z = alpha * instance.z + (1.0 - alpha) * observation.z;
    instance.cov_xx = observation.cov_xx;
    instance.cov_xy = observation.cov_xy;
    instance.cov_yy = observation.cov_yy;
    instance.stamp_ns = observation.stamp_ns;
    instance.confidence = std::max(instance.confidence, observation.confidence);
    instance.source = observation.source;
    ++instance.updates;
}

bool TargetStore::get(uint32_t id, TargetInstance* out) const {
    auto it = targets_.find(id);
    if (it == targets_.end()) {
        return false;
    }
    if (out) {
        *out = it->second;
    }
    return true;
}

std::vector<TargetInstance> TargetStore::snapshot() const {
    std::vector<TargetInstance> result;
    result.reserve(targets_.size());
    for (const auto& entry : targets_) {
        result.push_back(entry.second);
    }
    std::sort(result.begin(), result.end(),
              [](const TargetInstance& a, const TargetInstance& b) {
                  return a.id < b.id;
              });
    return result;
}

void TargetStore::prune(uint64_t now_ns, uint64_t ttl_ns) {
    for (auto it = targets_.begin(); it != targets_.end();) {
        if (now_ns > it->second.stamp_ns &&
            now_ns - it->second.stamp_ns > ttl_ns) {
            it = targets_.erase(it);
        } else {
            ++it;
        }
    }
}

bool TargetStore::exportJsonl(const std::string& path) const {
    std::ofstream out(path);
    if (!out) {
        return false;
    }
    out << std::fixed << std::setprecision(4);
    for (const auto& entry : snapshot()) {
        const TargetInstance& t = entry;
        out << "{\"id\":" << t.id
            << ",\"class\":\"" << targetClassName(t.cls) << "\""
            << ",\"x\":" << t.x
            << ",\"y\":" << t.y
            << ",\"z\":" << t.z
            << ",\"cov_xx\":" << t.cov_xx
            << ",\"cov_yy\":" << t.cov_yy
            << ",\"stamp_ns\":" << t.stamp_ns
            << ",\"confidence\":" << t.confidence
            << ",\"source\":" << static_cast<int>(t.source)
            << ",\"updates\":" << t.updates
            << "}\n";
    }
    return static_cast<bool>(out);
}

void rasterizeTarget(TilePyramid& pyramid, const Pose2D& pose,
                     const TargetInstance& target) {
    const double dx = target.x - pose.x;
    const double dy = target.y - pose.y;
    const int level = levelForRange(std::sqrt(dx * dx + dy * dy));

    const TileKey key = tileKeyForPoint(level, target.x, target.y);
    Tile& tile = pyramid.ensure(key);
    tile.ensureLayer(Layer::Semantic);
    tile.ensureLayer(Layer::Coverage);

    const int ix = cellIndexForWorld(key, target.x);
    const int iy = cellIndexForWorldY(key, target.y);
    if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
        return;
    }

    const int index = Tile::index(ix, iy);
    tile.sem()[index] |= classBit(target.cls);
    if (tile.cov()[index] < 255) {
        ++tile.cov()[index];
    }
    if (target.stamp_ns > tile.lastUpdateNs()) {
        tile.setLastUpdateNs(target.stamp_ns);
    }
    pyramid.markDirty(key);
}

} // namespace mapcore
