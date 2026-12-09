#include "map_core/scheduler.h"

#include <algorithm>
#include <cmath>

namespace mapcore {

MapEngine::MapEngine() : MapEngine(EngineConfig()) {}

MapEngine::MapEngine(const EngineConfig& config)
    : config_(config), updater_(pyramid_, config.updater) {
    const double hz = std::max(0.1, config_.publish_hz);
    publish_period_ns_ = static_cast<uint64_t>(1.0e9 / hz);
    if (publish_period_ns_ == 0) {
        publish_period_ns_ = 1;
    }
}

FrameStats MapEngine::ingest(const SensorFrame& frame) {
    return updater_.apply(frame);
}

void MapEngine::restore(const TilePyramid& state) {
    pyramid_ = state;
    last_publish_ns_ = 0;
    published_once_ = false;
}

bool MapEngine::tick(uint64_t now_ns, MapSnapshot* snapshot) {
    if (!published_once_ ||
        now_ns >= last_publish_ns_ + publish_period_ns_) {
        pyramid_.rebuildParents();
        if (snapshot) {
            *snapshot = pyramid_.makeSnapshot(now_ns);
        } else {
            pyramid_.makeSnapshot(now_ns);
        }
        last_publish_ns_ = now_ns;
        published_once_ = true;
        return true;
    }
    return false;
}

} // namespace mapcore
