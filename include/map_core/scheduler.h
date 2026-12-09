#ifndef MAP_CORE_SCHEDULER_H
#define MAP_CORE_SCHEDULER_H

#include "map_core/pyramid.h"
#include "map_core/updater.h"

namespace mapcore {

struct EngineConfig {
    double publish_hz = 1.0;
    UpdaterConfig updater;
};

// 原型调度器：摄入帧 -> 更新瓦片 -> 到点聚合父层并发布快照。
// 产品版会把聚合/序列化放到独立线程，这里保持同步以便先验证语义。
class MapEngine {
public:
    MapEngine();
    explicit MapEngine(const EngineConfig& config);

    FrameStats ingest(const SensorFrame& frame);

    // 到达发布周期时返回 true 并填充 snapshot。
    bool tick(uint64_t now_ns, MapSnapshot* snapshot);

    // 从历史检查点恢复地图状态，用于时间轴回放。
    void restore(const TilePyramid& state);

    TilePyramid& pyramid() { return pyramid_; }
    const TilePyramid& pyramid() const { return pyramid_; }

    const EngineConfig& config() const { return config_; }
    uint64_t lastPublishNs() const { return last_publish_ns_; }

private:
    EngineConfig config_;
    TilePyramid pyramid_;
    MapUpdater updater_;
    uint64_t publish_period_ns_ = 1000000000ull;
    uint64_t last_publish_ns_ = 0;
    bool published_once_ = false;
};

} // namespace mapcore

#endif // MAP_CORE_SCHEDULER_H
