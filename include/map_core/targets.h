#ifndef MAP_CORE_TARGETS_H
#define MAP_CORE_TARGETS_H

#include "map_core/pyramid.h"
#include "map_core/types.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace mapcore {

enum class TargetClass : uint8_t {
    Unknown = 0,
    Vehicle = 1,
    Person  = 2,
    Drone   = 3
};

inline const char* targetClassName(uint8_t cls) {
    switch (static_cast<TargetClass>(cls)) {
    case TargetClass::Vehicle: return "vehicle";
    case TargetClass::Person:  return "person";
    case TargetClass::Drone:   return "drone";
    default:                   return "unknown";
    }
}

// 目标观测：可见光/红外检测或人工标注输出。
struct TargetObservation {
    uint64_t stamp_ns = 0;
    uint32_t track_id = 0;
    uint8_t  cls = 0;            // TargetClass
    double   x = 0.0;            // ENU 米
    double   y = 0.0;
    double   z = 0.0;
    double   cov_xx = 0.0;       // 位置协方差（米²）
    double   cov_xy = 0.0;
    double   cov_yy = 0.0;
    float    confidence = 0.0f;  // 0..1
    uint8_t  source = 1;         // 1 可见光，2 红外，3 人工
};

// 目标实例：目标层以矢量为权威，栅格只做显示缓存。
struct TargetInstance {
    uint32_t id = 0;
    uint8_t  cls = 0;
    double   x = 0.0;
    double   y = 0.0;
    double   z = 0.0;
    double   cov_xx = 0.0;
    double   cov_xy = 0.0;
    double   cov_yy = 0.0;
    uint64_t stamp_ns = 0;
    float    confidence = 0.0f;
    uint8_t  source = 1;
    uint32_t updates = 0;
};

class TargetStore {
public:
    void ingest(const TargetObservation& observation);

    bool get(uint32_t id, TargetInstance* out) const;
    std::size_t size() const { return targets_.size(); }

    std::vector<TargetInstance> snapshot() const;

    // 删除超过 ttl 未更新的动态目标。
    void prune(uint64_t now_ns, uint64_t ttl_ns);

    bool exportJsonl(const std::string& path) const;

private:
    std::unordered_map<uint32_t, TargetInstance> targets_;
};

// 把目标写成语义/覆盖层（不写占据层，避免动态目标污染静态障碍）。
void rasterizeTarget(TilePyramid& pyramid, const Pose2D& pose,
                     const TargetInstance& target);

} // namespace mapcore

#endif // MAP_CORE_TARGETS_H
