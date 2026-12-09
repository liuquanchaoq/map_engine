#ifndef MAP_CORE_TYPES_H
#define MAP_CORE_TYPES_H

#include <climits>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>

namespace mapcore {

// 与方案文档一致：256 cell/瓦片，7 级，0.1 m 基准分辨率。
constexpr int kTileSize   = 256;
constexpr int kLevelCount = 7;
constexpr double kBaseResolution = 0.1;

// int16 图层的“无数据”哨兵；uint8 图层用 0 表示无数据。
constexpr int16_t kNoData16 = INT16_MIN;
constexpr uint8_t kNoData8  = 0;

// 占据层以 0.001 为单位的 log-odds 存储，范围约 ±8。
constexpr int kLogOddsUnit  = 1000;
constexpr int kLogOddsClamp = 8000;

enum class Layer : uint8_t {
    Occupancy = 0,   // int16 log-odds
    Elevation = 1,   // int16 分米
    Semantic  = 2,   // uint8 类别位掩码
    Coverage  = 3,   // uint8 观测次数/置信度
    Count     = 4
};

inline const char* layerName(Layer layer) {
    switch (layer) {
    case Layer::Occupancy: return "occupancy";
    case Layer::Elevation: return "elevation";
    case Layer::Semantic:  return "semantic";
    case Layer::Coverage:  return "coverage";
    default:               return "unknown";
    }
}

struct TileKey {
    int level = 0;
    int x = 0;
    int y = 0;

    bool operator==(const TileKey& other) const {
        return level == other.level && x == other.x && y == other.y;
    }
    bool operator!=(const TileKey& other) const { return !(*this == other); }
};

struct TileKeyHash {
    std::size_t operator()(const TileKey& key) const noexcept {
        std::size_t h = 1469598103934665603ull;
        auto mix = [&h](std::size_t v) {
            h ^= v;
            h *= 1099511628211ull;
        };
        mix(static_cast<std::size_t>(key.level));
        mix(static_cast<std::size_t>(static_cast<uint32_t>(key.x)));
        mix(static_cast<std::size_t>(static_cast<uint32_t>(key.y)));
        return h;
    }
};

inline double levelResolution(int level) {
    return kBaseResolution * static_cast<double>(1u << level);
}

inline double levelTileSpan(int level) {
    return static_cast<double>(kTileSize) * levelResolution(level);
}

// 向下取整的整数除法，保证负坐标也能正确映射到瓦片索引。
inline int floorDiv(int a, int b) {
    int q = a / b;
    int r = a % b;
    if (r != 0 && ((r < 0) != (b < 0))) {
        --q;
    }
    return q;
}

inline int floorDiv(double a, int b) {
    return static_cast<int>(std::floor(a / static_cast<double>(b)));
}

inline TileKey tileKeyForPoint(int level, double x, double y) {
    const double span = levelTileSpan(level);
    return TileKey{level,
                   static_cast<int>(std::floor(x / span)),
                   static_cast<int>(std::floor(y / span))};
}

inline double tileOriginX(const TileKey& key) {
    return static_cast<double>(key.x) * levelTileSpan(key.level);
}

inline double tileOriginY(const TileKey& key) {
    return static_cast<double>(key.y) * levelTileSpan(key.level);
}

inline int cellIndexForWorld(const TileKey& key, double x) {
    const double res = levelResolution(key.level);
    return static_cast<int>(std::floor((x - tileOriginX(key)) / res));
}

inline int cellIndexForWorldY(const TileKey& key, double y) {
    const double res = levelResolution(key.level);
    return static_cast<int>(std::floor((y - tileOriginY(key)) / res));
}

inline double cellCenterX(const TileKey& key, int ix) {
    return tileOriginX(key) + (static_cast<double>(ix) + 0.5) * levelResolution(key.level);
}

inline double cellCenterY(const TileKey& key, int iy) {
    return tileOriginY(key) + (static_cast<double>(iy) + 0.5) * levelResolution(key.level);
}

// 与方案文档第 7.2 节一致的分级射线层级选择。
inline int levelForRange(double range) {
    if (range <= 30.0)  return 0;
    if (range <= 60.0)  return 1;
    if (range <= 120.0) return 2;
    if (range <= 240.0) return 3;
    if (range <= 480.0) return 4;
    if (range <= 960.0) return 5;
    return 6;
}

inline int16_t encodeLogOdds(double logOdds) {
    int v = static_cast<int>(std::lround(logOdds * kLogOddsUnit));
    if (v > kLogOddsClamp)  v = kLogOddsClamp;
    if (v < -kLogOddsClamp) v = -kLogOddsClamp;
    return static_cast<int16_t>(v);
}

inline double decodeLogOdds(int16_t value) {
    return static_cast<double>(value) / kLogOddsUnit;
}

inline double logOddsToProbability(double logOdds) {
    return 1.0 / (1.0 + std::exp(-logOdds));
}

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct RayReturn {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;          // 米；用于高程层
    bool   hit = false;      // 是否有回波；false 表示到量程上限的自由射线
    uint8_t semantic = 0;    // 类别位掩码，0 表示未知
};

struct SensorFrame {
    uint64_t stamp_ns = 0;
    Pose2D pose;
    std::vector<RayReturn> returns;
    uint8_t sensor_id = 0;
};

struct FrameStats {
    std::size_t rays = 0;
    std::size_t cell_updates = 0;
    std::size_t occupied_updates = 0;
    std::size_t dirty_tiles = 0;
};

struct MapSnapshot {
    uint64_t id = 0;
    uint64_t stamp_ns = 0;
    std::size_t changed_tiles = 0;
    std::size_t total_tiles = 0;
    std::size_t total_bytes = 0;
};

struct CellValue {
    bool valid = false;
    double value = 0.0;
};

} // namespace mapcore

#endif // MAP_CORE_TYPES_H
