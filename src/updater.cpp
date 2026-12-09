#include "map_core/updater.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace mapcore {

namespace {

inline int clampLogOdds(int value) {
    return std::min(kLogOddsClamp, std::max(-kLogOddsClamp, value));
}

} // namespace

MapUpdater::MapUpdater(TilePyramid& pyramid, const UpdaterConfig& config)
    : pyramid_(pyramid), config_(config) {}

FrameStats MapUpdater::apply(const SensorFrame& frame) {
    FrameStats stats;
    stats.rays = frame.returns.size();

    std::unordered_set<TileKey, TileKeyHash> touched;

    for (const auto& ret : frame.returns) {
        const double dx = ret.x - frame.pose.x;
        const double dy = ret.y - frame.pose.y;
        const double range = std::sqrt(dx * dx + dy * dy);
        if (range < 1e-6) {
            continue;
        }

        const int endpoint_level = levelForRange(range);

        // 预先算出端点 cell；自由射线不能把它写成空闲，
        // 否则最后一个采样点落在同一 cell 时会抵消占据证据。
        TileKey endpoint_key;
        int endpoint_ix = -1;
        int endpoint_iy = -1;
        bool has_endpoint_cell = false;
        if (ret.hit) {
            endpoint_key = tileKeyForPoint(endpoint_level, ret.x, ret.y);
            endpoint_ix = cellIndexForWorld(endpoint_key, ret.x);
            endpoint_iy = cellIndexForWorldY(endpoint_key, ret.y);
            has_endpoint_cell =
                endpoint_ix >= 0 && endpoint_ix < kTileSize &&
                endpoint_iy >= 0 && endpoint_iy < kTileSize;
        }

        Tile* cached_tile = nullptr;
        TileKey cached_key{-1, 0, 0};

        // 按距离分壳更新自由空间：
        // 0–30 m 写 L0、30–60 m 写 L1……保证近场走廊不会因为远场射线只写粗层而缺失。
        double traveled = 0.0;
        while (config_.carve_free_space && traveled < range) {
            const int level = levelForRange(traveled);
            const double step = std::max(levelResolution(level) * 0.5, 0.05);
            const double t = traveled / range;
            const double x = frame.pose.x + dx * t;
            const double y = frame.pose.y + dy * t;

            const TileKey key = tileKeyForPoint(level, x, y);
            if (cached_tile == nullptr || key != cached_key) {
                cached_tile = &pyramid_.ensure(key);
                cached_key = key;
                touched.insert(key);
            }

            const int ix = cellIndexForWorld(key, x);
            const int iy = cellIndexForWorldY(key, y);
            if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
                traveled += step;
                continue;
            }
            if (level == endpoint_level && has_endpoint_cell &&
                key == endpoint_key && ix == endpoint_ix && iy == endpoint_iy) {
                traveled += step;
                continue;
            }

            cached_tile->ensureLayer(Layer::Occupancy);
            const int index = Tile::index(ix, iy);

            int16_t& occ = cached_tile->occ()[index];
            const int base = (occ == kNoData16) ? 0 : static_cast<int>(occ);
            if (!(config_.free_skip_occupied && base > 0)) {
                occ = static_cast<int16_t>(clampLogOdds(base - config_.free_delta));
            }

            if (config_.update_coverage) {
                cached_tile->ensureLayer(Layer::Coverage);
                uint8_t& cov = cached_tile->cov()[index];
                if (cov < 255) {
                    ++cov;
                }
            }
            ++stats.cell_updates;
            traveled += step;
        }

        if (!ret.hit) {
            continue;
        }

        // 端点：写入占据、高程、语义与覆盖。
        const TileKey key = tileKeyForPoint(endpoint_level, ret.x, ret.y);
        Tile& tile = pyramid_.ensure(key);
        touched.insert(key);
        tile.ensureLayer(Layer::Occupancy);
        if (config_.update_elevation) {
            tile.ensureLayer(Layer::Elevation);
        }
        tile.ensureLayer(Layer::Semantic);
        if (config_.update_coverage) {
            tile.ensureLayer(Layer::Coverage);
        }

        const int ix = cellIndexForWorld(key, ret.x);
        const int iy = cellIndexForWorldY(key, ret.y);
        if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
            continue;
        }
        const int index = Tile::index(ix, iy);

        int16_t& occ = tile.occ()[index];
        const int base = (occ == kNoData16) ? 0 : static_cast<int>(occ);
        occ = static_cast<int16_t>(clampLogOdds(base + config_.occupied_delta));

        if (config_.update_elevation) {
            const double z_dm = std::round(ret.z * 10.0);
            const int16_t z = static_cast<int16_t>(
                std::min(32760.0, std::max(-32760.0, z_dm)));
            int16_t& elev = tile.elev()[index];
            if (elev == kNoData16 || z > elev) {
                elev = z;
            }
        }

        uint8_t& sem = tile.sem()[index];
        sem = static_cast<uint8_t>(sem | ret.semantic);

        if (config_.update_coverage) {
            uint8_t& cov = tile.cov()[index];
            if (cov < 255) {
                ++cov;
            }
        }
        ++stats.occupied_updates;
        ++stats.cell_updates;
    }

    // 平台占位清空：近场走廊不应留下平台自身造成的未知细缝。
    if (config_.clear_footprint && config_.footprint_radius_m > 0.0) {
        const int level = 0;
        const double res = levelResolution(level);
        const double radius = config_.footprint_radius_m;
        const double radius2 = radius * radius;
        const int clear_log_odds = encodeLogOdds(-4.0);

        Tile* cached_tile = nullptr;
        TileKey cached_key{-1, 0, 0};

        for (double y = frame.pose.y - radius;
             y <= frame.pose.y + radius + 1e-9; y += res) {
            for (double x = frame.pose.x - radius;
                 x <= frame.pose.x + radius + 1e-9; x += res) {
                const double dx = x - frame.pose.x;
                const double dy = y - frame.pose.y;
                if (dx * dx + dy * dy > radius2) {
                    continue;
                }

                const TileKey key = tileKeyForPoint(level, x, y);
                if (cached_tile == nullptr || key != cached_key) {
                    cached_tile = &pyramid_.ensure(key);
                    cached_key = key;
                    touched.insert(key);
                }
                const int ix = cellIndexForWorld(key, x);
                const int iy = cellIndexForWorldY(key, y);
                if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
                    continue;
                }

                cached_tile->ensureLayer(Layer::Occupancy);
                int16_t& occ = cached_tile->occ()[Tile::index(ix, iy)];
                const int base = (occ == kNoData16) ? 0 : static_cast<int>(occ);
                if (base > clear_log_odds) {
                    occ = static_cast<int16_t>(clear_log_odds);
                }
                if (config_.update_coverage) {
                    cached_tile->ensureLayer(Layer::Coverage);
                    uint8_t& cov = cached_tile->cov()[Tile::index(ix, iy)];
                    if (cov < 255) {
                        ++cov;
                    }
                }
                ++stats.cell_updates;
            }
        }
    }

    for (const auto& key : touched) {
        Tile* tile = pyramid_.find(key);
        if (tile) {
            tile->setLastUpdateNs(frame.stamp_ns);
        }
        pyramid_.markDirty(key);
    }
    stats.dirty_tiles = touched.size();
    return stats;
}

} // namespace mapcore
