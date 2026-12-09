#include "map_core/pyramid.h"

#include <algorithm>
#include <unordered_set>

namespace mapcore {

TilePyramid::TilePyramid(const TilePyramid& other) {
    copyFrom(other);
}

TilePyramid& TilePyramid::operator=(const TilePyramid& other) {
    if (this != &other) {
        copyFrom(other);
    }
    return *this;
}

void TilePyramid::copyFrom(const TilePyramid& other) {
    tiles_.clear();
    tiles_.reserve(other.tiles_.size());
    for (const auto& entry : other.tiles_) {
        tiles_.emplace(entry.first, std::make_unique<Tile>(*entry.second));
    }
    dirty_ = other.dirty_;
    changed_ = other.changed_;
    version_ = other.version_;
    snapshot_id_ = other.snapshot_id_;
}

Tile* TilePyramid::find(const TileKey& key) {
    auto it = tiles_.find(key);
    return it == tiles_.end() ? nullptr : it->second.get();
}

const Tile* TilePyramid::find(const TileKey& key) const {
    auto it = tiles_.find(key);
    return it == tiles_.end() ? nullptr : it->second.get();
}

Tile& TilePyramid::ensure(const TileKey& key) {
    auto it = tiles_.find(key);
    if (it != tiles_.end()) {
        return *it->second;
    }
    auto inserted = tiles_.emplace(key, std::make_unique<Tile>(key));
    return *inserted.first->second;
}

bool TilePyramid::contains(const TileKey& key) const {
    return tiles_.find(key) != tiles_.end();
}

void TilePyramid::markDirty(const TileKey& key) {
    dirty_.insert(key);
    changed_.insert(key);
}

void TilePyramid::rebuildParents() {
    if (dirty_.empty()) {
        return;
    }

    // 逐级收集需要聚合的父瓦片。
    // 父层合并会保留已存在的直接写入数据（占据取 max、语义 OR、高程 max），
    // 因此即使某个父瓦片本周期也被直接写过，也可以安全地并入子层更新。
    std::vector<std::unordered_set<TileKey, TileKeyHash>> aggregate_levels(kLevelCount);

    for (const auto& key : dirty_) {
        TileKey current = key;
        while (current.level + 1 < kLevelCount) {
            const TileKey parent{current.level + 1,
                                 floorDiv(current.x, 2),
                                 floorDiv(current.y, 2)};
            changed_.insert(parent);
            aggregate_levels[parent.level].insert(parent);
            current = parent;
        }
    }

    for (int level = 1; level < kLevelCount; ++level) {
        for (const auto& parent : aggregate_levels[level]) {
            aggregateParent(parent);
        }
    }

    dirty_.clear();
}

void TilePyramid::aggregateParent(const TileKey& parent_key) {
    if (parent_key.level <= 0 || parent_key.level >= kLevelCount) {
        return;
    }

    Tile& parent = ensure(parent_key);
    parent.ensureLayer(Layer::Occupancy);
    parent.ensureLayer(Layer::Elevation);
    parent.ensureLayer(Layer::Semantic);
    parent.ensureLayer(Layer::Coverage);

    const int child_level = parent_key.level - 1;
    const int half = kTileSize / 2;

    int16_t* parent_occ = parent.occ();
    int16_t* parent_elev = parent.elev();
    uint8_t* parent_sem = parent.sem();
    uint8_t* parent_cov = parent.cov();

    uint64_t latest_child_stamp = 0;

    // 父瓦片的四个象限分别来自四个子瓦片；每个子瓦片只查一次。
    for (int quadrant_y = 0; quadrant_y < 2; ++quadrant_y) {
        for (int quadrant_x = 0; quadrant_x < 2; ++quadrant_x) {
            const TileKey child_key{child_level,
                                    parent_key.x * 2 + quadrant_x,
                                    parent_key.y * 2 + quadrant_y};
            const Tile* child = find(child_key);
            if (!child) {
                continue;
            }
            latest_child_stamp = std::max(latest_child_stamp, child->lastUpdateNs());

            const int px_start = quadrant_x * half;
            const int py_start = quadrant_y * half;

            for (int py = py_start; py < py_start + half; ++py) {
                const int local_y = 2 * (py - py_start);
                for (int px = px_start; px < px_start + half; ++px) {
                    const int local_x = 2 * (px - px_start);
                    const int parent_index = Tile::index(px, py);

                    int occ_max = kNoData16;
                    bool has_occ = false;
                    int16_t elev_max = kNoData16;
                    uint8_t sem_or = 0;
                    uint8_t cov_max = 0;

                    for (int dy = 0; dy < 2; ++dy) {
                        for (int dx = 0; dx < 2; ++dx) {
                            const int child_index =
                                Tile::index(local_x + dx, local_y + dy);

                            if (child->occ()) {
                                const int16_t v = child->occ()[child_index];
                                if (v != kNoData16 &&
                                    (!has_occ || v > occ_max)) {
                                    occ_max = v;
                                    has_occ = true;
                                }
                            }
                            if (child->elev()) {
                                const int16_t v = child->elev()[child_index];
                                if (v != kNoData16 &&
                                    (elev_max == kNoData16 || v > elev_max)) {
                                    elev_max = v;
                                }
                            }
                            if (child->sem()) {
                                sem_or |= child->sem()[child_index];
                            }
                            if (child->cov()) {
                                cov_max = std::max(cov_max, child->cov()[child_index]);
                            }
                        }
                    }

                    // 父层与原值合并，而不是整体覆盖：
                    // 直接写入的先验/远场观测不会被后续子层聚合抹掉。
                    // 占据层取最强证据（max log-odds），对导航更保守。
                    if (has_occ) {
                        int16_t& existing = parent_occ[parent_index];
                        if (existing == kNoData16 || occ_max > existing) {
                            existing = static_cast<int16_t>(occ_max);
                        }
                    }
                    if (elev_max != kNoData16) {
                        int16_t& existing = parent_elev[parent_index];
                        if (existing == kNoData16 || elev_max > existing) {
                            existing = elev_max;
                        }
                    }
                    parent_sem[parent_index] |= sem_or;
                    parent_cov[parent_index] =
                        std::max(parent_cov[parent_index], cov_max);
                }
            }
        }
    }

    parent.setLastUpdateNs(latest_child_stamp);
    parent.setVersion(++version_);
    parent.setDirty(true);
}

MapSnapshot TilePyramid::makeSnapshot(uint64_t stamp_ns) {
    MapSnapshot snapshot;
    snapshot.id = ++snapshot_id_;
    snapshot.stamp_ns = stamp_ns;
    snapshot.changed_tiles = changed_.size();
    snapshot.total_tiles = tiles_.size();
    snapshot.total_bytes = allocatedBytes();
    changed_.clear();
    return snapshot;
}

CellValue TilePyramid::query(int level, double x, double y, Layer layer) const {
    const TileKey key = tileKeyForPoint(level, x, y);
    const Tile* tile = find(key);
    if (!tile) {
        return CellValue{};
    }

    const int ix = cellIndexForWorld(key, x);
    const int iy = cellIndexForWorldY(key, y);
    if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
        return CellValue{};
    }
    const int index = Tile::index(ix, iy);

    CellValue result;
    switch (layer) {
    case Layer::Occupancy: {
        if (!tile->occ()) return result;
        const int16_t v = tile->occ()[index];
        if (v == kNoData16) return result;
        result.valid = true;
        result.value = logOddsToProbability(decodeLogOdds(v));
        break;
    }
    case Layer::Elevation: {
        if (!tile->elev()) return result;
        const int16_t v = tile->elev()[index];
        if (v == kNoData16) return result;
        result.valid = true;
        result.value = static_cast<double>(v) / 10.0;
        break;
    }
    case Layer::Semantic: {
        if (!tile->sem()) return result;
        const uint8_t v = tile->sem()[index];
        if (v == kNoData8) return result;
        result.valid = true;
        result.value = static_cast<double>(v);
        break;
    }
    case Layer::Coverage: {
        if (!tile->cov()) return result;
        const uint8_t v = tile->cov()[index];
        if (v == kNoData8) return result;
        result.valid = true;
        result.value = static_cast<double>(v);
        break;
    }
    default:
        break;
    }
    return result;
}

std::size_t TilePyramid::tileCount(int level) const {
    std::size_t count = 0;
    for (const auto& entry : tiles_) {
        if (entry.first.level == level) {
            ++count;
        }
    }
    return count;
}

std::size_t TilePyramid::allocatedBytes() const {
    std::size_t bytes = 0;
    for (const auto& entry : tiles_) {
        bytes += entry.second->allocatedBytes();
    }
    return bytes;
}

} // namespace mapcore
