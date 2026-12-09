#ifndef MAP_CORE_PYRAMID_H
#define MAP_CORE_PYRAMID_H

#include "map_core/tile.h"

#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace mapcore {

// 稀疏瓦片金字塔：只分配被观测/先验覆盖的瓦片，父层按脏瓦片懒聚合。
class TilePyramid {
public:
    TilePyramid() = default;
    TilePyramid(const TilePyramid& other);
    TilePyramid& operator=(const TilePyramid& other);
    TilePyramid(TilePyramid&&) noexcept = default;
    TilePyramid& operator=(TilePyramid&&) noexcept = default;

    void copyFrom(const TilePyramid& other);

    Tile* find(const TileKey& key);
    const Tile* find(const TileKey& key) const;

    Tile& ensure(const TileKey& key);
    bool contains(const TileKey& key) const;

    void markDirty(const TileKey& key);

    // 把本周期脏瓦片逐级聚合到父层，父层只重算一次。
    void rebuildParents();

    // 生成一次快照元数据，并清空 changed 集合。
    MapSnapshot makeSnapshot(uint64_t stamp_ns);

    CellValue query(int level, double x, double y, Layer layer) const;

    std::size_t tileCount() const { return tiles_.size(); }
    std::size_t tileCount(int level) const;
    std::size_t allocatedBytes() const;

    const std::unordered_set<TileKey, TileKeyHash>& dirtyKeys() const { return dirty_; }
    const std::unordered_set<TileKey, TileKeyHash>& changedKeys() const { return changed_; }

private:
    void aggregateParent(const TileKey& parent);

    std::unordered_map<TileKey, std::unique_ptr<Tile>, TileKeyHash> tiles_;
    std::unordered_set<TileKey, TileKeyHash> dirty_;
    std::unordered_set<TileKey, TileKeyHash> changed_;
    uint64_t version_ = 0;       // 瓦片版本号
    uint64_t snapshot_id_ = 0;   // 快照 ID，与瓦片版本独立
};

} // namespace mapcore

#endif // MAP_CORE_PYRAMID_H
