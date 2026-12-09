#ifndef MAP_CORE_TILE_H
#define MAP_CORE_TILE_H

#include "map_core/types.h"

#include <memory>

namespace mapcore {

// 单个瓦片：256×256，各图层按需分配，未分配的图层指针为 nullptr。
class Tile {
public:
    explicit Tile(const TileKey& key);
    Tile(const Tile& other);
    Tile& operator=(const Tile& other);

    const TileKey& key() const { return key_; }

    uint64_t version() const { return version_; }
    void setVersion(uint64_t version) { version_ = version; }

    uint64_t lastUpdateNs() const { return last_update_ns_; }
    void setLastUpdateNs(uint64_t stamp_ns) { last_update_ns_ = stamp_ns; }

    bool dirty() const { return dirty_; }
    void setDirty(bool dirty) { dirty_ = dirty; }

    void ensureLayer(Layer layer);
    bool hasLayer(Layer layer) const;

    int16_t* occ() { return occ_.get(); }
    const int16_t* occ() const { return occ_.get(); }

    int16_t* elev() { return elev_.get(); }
    const int16_t* elev() const { return elev_.get(); }

    uint8_t* sem() { return sem_.get(); }
    const uint8_t* sem() const { return sem_.get(); }

    uint8_t* cov() { return cov_.get(); }
    const uint8_t* cov() const { return cov_.get(); }

    static int index(int ix, int iy) { return iy * kTileSize + ix; }

    std::size_t allocatedBytes() const;

private:
    TileKey key_;
    uint64_t version_ = 0;
    uint64_t last_update_ns_ = 0;
    bool dirty_ = false;

    std::unique_ptr<int16_t[]> occ_;
    std::unique_ptr<int16_t[]> elev_;
    std::unique_ptr<uint8_t[]> sem_;
    std::unique_ptr<uint8_t[]> cov_;
};

} // namespace mapcore

#endif // MAP_CORE_TILE_H
