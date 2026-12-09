#include "map_core/tile.h"

#include <algorithm>

namespace mapcore {

namespace {

template <typename T>
void copyArray(std::unique_ptr<T[]>& dst, const std::unique_ptr<T[]>& src,
               std::size_t count) {
    if (src) {
        dst.reset(new T[count]);
        std::copy_n(src.get(), count, dst.get());
    } else {
        dst.reset();
    }
}

} // namespace

Tile::Tile(const TileKey& key) : key_(key) {}

Tile::Tile(const Tile& other)
    : key_(other.key_),
      version_(other.version_),
      last_update_ns_(other.last_update_ns_),
      dirty_(other.dirty_) {
    const std::size_t count = static_cast<std::size_t>(kTileSize) * kTileSize;
    copyArray(occ_, other.occ_, count);
    copyArray(elev_, other.elev_, count);
    copyArray(sem_, other.sem_, count);
    copyArray(cov_, other.cov_, count);
}

Tile& Tile::operator=(const Tile& other) {
    if (this != &other) {
        key_ = other.key_;
        version_ = other.version_;
        last_update_ns_ = other.last_update_ns_;
        dirty_ = other.dirty_;
        const std::size_t count = static_cast<std::size_t>(kTileSize) * kTileSize;
        copyArray(occ_, other.occ_, count);
        copyArray(elev_, other.elev_, count);
        copyArray(sem_, other.sem_, count);
        copyArray(cov_, other.cov_, count);
    }
    return *this;
}

void Tile::ensureLayer(Layer layer) {
    const std::size_t cell_count = static_cast<std::size_t>(kTileSize) * kTileSize;
    switch (layer) {
    case Layer::Occupancy:
        if (!occ_) {
            occ_.reset(new int16_t[cell_count]);
            std::fill_n(occ_.get(), cell_count, kNoData16);
        }
        break;
    case Layer::Elevation:
        if (!elev_) {
            elev_.reset(new int16_t[cell_count]);
            std::fill_n(elev_.get(), cell_count, kNoData16);
        }
        break;
    case Layer::Semantic:
        if (!sem_) {
            sem_.reset(new uint8_t[cell_count]);
            std::fill_n(sem_.get(), cell_count, kNoData8);
        }
        break;
    case Layer::Coverage:
        if (!cov_) {
            cov_.reset(new uint8_t[cell_count]);
            std::fill_n(cov_.get(), cell_count, kNoData8);
        }
        break;
    default:
        break;
    }
}

bool Tile::hasLayer(Layer layer) const {
    switch (layer) {
    case Layer::Occupancy: return occ_ != nullptr;
    case Layer::Elevation: return elev_ != nullptr;
    case Layer::Semantic:  return sem_ != nullptr;
    case Layer::Coverage:  return cov_ != nullptr;
    default:               return false;
    }
}

std::size_t Tile::allocatedBytes() const {
    std::size_t bytes = sizeof(Tile);
    const std::size_t cell_count = static_cast<std::size_t>(kTileSize) * kTileSize;
    if (occ_)  bytes += cell_count * sizeof(int16_t);
    if (elev_) bytes += cell_count * sizeof(int16_t);
    if (sem_)  bytes += cell_count * sizeof(uint8_t);
    if (cov_)  bytes += cell_count * sizeof(uint8_t);
    return bytes;
}

} // namespace mapcore
