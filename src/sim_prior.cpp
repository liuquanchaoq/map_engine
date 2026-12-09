#include "map_sim/sim_prior.h"

#include <algorithm>
#include <cmath>

namespace mapsim {

namespace {

void writePriorCell(mapcore::TilePyramid& pyramid, int level, double x, double y,
                    double z, uint8_t semantic) {
    const mapcore::TileKey key = mapcore::tileKeyForPoint(level, x, y);
    mapcore::Tile& tile = pyramid.ensure(key);
    tile.ensureLayer(mapcore::Layer::Occupancy);
    tile.ensureLayer(mapcore::Layer::Elevation);
    tile.ensureLayer(mapcore::Layer::Semantic);
    tile.ensureLayer(mapcore::Layer::Coverage);

    const int ix = mapcore::cellIndexForWorld(key, x);
    const int iy = mapcore::cellIndexForWorldY(key, y);
    if (ix < 0 || ix >= mapcore::kTileSize ||
        iy < 0 || iy >= mapcore::kTileSize) {
        return;
    }
    const int index = mapcore::Tile::index(ix, iy);

    const int16_t prior = mapcore::encodeLogOdds(1.5);
    int16_t& occ = tile.occ()[index];
    occ = (occ == mapcore::kNoData16) ? prior : std::max(occ, prior);

    const int16_t z_dm = static_cast<int16_t>(std::lround(z * 10.0));
    int16_t& elev = tile.elev()[index];
    elev = (elev == mapcore::kNoData16) ? z_dm : std::max(elev, z_dm);

    tile.sem()[index] |= semantic;
    if (tile.cov()[index] < 255) {
        ++tile.cov()[index];
    }
    tile.setLastUpdateNs(1);   // 先验版本，供查看器缓存失效使用
    pyramid.markDirty(key);
}

} // namespace

std::size_t seedDemPrior(mapcore::TilePyramid& pyramid, const World& world) {
    std::size_t seeded = 0;
    for (const auto& box : world.static_boxes) {
        const double cx = (box.x0 + box.x1) * 0.5;
        const double cy = (box.y0 + box.y1) * 0.5;
        const double distance = std::sqrt(cx * cx + cy * cy);
        if (distance < 480.0) {
            continue;
        }
        const int level = mapcore::levelForRange(distance);
        const double res = mapcore::levelResolution(level);
        const int nx = std::max(1, static_cast<int>(std::ceil((box.x1 - box.x0) / res)));
        const int ny = std::max(1, static_cast<int>(std::ceil((box.y1 - box.y0) / res)));
        for (int ix = 0; ix <= nx; ++ix) {
            const double x = (ix == nx) ? box.x1 : box.x0 + ix * res;
            for (int iy = 0; iy <= ny; ++iy) {
                const double y = (iy == ny) ? box.y1 : box.y0 + iy * res;
                writePriorCell(pyramid, level, x, y, box.z, box.semantic);
            }
        }
        ++seeded;
    }
    return seeded;
}

} // namespace mapsim
