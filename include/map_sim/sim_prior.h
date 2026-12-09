#ifndef MAP_SIM_PRIOR_H
#define MAP_SIM_PRIOR_H

#include "map_core/pyramid.h"
#include "map_sim/sim_world.h"

namespace mapsim {

// 模拟远场 DEM/先验：只对 480 m 外的静态建筑写入粗层先验。
std::size_t seedDemPrior(mapcore::TilePyramid& pyramid, const World& world);

} // namespace mapsim

#endif // MAP_SIM_PRIOR_H
