#ifndef MAP_IO_CLF_LOADER_H
#define MAP_IO_CLF_LOADER_H

#include "map_core/types.h"

#include <string>
#include <vector>

namespace mapio {

struct ClfDataset {
    bool ok = false;
    std::string error;
    std::vector<mapcore::SensorFrame> frames;
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;
};

// 读取 Carmen 格式的 2D 激光日志（FLASER 行）。
// 约定：FLASER N ranges... x y theta odom_x odom_y odom_theta timestamp。
ClfDataset loadClf(const std::string& path);

} // namespace mapio

#endif // MAP_IO_CLF_LOADER_H
