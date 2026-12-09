#ifndef MAP_SIM_WORLD_H
#define MAP_SIM_WORLD_H

#include "map_core/types.h"

#include <vector>

namespace mapsim {

struct Box {
    double x0 = 0.0;
    double x1 = 0.0;
    double y0 = 0.0;
    double y1 = 0.0;
    double z = 0.0;
    uint8_t semantic = 0;
};

struct MovingTarget {
    uint32_t id = 0;
    uint8_t cls = 0;       // mapcore::TargetClass
    double x0 = 0.0;
    double y0 = 0.0;
    double z = 0.0;
    double vx = 0.0;
    double vy = 0.0;
};

struct World {
    std::vector<Box> static_boxes;
    std::vector<MovingTarget> moving_targets;

    static World urban();

    void targetAt(const MovingTarget& target, double time_sec,
                  double* x, double* y) const;
};

bool rayBoxT(const mapcore::Pose2D& pose, double dir_x, double dir_y,
             const Box& box, double max_range, double* t_out);

const Box* nearestBox(const mapcore::Pose2D& pose, double dir_x, double dir_y,
                      const std::vector<Box>& boxes, double max_range,
                      double* t_out);

} // namespace mapsim

#endif // MAP_SIM_WORLD_H
