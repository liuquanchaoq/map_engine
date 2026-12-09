#ifndef MAP_CORE_UPDATER_H
#define MAP_CORE_UPDATER_H

#include "map_core/pyramid.h"

namespace mapcore {

struct UpdaterConfig {
    int free_delta = 400;        // 自由空间每次减少 0.4 log-odds（单位 0.001）
    int occupied_delta = 800;    // 占据端点每次增加 0.8 log-odds
    bool update_elevation = true;
    bool update_coverage = true;

    // 平台自身占位：把平台脚下小半径范围标为空闲，避免近场走廊出现未知细缝。
    bool clear_footprint = false;
    double footprint_radius_m = 1.5;

    // 真实数据集模式：已占据的 cell 不再被后续自由射线擦除，减少位姿误差造成的墙面拖影。
    bool free_skip_occupied = false;

    // 静态点云导入：点云没有可信的射线原点，关闭自由空间擦除，只写占据端点。
    bool carve_free_space = true;
};

// 逆传感器模型 + 分级射线投射。单帧只写受影响瓦片。
class MapUpdater {
public:
    explicit MapUpdater(TilePyramid& pyramid,
                        const UpdaterConfig& config = UpdaterConfig());

    FrameStats apply(const SensorFrame& frame);

private:
    TilePyramid& pyramid_;
    UpdaterConfig config_;
};

} // namespace mapcore

#endif // MAP_CORE_UPDATER_H
