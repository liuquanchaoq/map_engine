#include "map_core/scheduler.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace mapcore;

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        ++failures;
    }
}

void test_geometry() {
    expect(std::abs(levelResolution(0) - 0.1) < 1e-9, "L0 resolution");
    expect(std::abs(levelResolution(6) - 6.4) < 1e-9, "L6 resolution");
    expect(std::abs(levelTileSpan(0) - 25.6) < 1e-9, "L0 tile span");
    expect(std::abs(levelTileSpan(6) - 1638.4) < 1e-9, "L6 tile span");

    expect(levelForRange(10.0) == 0, "10 m -> L0");
    expect(levelForRange(31.0) == 1, "31 m -> L1");
    expect(levelForRange(5000.0) == 6, "5000 m -> L6");

    const TileKey k00 = tileKeyForPoint(0, 0.05, 0.05);
    expect(k00.level == 0 && k00.x == 0 && k00.y == 0, "point (0.05,0.05) -> tile (0,0)");

    const TileKey kneg = tileKeyForPoint(0, -0.05, -0.05);
    expect(kneg.x == -1 && kneg.y == -1, "negative point -> negative tile");

    const int ix = cellIndexForWorld(kneg, -0.05);
    expect(ix == 255, "negative point local cell index");

    expect(floorDiv(-1, 2) == -1, "floorDiv(-1,2)");
    expect(floorDiv(-3, 2) == -2, "floorDiv(-3,2)");
}

void test_tile_layers() {
    Tile tile(TileKey{0, 0, 0});
    expect(!tile.hasLayer(Layer::Occupancy), "tile starts without occupancy layer");
    tile.ensureLayer(Layer::Occupancy);
    expect(tile.hasLayer(Layer::Occupancy), "occupancy layer allocated");
    expect(tile.allocatedBytes() > 0, "allocated bytes > 0");

    const int index = Tile::index(10, 10);
    expect(tile.occ()[index] == kNoData16, "new cell is unknown");
    tile.occ()[index] = encodeLogOdds(1.0);
    expect(tile.occ()[index] != kNoData16, "cell written");

    TilePyramid pyramid;
    Tile& t = pyramid.ensure(TileKey{0, 0, 0});
    t.ensureLayer(Layer::Occupancy);
    t.occ()[Tile::index(0, 0)] = encodeLogOdds(2.0);

    const CellValue v = pyramid.query(0, 0.05, 0.05, Layer::Occupancy);
    expect(v.valid, "query valid after write");
    expect(v.value > 0.5, "query probability > 0.5");
}

void test_ray_update() {
    TilePyramid pyramid;
    MapUpdater updater(pyramid);

    SensorFrame frame;
    frame.stamp_ns = 1000;
    frame.pose = Pose2D{0.0, 0.0, 0.0};
    RayReturn ret;
    ret.x = 10.0;
    ret.y = 0.0;
    ret.z = 3.0;
    ret.hit = true;
    ret.semantic = 1u;
    frame.returns.push_back(ret);

    const FrameStats stats = updater.apply(frame);
    expect(stats.rays == 1, "one ray processed");
    expect(stats.cell_updates > 0, "cell updates recorded");
    expect(stats.dirty_tiles > 0, "dirty tiles recorded");

    const CellValue free_cell = pyramid.query(0, 1.0, 0.0, Layer::Occupancy);
    expect(free_cell.valid, "free cell valid");
    expect(free_cell.value < 0.5, "free cell probability < 0.5");

    const CellValue hit_cell = pyramid.query(0, 10.05, 0.0, Layer::Occupancy);
    expect(hit_cell.valid, "hit cell valid");
    expect(hit_cell.value > 0.5, "hit cell probability > 0.5");

    const CellValue elev = pyramid.query(0, 10.05, 0.0, Layer::Elevation);
    expect(elev.valid && std::abs(elev.value - 3.0) < 0.2, "hit elevation ~3 m");

    const CellValue sem = pyramid.query(0, 10.05, 0.0, Layer::Semantic);
    expect(sem.valid && static_cast<int>(sem.value) == 1, "semantic bitmask written");

    const CellValue cov = pyramid.query(0, 10.05, 0.0, Layer::Coverage);
    expect(cov.valid && cov.value >= 1.0, "coverage written");

    pyramid.rebuildParents();
    const CellValue parent = pyramid.query(1, 10.05, 0.0, Layer::Occupancy);
    expect(parent.valid, "parent cell valid after aggregation");
    expect(parent.value > 0.5, "parent cell occupancy > 0.5");
}

void test_pyramid_copy_and_restore() {
    TilePyramid pyramid;
    Tile& tile = pyramid.ensure(TileKey{0, 0, 0});
    tile.ensureLayer(Layer::Occupancy);
    tile.occ()[Tile::index(0, 0)] = encodeLogOdds(2.0);

    TilePyramid copied(pyramid);
    const CellValue before = copied.query(0, 0.05, 0.05, Layer::Occupancy);
    expect(before.valid && before.value > 0.5, "copied pyramid has original data");

    tile.occ()[Tile::index(0, 0)] = encodeLogOdds(-2.0);
    const CellValue after = copied.query(0, 0.05, 0.05, Layer::Occupancy);
    expect(after.valid && after.value > 0.5, "pyramid copy is deep");

    MapEngine source;
    SensorFrame frame;
    frame.pose = Pose2D{0.0, 0.0, 0.0};
    RayReturn ret;
    ret.x = 10.0;
    ret.y = 0.0;
    ret.z = 2.0;
    ret.hit = true;
    frame.returns.push_back(ret);
    source.ingest(frame);

    MapEngine restored;
    restored.restore(source.pyramid());
    const CellValue hit = restored.pyramid().query(0, 10.05, 0.0, Layer::Occupancy);
    expect(hit.valid && hit.value > 0.5, "engine restore keeps map data");
}

void test_platform_footprint() {
    TilePyramid pyramid;
    UpdaterConfig config;
    config.clear_footprint = true;
    config.footprint_radius_m = 1.0;
    MapUpdater updater(pyramid, config);

    SensorFrame frame;
    frame.pose = Pose2D{0.0, 0.0, 0.0};
    updater.apply(frame);

    const CellValue v = pyramid.query(0, 0.5, 0.0, Layer::Occupancy);
    expect(v.valid, "footprint cell valid");
    expect(v.value < 0.1, "footprint cell is free");
}

void test_endpoint_cell_not_marked_free() {
    TilePyramid pyramid;
    MapUpdater updater(pyramid);

    SensorFrame frame;
    frame.pose = Pose2D{0.0, 0.0, 0.0};
    RayReturn ret;
    ret.x = 1000.0;   // L6，单条远场观测
    ret.y = 0.0;
    ret.z = 60.0;
    ret.hit = true;
    frame.returns.push_back(ret);

    updater.apply(frame);

    // 端点 cell 不能被最后一个自由采样点抵消；单次命中应大于 0.65。
    const CellValue hit = pyramid.query(6, 1000.05, 0.0, Layer::Occupancy);
    expect(hit.valid, "far endpoint valid");
    expect(hit.value > 0.65, "far endpoint is occupied after one hit");

    const CellValue elev = pyramid.query(6, 1000.05, 0.0, Layer::Elevation);
    expect(elev.valid && std::abs(elev.value - 60.0) < 0.2, "far endpoint elevation");
}

void test_parent_aggregation_four_children() {
    TilePyramid pyramid;
    const int local = 10;

    for (int ty = 0; ty < 2; ++ty) {
        for (int tx = 0; tx < 2; ++tx) {
            const TileKey key{0, tx, ty};
            Tile& tile = pyramid.ensure(key);
            tile.ensureLayer(Layer::Occupancy);
            tile.occ()[Tile::index(local, local)] = encodeLogOdds(2.0);
            pyramid.markDirty(key);
        }
    }

    pyramid.rebuildParents();
    const TileKey parent_key{1, 0, 0};
    expect(pyramid.contains(parent_key), "parent tile created");

    for (int ty = 0; ty < 2; ++ty) {
        for (int tx = 0; tx < 2; ++tx) {
            const double x = tx * 25.6 + (local + 0.5) * 0.1;
            const double y = ty * 25.6 + (local + 0.5) * 0.1;
            const CellValue v = pyramid.query(1, x, y, Layer::Occupancy);
            expect(v.valid, "parent cell valid");
            expect(v.value > 0.5, "parent cell occupancy > 0.5");
        }
    }
}

void test_snapshot_and_rate() {
    EngineConfig config;
    config.publish_hz = 1.0;
    MapEngine engine(config);

    SensorFrame frame;
    frame.pose = Pose2D{0.0, 0.0, 0.0};
    RayReturn ret;
    ret.x = 5.0;
    ret.y = 0.0;
    ret.z = 1.0;
    ret.hit = true;
    frame.returns.push_back(ret);
    engine.ingest(frame);

    MapSnapshot snapshot;
    expect(engine.tick(0ull, &snapshot), "first tick publishes");
    const uint64_t first_id = snapshot.id;
    expect(first_id > 0, "first snapshot id is positive");
    expect(snapshot.total_tiles > 0, "snapshot has tiles");
    expect(snapshot.changed_tiles > 0, "snapshot has changes");
    expect(snapshot.total_bytes > 0, "snapshot reports memory");

    expect(!engine.tick(500000000ull, &snapshot), "tick at 0.5 s does not publish");
    expect(engine.tick(1000000000ull, &snapshot), "tick at 1.0 s publishes");
    expect(snapshot.id > first_id, "snapshot id increments monotonically");
}

void test_unknown_query() {
    TilePyramid pyramid;
    const CellValue v = pyramid.query(6, 5000.0, 5000.0, Layer::Occupancy);
    expect(!v.valid, "unknown far query is invalid");
}

} // namespace

int main() {
    test_geometry();
    test_tile_layers();
    test_ray_update();
    test_pyramid_copy_and_restore();
    test_platform_footprint();
    test_endpoint_cell_not_marked_free();
    test_parent_aggregation_four_children();
    test_snapshot_and_rate();
    test_unknown_query();

    if (failures == 0) {
        std::cout << "All map_core tests passed.\n";
        return 0;
    }
    std::cerr << failures << " test(s) failed.\n";
    return 1;
}
