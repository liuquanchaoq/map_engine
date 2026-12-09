#include "map_core/scheduler.h"
#include "map_core/targets.h"
#include "map_io/clf_loader.h"
#include "map_sim/sim_prior.h"
#include "map_sim/sim_sensors.h"
#include "map_sim/sim_world.h"

#include <QApplication>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFont>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPen>
#include <QPolygonF>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QStatusBar>
#include <QStringList>
#include <QStyleFactory>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace mapcore;
using namespace mapsim;

namespace {

constexpr double kPi = 3.14159265358979323846;

enum LayerFlag : int {
    kShowOccupancy = 1 << 0,
    kShowElevation = 1 << 1,
    kShowSemantic  = 1 << 2,
    kShowCoverage  = 1 << 3,
    kShowTargets   = 1 << 4
};

QColor targetColor(uint8_t cls) {
    switch (static_cast<TargetClass>(cls)) {
    case TargetClass::Vehicle: return QColor(255, 90, 90);
    case TargetClass::Person:  return QColor(90, 220, 255);
    case TargetClass::Drone:   return QColor(255, 130, 255);
    default:                   return QColor(255, 210, 80);
    }
}

inline void blend(int* r, int* g, int* b, int nr, int ng, int nb, double alpha) {
    *r = static_cast<int>((*r) * (1.0 - alpha) + nr * alpha);
    *g = static_cast<int>((*g) * (1.0 - alpha) + ng * alpha);
    *b = static_cast<int>((*b) * (1.0 - alpha) + nb * alpha);
}

SimConfig viewerSimConfig() {
    SimConfig config;
    config.duration_sec = 60.0;
    return config;
}

EngineConfig viewerEngineConfig(bool dataset_mode) {
    EngineConfig config;
    config.publish_hz = 1.0;
    config.updater.clear_footprint = true;
    config.updater.footprint_radius_m = 1.5;
    config.updater.free_skip_occupied = dataset_mode;
    return config;
}

// 模拟会话：实时推进 + 录制帧 + 5 s 检查点，支持时间轴回放。
class SimSession {
public:
    // 默认：空白会话，等待用户在界面里选择数据集。
    SimSession() : SimSession(std::vector<std::string>{}, std::string(), false) {}

    // true 启动内置仿真，false 为空白会话。
    explicit SimSession(bool simulation_start)
        : SimSession(std::vector<std::string>{}, std::string(), simulation_start) {}

    // 无数据且 simulation_start=true 时启动内置仿真；否则为空白会话。
    SimSession(const std::string& dataset_path, const std::string& map_path,
               bool simulation_start = false)
        : SimSession(dataset_path.empty() ? std::vector<std::string>{}
                                          : std::vector<std::string>{dataset_path},
                      map_path, simulation_start) {}

    // 多数据集：所有帧合并进同一张地图，按顺序叠加建图。
    SimSession(const std::vector<std::string>& dataset_paths,
               const std::string& map_path,
               bool simulation_start = false)
        : config_(viewerSimConfig()),
          world_(World::urban()),
          source_(config_, world_),
          engine_(viewerEngineConfig(!dataset_paths.empty() || !map_path.empty())),
          replay_engine_(viewerEngineConfig(!dataset_paths.empty() || !map_path.empty())) {
        if (!dataset_paths.empty()) {
            loadDatasets(dataset_paths);
        } else if (!map_path.empty()) {
            loadMap(map_path);
        } else if (simulation_start) {
            seedDemPrior(engine_.pyramid(), world_);
        } else {
            empty_mode_ = true;
            finished_ = true;
        }
        recorded_.reserve(dataset_mode_
            ? recorded_.size() + 1
            : static_cast<std::size_t>(durationFrames()) + 1);
        checkpoints_.reserve(16);
        checkpoints_.emplace_back(
            Checkpoint{0, engine_.pyramid(), targets_, PoseSample{}});
    }

    bool advance() {
        if (replaying_ || finished_) {
            return false;
        }

        if (dataset_mode_) {
            if (frame_ >= static_cast<int>(recorded_.size())) {
                finished_ = true;
                return false;
            }
            const SimSample& sample = recorded_[frame_];
            const int frame_number = frame_ + 1;
            ingestInto(engine_, targets_, sample, frame_number, &last_snapshot_);
            last_ins_ = sample.ins;
            frame_ = frame_number;
        } else {
            SimSample sample;
            if (!source_.next(&sample)) {
                finished_ = true;
                return false;
            }
            recorded_.push_back(sample);
            const int frame_number = static_cast<int>(recorded_.size());
            ingestInto(engine_, targets_, sample, frame_number, &last_snapshot_);
            last_ins_ = sample.ins;
            frame_ = frame_number;
        }

        if (frame_ % checkpoint_interval_ == 0) {
            checkpoints_.emplace_back(
                Checkpoint{frame_, engine_.pyramid(), targets_, last_ins_});
        }
        return true;
    }

    bool stepReplay() {
        if (!replaying_ || replay_frame_ >= static_cast<int>(recorded_.size())) {
            return false;
        }
        const SimSample& sample = recorded_[replay_frame_];
        ingestInto(replay_engine_, replay_targets_, sample, replay_frame_ + 1, nullptr);
        last_ins_ = sample.ins;
        ++replay_frame_;
        return true;
    }

    void seekTo(int target_frame) {
        if (recorded_.empty()) {
            return;
        }

        target_frame = std::max(0, std::min(
            target_frame, static_cast<int>(recorded_.size())));

        const Checkpoint* checkpoint = &checkpoints_.front();
        for (const auto& candidate : checkpoints_) {
            if (candidate.frame <= target_frame) {
                checkpoint = &candidate;
            } else {
                break;
            }
        }

        replay_engine_.restore(checkpoint->pyramid);
        replay_targets_ = checkpoint->targets;
        last_ins_ = checkpoint->ins;
        replay_frame_ = checkpoint->frame;

        for (int i = checkpoint->frame; i < target_frame; ++i) {
            ingestInto(replay_engine_, replay_targets_, recorded_[i], i + 1, nullptr);
            last_ins_ = recorded_[i].ins;
            replay_frame_ = i + 1;
        }
        if (target_frame > checkpoint->frame) {
            replay_engine_.tick(last_ins_.stamp_ns, nullptr);
        }

        replaying_ = true;
    }

    const TilePyramid& pyramid() const {
        return replaying_ ? replay_engine_.pyramid() : engine_.pyramid();
    }
    const TargetStore& targets() const {
        return replaying_ ? replay_targets_ : targets_;
    }

    double timeSec() const {
        return static_cast<double>(frame()) / config_.map_hz;
    }
    int frame() const { return replaying_ ? replay_frame_ : frame_; }
    int durationFrames() const {
        if (dataset_mode_) {
            return static_cast<int>(recorded_.size());
        }
        return static_cast<int>(
            std::lround(config_.duration_sec * config_.map_hz));
    }
    double mapHz() const { return config_.map_hz; }
    bool datasetMode() const { return dataset_mode_; }
    bool mapMode() const { return map_mode_; }
    const std::string& datasetError() const { return dataset_error_; }

    bool hasBounds() const { return has_bounds_; }
    void bounds(double* min_x, double* min_y,
                double* max_x, double* max_y) const {
        if (min_x) *min_x = min_x_;
        if (min_y) *min_y = min_y_;
        if (max_x) *max_x = max_x_;
        if (max_y) *max_y = max_y_;
    }
    int recordedFrames() const {
        return static_cast<int>(recorded_.size());
    }
    int checkpointCount() const {
        return static_cast<int>(checkpoints_.size());
    }
    bool isReplaying() const { return replaying_; }
    bool finished() const { return finished_; }
    bool emptyMode() const { return empty_mode_; }
    int datasetCount() const { return static_cast<int>(dataset_names_.size()); }
    const std::vector<std::string>& datasetNames() const { return dataset_names_; }
    const PoseSample& lastIns() const { return last_ins_; }
    const MapSnapshot& lastSnapshot() const { return last_snapshot_; }

private:
    struct Checkpoint {
        int frame = 0;
        TilePyramid pyramid;
        TargetStore targets;
        PoseSample ins;
    };

    // 多个数据集的帧合并成一条时间序列，共用同一个引擎，
    // 后加载的数据集叠加到已有地图上。
    void loadDatasets(const std::vector<std::string>& paths) {
        dataset_mode_ = true;
        empty_mode_ = false;
        finished_ = false;
        recorded_.clear();
        dataset_names_.clear();
        dataset_error_.clear();
        has_bounds_ = false;

        // 各数据集时间基准不同，拼接时重定基准，保证时间戳单调递增。
        int64_t shift_ns = 0;
        uint64_t prev_last_ns = 0;
        for (const auto& path : paths) {
            const mapio::ClfDataset data = mapio::loadClf(path);
            if (!data.ok) {
                if (!dataset_error_.empty()) dataset_error_ += "\n";
                dataset_error_ += path + ": " + data.error;
                continue;
            }
            if (data.frames.empty()) {
                continue;
            }
            if (!recorded_.empty()) {
                shift_ns = static_cast<int64_t>(prev_last_ns + 100000000ull) -
                           static_cast<int64_t>(data.frames.front().stamp_ns);
            }
            for (const auto& frame : data.frames) {
                SimSample sample;
                sample.lidar = frame;
                sample.lidar.stamp_ns =
                    static_cast<uint64_t>(static_cast<int64_t>(frame.stamp_ns) + shift_ns);
                sample.ins.stamp_ns = sample.lidar.stamp_ns;
                sample.ins.pose = frame.pose;
                sample.ins.geo_referenced = true;
                recorded_.push_back(std::move(sample));
            }
            prev_last_ns = recorded_.back().lidar.stamp_ns;
            dataset_names_.push_back(path);

            if (!has_bounds_) {
                min_x_ = data.min_x;
                min_y_ = data.min_y;
                max_x_ = data.max_x;
                max_y_ = data.max_y;
                has_bounds_ = true;
            } else {
                min_x_ = std::min(min_x_, data.min_x);
                min_y_ = std::min(min_y_, data.min_y);
                max_x_ = std::max(max_x_, data.max_x);
                max_y_ = std::max(max_y_, data.max_y);
            }
        }

        if (recorded_.empty()) {
            empty_mode_ = true;
            finished_ = true;
            return;
        }

        // 大数据集按总帧数自适应检查点间隔，避免回放历史占用过多内存。
        checkpoint_interval_ = std::max(
            50, static_cast<int>(recorded_.size() / 40));
    }

    // 加载 ply_map 导出的 P5 地图，按注释里的 origin/resolution 还原世界坐标。
    void loadMap(const std::string& path) {
        map_mode_ = true;
        dataset_mode_ = true;
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            dataset_error_ = "无法打开地图: " + path;
            finished_ = true;
            return;
        }

        std::string magic;
        in >> magic;
        if (magic != "P5") {
            dataset_error_ = "只支持 P5 PGM: " + path;
            finished_ = true;
            return;
        }

        int width = 0;
        int height = 0;
        int max_value = 0;
        double origin_x = 0.0;
        double origin_y = 0.0;
        double res = kBaseResolution;

        std::string token;
        while (in >> token) {
            if (!token.empty() && token[0] == '#') {
                std::string comment;
                std::getline(in, comment);
                std::istringstream stream(comment);
                std::string key;
                stream >> key;
                if (key == "origin") {
                    stream >> origin_x >> origin_y;
                } else if (key == "resolution") {
                    stream >> res;
                }
                continue;
            }
            if (width == 0) {
                width = std::stoi(token);
            } else if (height == 0) {
                height = std::stoi(token);
            } else {
                max_value = std::stoi(token);
                break;
            }
        }
        if (width <= 0 || height <= 0 || max_value <= 0) {
            dataset_error_ = "PGM 头无效: " + path;
            finished_ = true;
            return;
        }
        in.get(); // maxval 后的单个空白

        std::vector<uint8_t> pixels(static_cast<std::size_t>(width) * height);
        in.read(reinterpret_cast<char*>(pixels.data()),
                static_cast<std::streamsize>(pixels.size()));
        if (static_cast<std::size_t>(in.gcount()) != pixels.size()) {
            dataset_error_ = "PGM 数据不完整: " + path;
            finished_ = true;
            return;
        }

        std::unordered_map<TileKey, char, TileKeyHash> touched;
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                const uint8_t gray = pixels[static_cast<std::size_t>(row) * width + col];
                if (gray != 0 && gray != 190 && gray != 255) {
                    continue;
                }
                const double x = origin_x + (col + 0.5) * res;
                const double y = origin_y + (height - 1 - row + 0.5) * res;
                const TileKey key = tileKeyForPoint(0, x, y);
                const int ix = cellIndexForWorld(key, x);
                const int iy = cellIndexForWorldY(key, y);
                if (ix < 0 || ix >= kTileSize || iy < 0 || iy >= kTileSize) {
                    continue;
                }
                Tile& tile = engine_.pyramid().ensure(key);
                tile.ensureLayer(Layer::Occupancy);
                const int16_t value = gray == 0 ? encodeLogOdds(2.0)
                                    : gray == 255 ? encodeLogOdds(-2.0)
                                                  : encodeLogOdds(0.4);
                tile.occ()[Tile::index(ix, iy)] = value;
                tile.setLastUpdateNs(1);
                touched[key] = 1;
            }
        }
        for (const auto& item : touched) {
            engine_.pyramid().markDirty(item.first);
        }
        engine_.tick(1, &last_snapshot_);

        min_x_ = origin_x;
        min_y_ = origin_y;
        max_x_ = origin_x + width * res;
        max_y_ = origin_y + height * res;
        has_bounds_ = true;
        finished_ = true;
        frame_ = 0;
        last_ins_.stamp_ns = 1;
    }

    void ingestInto(MapEngine& engine, TargetStore& store,
                    const SimSample& sample, int frame_number,
                    MapSnapshot* snapshot) {
        engine.ingest(sample.lidar);
        // 动态目标只进入矢量目标表，不写语义栅格，避免过期目标留下“鬼影”。
        for (const auto& det : sample.detections) {
            store.ingest(det);
        }
        if (frame_number % 10 == 0) {
            engine.tick(sample.ins.stamp_ns, snapshot);
            store.prune(sample.ins.stamp_ns, 5000000000ull);
        }
    }

    SimConfig config_;
    World world_;
    SimSensorSource source_;
    MapEngine engine_;
    TargetStore targets_;
    MapEngine replay_engine_;
    TargetStore replay_targets_;
    std::vector<SimSample> recorded_;
    std::vector<Checkpoint> checkpoints_;
    PoseSample last_ins_;
    MapSnapshot last_snapshot_;
    int frame_ = 0;
    int replay_frame_ = 0;
    int checkpoint_interval_ = 50;
    bool replaying_ = false;
    bool finished_ = false;
    bool dataset_mode_ = false;
    bool map_mode_ = false;
    bool empty_mode_ = false;
    std::vector<std::string> dataset_names_;
    std::string dataset_error_;
    bool has_bounds_ = false;
    double min_x_ = 0.0;
    double min_y_ = 0.0;
    double max_x_ = 0.0;
    double max_y_ = 0.0;
};

class MapViewWidget : public QWidget {
public:
    explicit MapViewWidget(SimSession* session, QWidget* parent = nullptr)
        : QWidget(parent), session_(session) {
        setAttribute(Qt::WA_OpaquePaintEvent);
        setFocusPolicy(Qt::StrongFocus);
        flags_ = kShowOccupancy | kShowSemantic | kShowTargets;
    }

    void setSession(SimSession* session) {
        session_ = session;
        cache_.clear();
        panel_rows_.clear();
        selected_target_id_ = 0;
        update();
    }

    void invalidateCache() {
        cache_.clear();
        update();
    }

    void setLevel(int level) {
        const int clamped = std::max(0, std::min(kLevelCount - 1, level));
        if (clamped != level_) {
            level_ = clamped;
            // 切换层级时给出一个“能看到约 4 个瓦片”的默认缩放。
            if (width() > 0) {
                const double span = levelTileSpan(level_);
                scale_ = std::max(0.02, std::min(30.0, width() / (4.0 * span)));
            }
        }
        update();
    }

    void setLayerFlags(int flags) {
        flags_ = flags;
        update();
    }

    void resetView() {
        center_ = QPointF(200.0, 0.0);
        scale_ = width() > 0
            ? std::max(0.02, std::min(30.0,
                  width() / (4.0 * levelTileSpan(level_))))
            : 1.0;
        update();
    }

    void fitFull() {
        center_ = QPointF(2500.0, 0.0);
        scale_ = std::max(0.01, width() / 6200.0);
        level_ = 6;
        update();
    }

    void fitToBounds(double min_x, double min_y, double max_x, double max_y) {
        const double span_x = std::max(1.0, max_x - min_x);
        const double span_y = std::max(1.0, max_y - min_y);
        center_ = QPointF((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
        const double margin = 1.12;
        scale_ = std::min(width() / (span_x * margin),
                          height() / (span_y * margin));
        scale_ = std::max(0.02, std::min(80.0, scale_));
        update();
    }

    int level() const { return level_; }
    double zoom() const { return scale_; }
    double centerX() const { return center_.x(); }
    double centerY() const { return center_.y(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.fillRect(rect(), QColor(18, 18, 22));

        if (!session_) {
            painter.setPen(QColor(230, 230, 230));
            painter.drawText(rect(), Qt::AlignCenter, "没有地图数据");
            return;
        }

        const double span = levelTileSpan(level_);
        const double half_w = width() / (2.0 * scale_);
        const double half_h = height() / (2.0 * scale_);
        const double x_min = center_.x() - half_w;
        const double x_max = center_.x() + half_w;
        const double y_min = center_.y() - half_h;
        const double y_max = center_.y() + half_h;

        const int tx0 = static_cast<int>(std::floor(x_min / span));
        const int tx1 = static_cast<int>(std::floor(x_max / span));
        const int ty0 = static_cast<int>(std::floor(y_min / span));
        const int ty1 = static_cast<int>(std::floor(y_max / span));

        const long long visible_tiles =
            static_cast<long long>(tx1 - tx0 + 1) * (ty1 - ty0 + 1);
        if (visible_tiles > 4096) {
            painter.setPen(QColor(200, 200, 200));
            painter.drawText(rect(), Qt::AlignCenter,
                             "当前层级可见瓦片过多，请放大或切换到更高层级");
        } else {
            painter.setRenderHint(QPainter::SmoothPixmapTransform, false);
            for (int ty = ty0; ty <= ty1; ++ty) {
                for (int tx = tx0; tx <= tx1; ++tx) {
                    const TileKey key{level_, tx, ty};
                    const Tile* tile = session_->pyramid().find(key);
                    if (!tile) {
                        continue;
                    }
                    const QImage image = imageForTile(key, *tile, flags_);
                    const QRectF target_rect(
                        worldToScreen(tileOriginX(key), tileOriginY(key) + span),
                        QSizeF(span * scale_, span * scale_));
                    // 对齐到整数像素并向外取整，避免相邻瓦片间的亚像素缝隙。
                    const QRect pixel_rect(
                        static_cast<int>(std::floor(target_rect.left())),
                        static_cast<int>(std::floor(target_rect.top())),
                        static_cast<int>(std::ceil(target_rect.right()) -
                                         std::floor(target_rect.left())),
                        static_cast<int>(std::ceil(target_rect.bottom()) -
                                         std::floor(target_rect.top())));
                    painter.drawImage(pixel_rect, image);
                }
            }
        }

        painter.setRenderHint(QPainter::Antialiasing, true);
        drawPlatform(painter);
        if (flags_ & kShowTargets) {
            drawTargets(painter);
            drawTargetPanel(painter);
        } else {
            panel_rows_.clear();
        }
        drawScaleBar(painter);
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            const QPointF click(event->pos());
            for (const auto& row : panel_rows_) {
                if (row.rect.contains(click)) {
                    locateTarget(row.id);
                    return;
                }
            }
            dragging_ = true;
            last_mouse_ = event->pos();
        }
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (!dragging_) {
            return;
        }
        const QPoint delta = event->pos() - last_mouse_;
        last_mouse_ = event->pos();
        center_.rx() -= delta.x() / scale_;
        center_.ry() += delta.y() / scale_;
        update();
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            dragging_ = false;
        }
    }

    void wheelEvent(QWheelEvent* event) override {
        const double factor = event->angleDelta().y() > 0 ? 1.2 : 0.8333333;
        const QPointF cursor = event->position();
        const QPointF before = screenToWorld(cursor.x(), cursor.y());
        scale_ = std::max(0.02, std::min(30.0, scale_ * factor));
        const QPointF after = screenToWorld(cursor.x(), cursor.y());
        center_ += before - after;
        update();
    }

private:
    struct CachedImage {
        QImage image;
        uint64_t stamp = 0;
        int flags = 0;
    };

    struct PanelRow {
        QRectF rect;
        uint32_t id = 0;
    };

    void locateTarget(uint32_t id) {
        const auto snapshot = session_->targets().snapshot();
        for (const auto& target : snapshot) {
            if (target.id == id) {
                selected_target_id_ = id;
                center_ = QPointF(target.x, target.y);
                update();
                return;
            }
        }
    }

    QPointF worldToScreen(double x, double y) const {
        return QPointF(width() * 0.5 + (x - center_.x()) * scale_,
                       height() * 0.5 - (y - center_.y()) * scale_);
    }

    QPointF screenToWorld(double sx, double sy) const {
        return QPointF(center_.x() + (sx - width() * 0.5) / scale_,
                       center_.y() - (sy - height() * 0.5) / scale_);
    }

    QImage imageForTile(const TileKey& key, const Tile& tile, int flags) {
        auto it = cache_.find(key);
        if (it != cache_.end() &&
            it->second.flags == flags &&
            it->second.stamp == tile.lastUpdateNs()) {
            return it->second.image;
        }

        CachedImage cached;
        cached.image = renderTile(tile, flags);
        cached.stamp = tile.lastUpdateNs();
        cached.flags = flags;
        cache_[key] = cached;
        return cached.image;
    }

    QImage renderTile(const Tile& tile, int flags) const {
        QImage image(kTileSize, kTileSize, QImage::Format_ARGB32);
        image.fill(Qt::transparent);

        const int16_t* occ = tile.occ();
        const int16_t* elev = tile.elev();
        const uint8_t* sem = tile.sem();
        const uint8_t* cov = tile.cov();

        for (int iy = 0; iy < kTileSize; ++iy) {
            // 图像第 0 行对应瓦片北侧（局部 y=255），因此按行翻转。
            QRgb* line = reinterpret_cast<QRgb*>(image.scanLine(kTileSize - 1 - iy));
            for (int ix = 0; ix < kTileSize; ++ix) {
                const int index = Tile::index(ix, iy);
                int r = 40;
                int g = 40;
                int b = 40;
                int a = 0;   // 未知区域透明，露出背景

                if ((flags & kShowOccupancy) && occ &&
                    occ[index] != kNoData16) {
                    const double probability =
                        logOddsToProbability(decodeLogOdds(occ[index]));
                    if (probability >= 0.55) {
                        r = 175; g = 48; b = 48;
                    } else if (probability <= 0.45) {
                        r = 226; g = 226; b = 220;
                    } else {
                        r = 115; g = 115; b = 115;
                    }
                    a = 255;
                }

                auto ensure_visible = [&]() {
                    if (a == 0) {
                        r = 200; g = 200; b = 200; a = 255;
                    }
                };

                if ((flags & kShowElevation) && elev &&
                    elev[index] != kNoData16) {
                    ensure_visible();
                    const double z = static_cast<double>(elev[index]) / 10.0;
                    const double t = std::max(0.0, std::min(1.0, (z + 5.0) / 70.0));
                    int er = 60, eg = 120, eb = 255;
                    if (t < 0.25) {
                        er = 60; eg = 120; eb = 255;
                    } else if (t < 0.5) {
                        er = 60; eg = 220; eb = 200;
                    } else if (t < 0.75) {
                        er = 240; eg = 220; eb = 80;
                    } else {
                        er = 240; eg = 80; eb = 50;
                    }
                    blend(&r, &g, &b, er, eg, eb, 0.45);
                }

                if ((flags & kShowSemantic) && sem && sem[index] != 0) {
                    ensure_visible();
                    const uint8_t s = sem[index];
                    int sr = 255, sg = 210, sb = 80;
                    if (s & (1u << 1)) {        // 车辆
                        sr = 255; sg = 90; sb = 90;
                    } else if (s & (1u << 2)) { // 人员
                        sr = 90; sg = 220; sb = 255;
                    } else if (s & (1u << 3)) { // 无人机
                        sr = 255; sg = 130; sb = 255;
                    } else if (s & (1u << 0)) { // 建筑
                        sr = 235; sg = 160; sb = 70;
                    }
                    blend(&r, &g, &b, sr, sg, sb, 0.78);
                }

                if ((flags & kShowCoverage) && cov && cov[index] > 0) {
                    ensure_visible();
                    // 覆盖层只做轻微蓝染，避免把自由空间整片盖成蓝色。
                    const double alpha = std::min(
                        0.16, std::log2(1.0 + static_cast<double>(cov[index])) * 0.05);
                    blend(&r, &g, &b, 90, 180, 255, alpha);
                }

                line[ix] = qRgba(r, g, b, a);
            }
        }

        // 瓦片边缘 3 像素带扩展：把边缘的透明像素用内侧已知像素填充，
        // 避免相邻瓦片拼接时出现一条透出背景的细线。
        auto copy_if_transparent = [&image](int dst_x, int dst_y,
                                            int src_x, int src_y) {
            if (qAlpha(image.pixel(dst_x, dst_y)) == 0) {
                image.setPixel(dst_x, dst_y, image.pixel(src_x, src_y));
            }
        };
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < kTileSize; ++i) {
                copy_if_transparent(i, k, i, k + 1);
                copy_if_transparent(i, kTileSize - 1 - k,
                                    i, kTileSize - 2 - k);
                copy_if_transparent(k, i, k + 1, i);
                copy_if_transparent(kTileSize - 1 - k, i,
                                    kTileSize - 2 - k, i);
            }
        }
        return image;
    }

    void drawPlatform(QPainter& painter) const {
        const PoseSample& ins = session_->lastIns();
        const QPointF point = worldToScreen(ins.pose.x, ins.pose.y);
        if (point.x() < -20 || point.x() > width() + 20 ||
            point.y() < -20 || point.y() > height() + 20) {
            return;
        }

        const double heading = -ins.pose.yaw; // 屏幕 y 向下
        auto rotated = [&](double fx, double fy) {
            const double dx = fx * std::cos(heading) - fy * std::sin(heading);
            const double dy = fx * std::sin(heading) + fy * std::cos(heading);
            return QPointF(point.x() + dx, point.y() + dy);
        };

        QPolygonF triangle;
        triangle << rotated(13.0, 0.0)
                 << rotated(-7.0, -7.0)
                 << rotated(-7.0, 7.0);

        painter.setPen(QPen(QColor(20, 20, 20), 1.5));
        painter.setBrush(ins.geo_referenced ? QColor(255, 220, 60)
                                           : QColor(255, 150, 40));
        painter.drawPolygon(triangle);
    }

    void drawTargets(QPainter& painter) const {
        const auto snapshot = session_->targets().snapshot();
        QFont font = painter.font();
        font.setPointSize(9);
        painter.setFont(font);
        const QFontMetrics metrics(font);

        for (const auto& target : snapshot) {
            const QPointF point = worldToScreen(target.x, target.y);
            if (point.x() < -40 || point.x() > width() + 40 ||
                point.y() < -40 || point.y() > height() + 40) {
                continue;
            }

            const QColor color = targetColor(target.cls);
            const double sigma = std::sqrt(std::max(target.cov_xx, target.cov_yy));
            if (sigma > 0.01) {
                QColor ellipse_color = color;
                ellipse_color.setAlpha(110);
                painter.setPen(QPen(ellipse_color, 1.2));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(point, sigma * scale_, sigma * scale_);
            }

            painter.setPen(QPen(QColor(20, 20, 20), 2));
            painter.setBrush(color);
            painter.drawEllipse(point, 6.0, 6.0);

            if (target.id == selected_target_id_) {
                painter.setPen(QPen(QColor(255, 255, 255), 2.0));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(point, 10.0, 10.0);
            }

            const QString label = QString("#%1 %2")
                                      .arg(target.id)
                                      .arg(targetClassName(target.cls));
            const QRect text_rect = metrics.boundingRect(label);
            QRectF box(point.x() + 9, point.y() - text_rect.height() - 2,
                       text_rect.width() + 8, text_rect.height() + 4);
            // 标签靠近窗口边缘时向内收，避免被裁掉。
            if (box.right() > width() - 6) {
                box.moveLeft(width() - 6 - box.width());
            }
            if (box.left() < 6) {
                box.moveLeft(6);
            }
            if (box.top() < 6) {
                box.moveTop(6);
            }
            if (box.bottom() > height() - 6) {
                box.moveTop(height() - 6 - box.height());
            }
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(15, 15, 18, 205));
            painter.drawRoundedRect(box, 4, 4);
            painter.setPen(QColor(240, 240, 240));
            painter.drawText(box.adjusted(4, 0, -4, 0),
                             Qt::AlignVCenter | Qt::AlignLeft, label);
        }
    }

    void drawTargetPanel(QPainter& painter) const {
        panel_rows_.clear();
        auto snapshot = session_->targets().snapshot();
        if (snapshot.empty()) {
            return;
        }

        const PoseSample& ins = session_->lastIns();
        std::sort(snapshot.begin(), snapshot.end(),
                  [&](const TargetInstance& a, const TargetInstance& b) {
                      const double da = std::hypot(a.x - ins.pose.x, a.y - ins.pose.y);
                      const double db = std::hypot(b.x - ins.pose.x, b.y - ins.pose.y);
                      return da < db;
                  });

        QFont font = painter.font();
        font.setPointSize(9);
        painter.setFont(font);
        const int row_height = 18;
        const int rows = std::min<int>(5, static_cast<int>(snapshot.size()));
        const int panel_width = 220;
        const int panel_height = 24 + rows * row_height;
        const QRectF panel(12, 12, panel_width, panel_height);

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(15, 15, 18, 205));
        painter.drawRoundedRect(panel, 6, 6);

        painter.setPen(QColor(240, 240, 240));
        painter.drawText(QRectF(panel.left() + 10, panel.top() + 3,
                                panel.width() - 20, 16),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QString("目标 (%1)").arg(static_cast<int>(snapshot.size())));

        for (int i = 0; i < rows; ++i) {
            const TargetInstance& target = snapshot[i];
            const double distance = std::hypot(
                target.x - ins.pose.x, target.y - ins.pose.y);
            const QRectF row_rect(panel.left() + 6,
                                  panel.top() + 24 + i * row_height,
                                  panel.width() - 12, row_height);
            panel_rows_.push_back(PanelRow{row_rect, target.id});

            if (target.id == selected_target_id_) {
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor(40, 90, 60, 160));
                painter.drawRoundedRect(row_rect, 4, 4);
            }

            const QPointF dot(panel.left() + 14, row_rect.top() + 6);
            painter.setPen(Qt::NoPen);
            painter.setBrush(targetColor(target.cls));
            painter.drawEllipse(dot, 4, 4);

            const QString distance_text = distance >= 1000.0
                ? QString("%1 km").arg(distance / 1000.0, 0, 'f', 2)
                : QString("%1 m").arg(distance, 0, 'f', 0);
            const QString text = QString("#%1 %2  %3")
                                     .arg(target.id)
                                     .arg(targetClassName(target.cls))
                                     .arg(distance_text);
            painter.setPen(QColor(235, 235, 235));
            painter.drawText(QPointF(panel.left() + 24, row_rect.top() + 13),
                             text);
        }
    }

    void drawScaleBar(QPainter& painter) const {
        double meters = 120.0 / scale_;
        const double pow10 = std::pow(10.0, std::floor(std::log10(meters)));
        const double normalized = meters / pow10;
        double nice = 1.0;
        if (normalized >= 7.5) {
            nice = 10.0;
        } else if (normalized >= 3.5) {
            nice = 5.0;
        } else if (normalized >= 1.5) {
            nice = 2.0;
        }
        meters = nice * pow10;

        const double length = meters * scale_;
        const QPointF origin(20.0, height() - 28.0);
        painter.setPen(QPen(QColor(235, 235, 235), 2));
        painter.drawLine(origin, QPointF(origin.x() + length, origin.y()));
        painter.drawLine(origin, QPointF(origin.x(), origin.y() - 6));
        painter.drawLine(QPointF(origin.x() + length, origin.y()),
                         QPointF(origin.x() + length, origin.y() - 6));

        QString label;
        if (meters >= 1000.0) {
            label = QString("%1 km").arg(meters / 1000.0, 0, 'g', 3);
        } else {
            label = QString("%1 m").arg(meters, 0, 'g', 3);
        }
        painter.setPen(QColor(235, 235, 235));
        painter.drawText(QPointF(origin.x() + length + 8.0, origin.y() - 2.0), label);
    }

    SimSession* session_ = nullptr;
    int level_ = 2;
    int flags_ = 0;
    double scale_ = 1.5;
    QPointF center_{100.0, 0.0};
    bool dragging_ = false;
    QPoint last_mouse_;
    uint32_t selected_target_id_ = 0;
    mutable std::vector<PanelRow> panel_rows_;
    std::unordered_map<TileKey, CachedImage, TileKeyHash> cache_;
};

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);

    bool selftest = false;
    bool selftest_all_layers = false;
    int selftest_steps = 400;
    int selftest_level = 6;
    int selftest_seek = -1;
    bool selftest_click_target = false;
    bool start_simulation = false;
    std::vector<std::string> dataset_paths;
    std::string map_path;
    QString screenshot = "build/sim_view.png";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--selftest") {
            selftest = true;
        } else if (arg == "--steps" && i + 1 < argc) {
            selftest_steps = std::stoi(argv[++i]);
        } else if (arg == "--level" && i + 1 < argc) {
            selftest_level = std::stoi(argv[++i]);
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshot = QString::fromStdString(argv[++i]);
        } else if (arg == "--all-layers") {
            selftest_all_layers = true;
        } else if (arg == "--seek" && i + 1 < argc) {
            selftest_seek = std::stoi(argv[++i]);
        } else if (arg == "--click-target") {
            selftest_click_target = true;
        } else if (arg == "--sim") {
            start_simulation = true;
        } else if (arg == "--dataset" && i + 1 < argc) {
            dataset_paths.push_back(argv[++i]);
        } else if (arg == "--map" && i + 1 < argc) {
            map_path = argv[++i];
        }
    }

    if (selftest) {
        auto session = std::make_unique<SimSession>(dataset_paths, map_path, true);
        if (!session->datasetError().empty()) {
            std::fprintf(stderr, "%s\n", session->datasetError().c_str());
            return 1;
        }
        MapViewWidget view(session.get());
        view.resize(1280, 860);
        if (session->hasBounds()) {
            double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
            session->bounds(&min_x, &min_y, &max_x, &max_y);
            view.setLevel(session->mapMode() ? 0 : 2);
            view.fitToBounds(min_x, min_y, max_x, max_y);
        } else {
            view.resetView();
            view.setLevel(selftest_level);
            if (selftest_level >= 6) {
                view.fitFull();
                view.setLevel(selftest_level);
            }
        }
        int selftest_flags = kShowOccupancy | kShowSemantic | kShowTargets;
        if (selftest_all_layers) {
            selftest_flags |= kShowElevation | kShowCoverage;
        }
        view.setLayerFlags(selftest_flags);

        for (int i = 0; i < selftest_steps; ++i) {
            if (!session->advance()) {
                break;
            }
        }

        if (selftest_seek >= 0) {
            const auto seek_begin = std::chrono::steady_clock::now();
            session->seekTo(selftest_seek);
            const auto seek_end = std::chrono::steady_clock::now();
            const double seek_ms =
                std::chrono::duration<double, std::milli>(seek_end - seek_begin).count();
            view.invalidateCache();
            const char* mode = session->mapMode()
                ? "MAP"
                : session->datasetMode()
                    ? (session->isReplaying() ? "DATASET-REPLAY" : "DATASET")
                    : (session->isReplaying() ? "REPLAY" : "LIVE");
            std::printf("selftest seek: target=%d actual=%d mode=%s "
                        "seek_ms=%.1f checkpoints=%d\n",
                        selftest_seek, session->frame(), mode,
                        seek_ms, session->checkpointCount());
        }

        if (selftest_click_target) {
            // 先渲染一次以生成目标面板的行矩形，再模拟点击第一行（最近目标）。
            QImage warmup(view.size(), QImage::Format_ARGB32);
            warmup.fill(Qt::black);
            view.render(&warmup);
            QMouseEvent press(QEvent::MouseButtonPress, QPointF(100.0, 45.0),
                              Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
            QApplication::sendEvent(&view, &press);
            std::printf("selftest click-target: center=(%.1f, %.1f)\n",
                        view.centerX(), view.centerY());
        }

        QImage image(view.size(), QImage::Format_ARGB32);
        image.fill(Qt::black);
        view.render(&image);

        const bool ok = image.save(screenshot);
        const char* mode = session->mapMode()
            ? "MAP"
            : session->datasetMode()
                ? (session->isReplaying() ? "DATASET-REPLAY" : "DATASET")
                : (session->isReplaying() ? "REPLAY" : "LIVE");
        std::printf("selftest: frames=%d time=%.1fs mode=%s tiles=%zu targets=%zu "
                    "recorded=%d ckpt=%d screenshot=%s %s\n",
                    session->frame(), session->timeSec(), mode,
                    session->pyramid().tileCount(), session->targets().size(),
                    session->recordedFrames(), session->checkpointCount(),
                    screenshot.toStdString().c_str(), ok ? "ok" : "failed");
        return ok ? 0 : 1;
    }

    QMainWindow window;
    window.setWindowTitle("多尺度栅格地图模拟查看器");
    window.resize(1280, 860);
    QApplication::setStyle(QStyleFactory::create("Fusion"));

    auto* central = new QWidget(&window);
    auto* layout = new QVBoxLayout(central);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);

    auto session = std::make_unique<SimSession>(
        dataset_paths, map_path,
        start_simulation && dataset_paths.empty() && map_path.empty());
    if (!session->datasetError().empty()) {
        std::fprintf(stderr, "%s\n", session->datasetError().c_str());
    }
    std::vector<std::string> active_datasets = dataset_paths;
    std::string active_map = map_path;
    bool active_sim = start_simulation && dataset_paths.empty() && map_path.empty();

    auto* toolbar = new QHBoxLayout();
    auto* open_button = new QPushButton("打开数据集…", central);
    auto* add_button = new QPushButton("添加数据集…", central);
    auto* clear_button = new QPushButton("清空", central);
    auto* sim_button = new QPushButton("仿真演示", central);
    toolbar->addWidget(open_button);
    toolbar->addWidget(add_button);
    toolbar->addWidget(clear_button);
    toolbar->addWidget(sim_button);
    toolbar->addWidget(clear_button);
    toolbar->addWidget(sim_button);
    toolbar->addWidget(new QLabel("层级:", central));

    auto* level_box = new QComboBox(central);
    for (int level = 0; level < kLevelCount; ++level) {
        level_box->addItem(QString("L%1  %2 m")
                               .arg(level)
                               .arg(levelResolution(level), 0, 'f', 2));
    }
    level_box->setCurrentIndex(6);
    toolbar->addWidget(level_box);

    auto* occ_box = new QCheckBox("占据", central);
    auto* elev_box = new QCheckBox("高程", central);
    auto* sem_box = new QCheckBox("语义", central);
    auto* cov_box = new QCheckBox("覆盖", central);
    auto* target_box = new QCheckBox("目标", central);
    occ_box->setChecked(true);
    sem_box->setChecked(true);
    target_box->setChecked(true);
    toolbar->addWidget(occ_box);
    toolbar->addWidget(elev_box);
    toolbar->addWidget(sem_box);
    toolbar->addWidget(cov_box);
    toolbar->addWidget(target_box);

    auto* play_button = new QPushButton("暂停", central);
    auto* reset_button = new QPushButton("重新开始", central);
    auto* fit_button = new QPushButton("全景", central);
    toolbar->addWidget(play_button);
    toolbar->addWidget(reset_button);
    toolbar->addWidget(fit_button);
    toolbar->addStretch(1);

    layout->addLayout(toolbar);

    auto* timeline_row = new QHBoxLayout();
    timeline_row->addWidget(new QLabel("时间轴:", central));
    auto* timeline = new QSlider(Qt::Horizontal, central);
    timeline->setRange(0, session->durationFrames());
    timeline->setPageStep(10);
    timeline_row->addWidget(timeline, 1);
    auto* time_label = new QLabel(central);
    auto* mode_label = new QLabel("LIVE", central);
    mode_label->setStyleSheet("color:#0FDC78;font-weight:600;");
    timeline_row->addWidget(time_label);
    timeline_row->addWidget(mode_label);
    layout->addLayout(timeline_row);

    auto* hint = new QLabel(
        "未加载数据集：点击左上角「打开数据集…」，可一次选择多个 .clf 文件，"
        "它们会依次叠加到同一张地图里。",
        central);
    hint->setAlignment(Qt::AlignCenter);
    hint->setWordWrap(true);
    hint->setStyleSheet("color:#9aa4b2;font-size:14px;padding:6px;");
    layout->addWidget(hint);

    auto* view = new MapViewWidget(session.get(), central);
    view->setMinimumSize(800, 600);
    layout->addWidget(view, 1);

    window.setCentralWidget(central);

    auto* status = new QLabel(central);
    window.statusBar()->addWidget(status);

    auto flags = [&]() {
        int value = 0;
        if (occ_box->isChecked())    value |= kShowOccupancy;
        if (elev_box->isChecked())   value |= kShowElevation;
        if (sem_box->isChecked())    value |= kShowSemantic;
        if (cov_box->isChecked())    value |= kShowCoverage;
        if (target_box->isChecked()) value |= kShowTargets;
        return value;
    };

    auto update_status = [&]() {
        const SimSession& current = *session;
        const QString geo =
            current.lastIns().geo_referenced ? "REF" : "DEGRADED";
        QString mode;
        if (current.emptyMode()) {
            mode = "EMPTY";
            mode_label->setStyleSheet("color:#9AA4B2;font-weight:600;");
        } else if (current.mapMode()) {
            mode = "MAP";
            mode_label->setStyleSheet("color:#0FDC78;font-weight:600;");
        } else if (current.datasetMode()) {
            mode = current.isReplaying() ? "DATASET-REPLAY" : "DATASET";
            mode_label->setStyleSheet("color:#80C1FF;font-weight:600;");
        } else {
            mode = current.isReplaying() ? "REPLAY" : "LIVE";
            mode_label->setStyleSheet(mode == "LIVE"
                ? "color:#0FDC78;font-weight:600;"
                : "color:#EFAA17;font-weight:600;");
        }
        mode_label->setText(mode);
        hint->setVisible(current.emptyMode());

        QString datasets = "-";
        if (current.datasetCount() == 1) {
            datasets = "1";
        } else if (current.datasetCount() > 1) {
            datasets = QString("%1 叠加").arg(current.datasetCount());
        }
        status->setText(
            QString("%1  t=%2/%3 s  frame=%4/%5  sets=%6  L%7(%8 m)  tiles=%9  "
                    "mem=%10 MB  geo=%11  targets=%12  ckpt=%13  zoom=%14 px/m")
                .arg(mode)
                .arg(current.timeSec(), 0, 'f', 1)
                .arg(current.durationFrames() / current.mapHz(), 0, 'f', 0)
                .arg(current.frame())
                .arg(current.recordedFrames())
                .arg(datasets)
                .arg(view->level())
                .arg(levelResolution(view->level()), 0, 'f', 2)
                .arg(static_cast<qulonglong>(current.pyramid().tileCount()))
                .arg(current.pyramid().allocatedBytes() / 1048576.0, 0, 'f', 1)
                .arg(geo)
                .arg(static_cast<qulonglong>(current.targets().size()))
                .arg(current.checkpointCount())
                .arg(view->zoom(), 0, 'f', 2));
    };

    auto sync_timeline = [&](int frame) {
        QSignalBlocker blocker(timeline);
        timeline->setValue(frame);
        const double hz = session->mapHz();
        time_label->setText(QString("t=%1 / %2 s")
                               .arg(frame / hz, 0, 'f', 1)
                               .arg(session->durationFrames() / hz, 0, 'f', 0));
    };

    auto sync_flags = [&]() {
        view->setLayerFlags(flags());
        update_status();
    };

    auto apply_initial_view = [&]() {
        if (session->hasBounds()) {
            double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
            session->bounds(&min_x, &min_y, &max_x, &max_y);
            level_box->setCurrentIndex(session->mapMode() ? 0 : 2);
            view->fitToBounds(min_x, min_y, max_x, max_y);
        } else {
            level_box->setCurrentIndex(6);
            view->fitFull();
        }
    };

    QObject::connect(level_box, QOverload<int>::of(&QComboBox::currentIndexChanged),
                     [&](int index) {
                         view->setLevel(index);
                         update_status();
                     });
    QObject::connect(occ_box, &QCheckBox::toggled, [&](bool) { sync_flags(); });
    QObject::connect(elev_box, &QCheckBox::toggled, [&](bool) { sync_flags(); });
    QObject::connect(sem_box, &QCheckBox::toggled, [&](bool) { sync_flags(); });
    QObject::connect(cov_box, &QCheckBox::toggled, [&](bool) { sync_flags(); });
    QObject::connect(target_box, &QCheckBox::toggled, [&](bool) { sync_flags(); });

    bool running = true;

    QTimer seek_timer;
    seek_timer.setSingleShot(true);
    seek_timer.setInterval(250);

    QObject::connect(timeline, &QSlider::valueChanged, [&](int value) {
        const double hz = session->mapHz();
        time_label->setText(QString("t=%1 / %2 s")
                               .arg(value / hz, 0, 'f', 1)
                               .arg(session->durationFrames() / hz, 0, 'f', 0));
        seek_timer.start();
    });

    QObject::connect(&seek_timer, &QTimer::timeout, [&]() {
        const int target = timeline->value();
        if (target == session->frame()) {
            return;
        }
        running = false;
        play_button->setText("播放");
        session->seekTo(target);
        view->invalidateCache();
        sync_timeline(session->frame());
        update_status();
    });

    QTimer timer;
    timer.setInterval(100);

    auto reload_session = [&]() {
        seek_timer.stop();
        view->setSession(session.get());
        timeline->setRange(0, session->durationFrames());
        sync_timeline(0);
        apply_initial_view();
        view->invalidateCache();
        running = !session->emptyMode();
        play_button->setText(session->emptyMode() ? "播放" : "暂停");
        if (running) {
            timer.start();
        } else {
            timer.stop();
        }
        update_status();
    };

    auto pick_dataset_files = [&]() {
        QString dir =
            QDir(QCoreApplication::applicationDirPath() + "/../data").absolutePath();
        if (!QDir(dir).exists()) {
            dir = QDir("data").absolutePath();
        }
        if (!QDir(dir).exists()) {
            dir = QDir::currentPath();
        }
        return QFileDialog::getOpenFileNames(
            &window, "选择 .clf 数据集（可多选）", dir,
            "Carmen 激光日志 (*.clf);;所有文件 (*)");
    };

    auto load_selected = [&](const std::vector<std::string>& paths) {
        auto next = std::make_unique<SimSession>(paths, std::string());
        const std::string error = next->datasetError();
        session = std::move(next);
        active_datasets = paths;
        active_map.clear();
        active_sim = false;
        reload_session();
        if (!error.empty()) {
            QMessageBox::warning(&window, "部分数据集加载失败",
                                 QString::fromStdString(error));
        }
    };

    QObject::connect(open_button, &QPushButton::clicked, [&]() {
        const QStringList files = pick_dataset_files();
        if (files.isEmpty()) {
            return;
        }
        std::vector<std::string> paths;
        paths.reserve(static_cast<std::size_t>(files.size()));
        for (const auto& file : files) {
            paths.push_back(file.toStdString());
        }
        load_selected(paths);
    });

    QObject::connect(add_button, &QPushButton::clicked, [&]() {
        const QStringList files = pick_dataset_files();
        if (files.isEmpty()) {
            return;
        }
        std::vector<std::string> paths = active_datasets;
        for (const auto& file : files) {
            const std::string path = file.toStdString();
            if (std::find(paths.begin(), paths.end(), path) == paths.end()) {
                paths.push_back(path);
            }
        }
        load_selected(paths);
    });

    QObject::connect(clear_button, &QPushButton::clicked, [&]() {
        session = std::make_unique<SimSession>(false);
        active_datasets.clear();
        active_map.clear();
        active_sim = false;
        reload_session();
    });

    QObject::connect(sim_button, &QPushButton::clicked, [&]() {
        session = std::make_unique<SimSession>(true);
        active_datasets.clear();
        active_map.clear();
        active_sim = true;
        reload_session();
    });

    QObject::connect(&timer, &QTimer::timeout, [&]() {
        if (!running) {
            return;
        }
        const bool advanced = session->isReplaying()
            ? session->stepReplay()
            : session->advance();
        if (!advanced) {
            running = false;
            play_button->setText("完成");
            update_status();
            return;
        }
        if (!timeline->isSliderDown()) {
            sync_timeline(session->frame());
        }
        view->update();
        update_status();
    });

    QObject::connect(play_button, &QPushButton::clicked, [&]() {
        running = !running;
        play_button->setText(running ? "暂停" : "继续");
    });

    QObject::connect(reset_button, &QPushButton::clicked, [&]() {
        session = std::make_unique<SimSession>(active_datasets, active_map, active_sim);
        reload_session();
    });

    QObject::connect(fit_button, &QPushButton::clicked, [&]() {
        if (session->hasBounds()) {
            double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
            session->bounds(&min_x, &min_y, &max_x, &max_y);
            view->fitToBounds(min_x, min_y, max_x, max_y);
        } else {
            view->fitFull();
            level_box->setCurrentIndex(6);
        }
        update_status();
    });

    view->setLayerFlags(flags());
    window.show();
    apply_initial_view();
    sync_timeline(0);
    update_status();
    running = !session->emptyMode();
    play_button->setText(running ? "暂停" : "播放");
    if (running) {
        timer.start();
    }

    return app.exec();
}
