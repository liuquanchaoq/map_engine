// 把单帧/累积 PLY 点云当作“占据观测”导入地图引擎。
// 点云没有射线原点，因此关闭自由空间擦除，只写占据端点，再导出 L0 栅格图。

#include "map_core/scheduler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <zlib.h>

using namespace mapcore;

namespace {

enum class PlyFormat { Ascii, BinaryLE, BinaryBE };

struct PlyProperty {
    std::string name;
    std::string type;
    std::size_t offset = 0;
    std::size_t size = 0;
};

struct PlyHeader {
    PlyFormat format = PlyFormat::BinaryLE;
    std::size_t vertex_count = 0;
    std::vector<PlyProperty> props;
    std::size_t stride = 0;
};

std::size_t typeSize(const std::string& type) {
    if (type == "char" || type == "uchar" || type == "int8" || type == "uint8") return 1;
    if (type == "short" || type == "ushort" || type == "int16" || type == "uint16") return 2;
    if (type == "int" || type == "uint" || type == "int32" || type == "uint32" ||
        type == "float" || type == "float32") return 4;
    if (type == "double" || type == "float64") return 8;
    return 0;
}

bool readHeader(std::ifstream& in, PlyHeader& header, std::string& error) {
    std::string line;
    if (!std::getline(in, line) || line.rfind("ply", 0) != 0) {
        error = "不是 PLY 文件";
        return false;
    }

    bool seen_format = false;
    bool seen_vertex = false;
    bool in_vertex = false;
    bool seen_element = false;

    while (std::getline(in, line)) {
        std::istringstream stream(line);
        std::string key;
        stream >> key;

        if (key == "format") {
            std::string format;
            stream >> format;
            if (format == "ascii") {
                header.format = PlyFormat::Ascii;
            } else if (format == "binary_little_endian") {
                header.format = PlyFormat::BinaryLE;
            } else if (format == "binary_big_endian") {
                header.format = PlyFormat::BinaryBE;
            } else {
                error = "不支持的 PLY 格式: " + format;
                return false;
            }
            seen_format = true;
        } else if (key == "element") {
            std::string name;
            std::size_t count = 0;
            stream >> name >> count;
            if (name == "vertex") {
                if (seen_element) {
                    error = "暂不支持 vertex 不是第一个 element 的文件";
                    return false;
                }
                header.vertex_count = count;
                in_vertex = true;
                seen_vertex = true;
            } else {
                in_vertex = false;
            }
            seen_element = true;
        } else if (key == "property") {
            if (!in_vertex) {
                continue;
            }
            std::string type;
            std::string name;
            stream >> type >> name;
            if (type == "list") {
                error = "暂不支持 vertex 中的 list 属性";
                return false;
            }
            const std::size_t size = typeSize(type);
            if (size == 0) {
                error = "未知属性类型: " + type;
                return false;
            }
            header.props.push_back(PlyProperty{name, type, header.stride, size});
            header.stride += size;
        } else if (key == "end_header") {
            break;
        }
    }

    if (!seen_format || !seen_vertex || header.stride == 0) {
        error = "PLY 头不完整";
        return false;
    }
    if (header.format == PlyFormat::BinaryBE) {
        error = "暂不支持 binary_big_endian";
        return false;
    }

    bool has_xyz = false;
    for (const auto& prop : header.props) {
        has_xyz = has_xyz || prop.name == "x";
    }
    if (!has_xyz) {
        error = "缺少 x/y/z 属性";
        return false;
    }
    return true;
}

double propertyValue(const char* base, const PlyProperty& prop) {
    const char* p = base + prop.offset;
    if (prop.type == "float" || prop.type == "float32") {
        float v = 0.0f;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "double" || prop.type == "float64") {
        double v = 0.0;
        std::memcpy(&v, p, sizeof(v));
        return v;
    }
    if (prop.type == "int" || prop.type == "int32") {
        int32_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "uint" || prop.type == "uint32") {
        uint32_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "short" || prop.type == "int16") {
        int16_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "ushort" || prop.type == "uint16") {
        uint16_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "char" || prop.type == "int8") {
        int8_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    if (prop.type == "uchar" || prop.type == "uint8") {
        uint8_t v = 0;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<double>(v);
    }
    return 0.0;
}

const PlyProperty* findProperty(const PlyHeader& header, const std::string& name) {
    for (const auto& prop : header.props) {
        if (prop.name == name) {
            return &prop;
        }
    }
    return nullptr;
}

std::vector<uint8_t> renderOccupancy(const TilePyramid& pyramid, int level,
                                     double origin_x, double origin_y,
                                     int width, int height, std::size_t* occupied) {
    const double res = levelResolution(level);
    std::vector<uint8_t> pixels(static_cast<std::size_t>(width) * height, 128);
    *occupied = 0;

    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const double x = origin_x + (col + 0.5) * res;
            const double y = origin_y + (height - 1 - row + 0.5) * res;
            const CellValue value = pyramid.query(level, x, y, Layer::Occupancy);
            uint8_t gray = 128;
            if (value.valid) {
                if (value.value >= 0.65) {
                    gray = 0;
                    ++(*occupied);
                } else if (value.value <= 0.35) {
                    gray = 255;
                } else {
                    gray = 190;
                }
            }
            pixels[static_cast<std::size_t>(row) * width + col] = gray;
        }
    }
    return pixels;
}

bool writePgm(const std::vector<uint8_t>& pixels, int width, int height,
              double origin_x, double origin_y, double res,
              const std::string& path) {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    // origin/resolution 写进注释，供 sim_viewer --map 还原世界坐标。
    out << "P5\n"
        << "# origin " << std::setprecision(6) << origin_x << " " << origin_y << "\n"
        << "# resolution " << res << "\n"
        << width << " " << height << "\n255\n";
    out.write(reinterpret_cast<const char*>(pixels.data()),
              static_cast<std::streamsize>(pixels.size()));
    return static_cast<bool>(out);
}

void appendU32(std::vector<unsigned char>& buffer, uint32_t value) {
    buffer.push_back(static_cast<unsigned char>((value >> 24) & 0xFF));
    buffer.push_back(static_cast<unsigned char>((value >> 16) & 0xFF));
    buffer.push_back(static_cast<unsigned char>((value >> 8) & 0xFF));
    buffer.push_back(static_cast<unsigned char>(value & 0xFF));
}

void writePngChunk(std::ofstream& out, const char type[4],
                   const std::vector<unsigned char>& data) {
    std::vector<unsigned char> chunk;
    appendU32(chunk, static_cast<uint32_t>(data.size()));
    chunk.insert(chunk.end(), type, type + 4);
    chunk.insert(chunk.end(), data.begin(), data.end());
    unsigned long crc = crc32(0L, Z_NULL, 0);
    crc = crc32(crc, chunk.data() + 4, static_cast<uInt>(chunk.size() - 4));
    appendU32(chunk, static_cast<uint32_t>(crc));
    out.write(reinterpret_cast<const char*>(chunk.data()),
              static_cast<std::streamsize>(chunk.size()));
}

// 8-bit 灰度 PNG；未知区用浅灰，方便直接查看。
bool writePng(const std::vector<uint8_t>& pixels, int width, int height, int scale,
              const std::string& path) {
    if (scale < 1) {
        scale = 1;
    }
    const int out_w = width * scale;
    const int out_h = height * scale;

    std::vector<unsigned char> raw;
    raw.reserve(static_cast<std::size_t>(out_h) * (out_w + 1));
    for (int y = 0; y < out_h; ++y) {
        raw.push_back(0); // filter: none
        const int sy = y / scale;
        for (int x = 0; x < out_w; ++x) {
            uint8_t gray = pixels[static_cast<std::size_t>(sy) * width + x / scale];
            if (gray == 128) {
                gray = 236;
            }
            raw.push_back(gray);
        }
    }

    uLongf compressed_size = compressBound(static_cast<uLong>(raw.size()));
    std::vector<unsigned char> compressed(compressed_size);
    if (compress2(compressed.data(), &compressed_size, raw.data(),
                  static_cast<uLong>(raw.size()), 6) != Z_OK) {
        return false;
    }
    compressed.resize(compressed_size);

    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    static const unsigned char signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    out.write(reinterpret_cast<const char*>(signature), sizeof(signature));

    std::vector<unsigned char> ihdr;
    appendU32(ihdr, static_cast<uint32_t>(out_w));
    appendU32(ihdr, static_cast<uint32_t>(out_h));
    ihdr.push_back(8);  // bit depth
    ihdr.push_back(0);  // grayscale
    ihdr.push_back(0);  // compression
    ihdr.push_back(0);  // filter
    ihdr.push_back(0);  // interlace
    writePngChunk(out, "IHDR", ihdr);
    writePngChunk(out, "IDAT", compressed);
    writePngChunk(out, "IEND", {});
    return static_cast<bool>(out);
}

struct Options {
    std::string input;
    std::string output = "build/ply_map_L0.pgm";
    std::string png;   // 为空时按 output 替换扩展名
    int scale = 6;     // PNG 放大倍数
    double zmin = -0.5;
    double zmax = 2.2;
    double margin = 1.0;
};

bool parseOptions(int argc, char** argv, Options* options, std::string* error) {
    if (argc < 2) {
        *error = "用法: ply_map <cloud.ply> [--zmin m] [--zmax m] [--out path] "
                 "[--png path] [--scale n] [--margin m]";
        return false;
    }
    options->input = argv[1];
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool has_value = i + 1 < argc;
        if (arg == "--zmin" && has_value) {
            options->zmin = std::stod(argv[++i]);
        } else if (arg == "--zmax" && has_value) {
            options->zmax = std::stod(argv[++i]);
        } else if (arg == "--out" && has_value) {
            options->output = argv[++i];
        } else if (arg == "--png" && has_value) {
            options->png = argv[++i];
        } else if (arg == "--scale" && has_value) {
            options->scale = std::stoi(argv[++i]);
        } else if (arg == "--margin" && has_value) {
            options->margin = std::stod(argv[++i]);
        } else {
            *error = "未知参数: " + arg;
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::fixed << std::setprecision(3);

    Options options;
    std::string error;
    if (!parseOptions(argc, argv, &options, &error)) {
        std::cerr << error << "\n";
        return 1;
    }

    std::ifstream in(options.input, std::ios::binary);
    if (!in) {
        std::cerr << "无法打开文件: " << options.input << "\n";
        return 1;
    }

    PlyHeader header;
    if (!readHeader(in, header, error)) {
        std::cerr << "解析 PLY 失败: " << error << "\n";
        return 1;
    }

    const PlyProperty* px = findProperty(header, "x");
    const PlyProperty* py = findProperty(header, "y");
    const PlyProperty* pz = findProperty(header, "z");
    if (!px || !py || !pz) {
        std::cerr << "PLY 缺少 x/y/z 属性\n";
        return 1;
    }

    std::cout << "=== PLY 点云建图 ===\n";
    std::cout << "input=" << options.input << "  vertices=" << header.vertex_count
              << "  format="
              << (header.format == PlyFormat::Ascii ? "ascii" : "binary_little_endian")
              << "  stride=" << header.stride << " B\n";
    std::cout << "z band=[" << options.zmin << ", " << options.zmax << "] m\n";

    EngineConfig config;
    config.publish_hz = 1.0;
    config.updater.carve_free_space = false;   // 没有射线原点，只写占据
    config.updater.clear_footprint = false;
    config.updater.free_skip_occupied = true;
    config.updater.update_coverage = false;
    MapEngine engine(config);

    const std::size_t chunk = 262144;
    std::vector<char> buffer;
    if (header.format == PlyFormat::BinaryLE) {
        buffer.resize(chunk * header.stride);
    }

    std::size_t processed = 0;
    std::size_t kept = 0;
    std::size_t filtered_z = 0;
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    bool has_bounds = false;
    std::size_t cell_updates = 0;
    std::size_t occupied_updates = 0;

    const auto begin = std::chrono::steady_clock::now();
    SensorFrame frame;
    frame.pose = Pose2D{};
    frame.sensor_id = 1;
    frame.returns.reserve(chunk);

    auto flushFrame = [&]() {
        if (frame.returns.empty()) {
            return;
        }
        const FrameStats stats = engine.ingest(frame);
        cell_updates += stats.cell_updates;
        occupied_updates += stats.occupied_updates;
        frame.returns.clear();
        frame.returns.reserve(chunk);
    };

    std::string line;
    while (processed < header.vertex_count) {
        std::size_t batch = std::min(chunk, header.vertex_count - processed);

        if (header.format == PlyFormat::BinaryLE) {
            in.read(buffer.data(), static_cast<std::streamsize>(batch * header.stride));
            if (static_cast<std::size_t>(in.gcount()) != batch * header.stride) {
                std::cerr << "读取数据提前结束\n";
                break;
            }
            for (std::size_t i = 0; i < batch; ++i) {
                const char* base = buffer.data() + i * header.stride;
                const double x = propertyValue(base, *px);
                const double y = propertyValue(base, *py);
                const double z = propertyValue(base, *pz);
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                    continue;
                }
                if (z < options.zmin || z > options.zmax) {
                    ++filtered_z;
                    continue;
                }
                frame.returns.push_back(RayReturn{x, y, z, true, 0});
                ++kept;
                if (!has_bounds) {
                    min_x = max_x = x;
                    min_y = max_y = y;
                    has_bounds = true;
                } else {
                    min_x = std::min(min_x, x);
                    max_x = std::max(max_x, x);
                    min_y = std::min(min_y, y);
                    max_y = std::max(max_y, y);
                }
            }
        } else {
            std::size_t read_lines = 0;
            while (read_lines < batch && std::getline(in, line)) {
                ++read_lines;
                std::istringstream stream(line);
                double x = 0.0, y = 0.0, z = 0.0;
                bool ok = true;
                for (const auto& prop : header.props) {
                    double value = 0.0;
                    if (!(stream >> value)) {
                        ok = false;
                        break;
                    }
                    if (prop.name == "x") x = value;
                    else if (prop.name == "y") y = value;
                    else if (prop.name == "z") z = value;
                }
                if (!ok) {
                    continue;
                }
                if (z < options.zmin || z > options.zmax) {
                    ++filtered_z;
                    continue;
                }
                frame.returns.push_back(RayReturn{x, y, z, true, 0});
                ++kept;
                if (!has_bounds) {
                    min_x = max_x = x;
                    min_y = max_y = y;
                    has_bounds = true;
                } else {
                    min_x = std::min(min_x, x);
                    max_x = std::max(max_x, x);
                    min_y = std::min(min_y, y);
                    max_y = std::max(max_y, y);
                }
            }
            batch = read_lines;
        }

        processed += batch;
        flushFrame();
        if (header.format == PlyFormat::Ascii && batch == 0) {
            break;
        }
    }
    const auto end = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(end - begin).count();

    MapSnapshot snapshot;
    engine.tick(1, &snapshot);

    std::cout << "\n=== stats ===\n";
    std::cout << "vertices=" << header.vertex_count << "  kept=" << kept
              << "  filtered_by_z=" << filtered_z << "  process_ms=" << seconds * 1000.0 << "\n";
    std::cout << "cell_updates=" << cell_updates << "  occupied_updates=" << occupied_updates
              << "  dirty->changed tiles=" << snapshot.changed_tiles << "\n";
    std::cout << "tiles=" << engine.pyramid().tileCount()
              << "  bytes=" << engine.pyramid().allocatedBytes() << " ("
              << engine.pyramid().allocatedBytes() / 1024.0 / 1024.0 << " MiB)\n";
    for (int level = 0; level < kLevelCount; ++level) {
        const std::size_t count = engine.pyramid().tileCount(level);
        if (count > 0) {
            std::cout << "  L" << level << " res=" << levelResolution(level)
                      << "m tiles=" << count << "\n";
        }
    }

    if (!has_bounds) {
        std::cerr << "过滤后没有可用点\n";
        return 1;
    }

    const int level = 0;
    const double res = levelResolution(level);
    const double origin_x = min_x - options.margin;
    const double origin_y = min_y - options.margin;
    const int width = static_cast<int>(std::ceil((max_x - min_x + 2.0 * options.margin) / res));
    const int height = static_cast<int>(std::ceil((max_y - min_y + 2.0 * options.margin) / res));

    std::cout << "\n=== export ===\n";
    std::cout << "  bounds x=[" << min_x << ", " << max_x << "] y=[" << min_y << ", "
              << max_y << "]\n";

    std::string png_path = options.png;
    if (png_path.empty()) {
        png_path = options.output;
        const std::size_t slash = png_path.find_last_of("/\\");
        const std::size_t dot = png_path.find_last_of('.');
        if (dot != std::string::npos && (slash == std::string::npos || dot > slash)) {
            png_path.resize(dot);
        }
        png_path += ".png";
    }

    std::size_t occupied = 0;
    const std::vector<uint8_t> pixels =
        renderOccupancy(engine.pyramid(), level, origin_x, origin_y, width, height, &occupied);
    const bool ok_pgm = writePgm(pixels, width, height, origin_x, origin_y, res,
                                 options.output);
    const bool ok_png = writePng(pixels, width, height, options.scale, png_path);

    std::cout << "  occupied cells=" << occupied << "\n";
    std::cout << "  " << options.output << " (" << width << "x" << height << ") "
              << (ok_pgm ? "ok" : "failed") << "\n";
    std::cout << "  " << png_path << " (" << width * options.scale << "x"
              << height * options.scale << ") " << (ok_png ? "ok" : "failed") << "\n";
    return ok_pgm && ok_png ? 0 : 1;
}
