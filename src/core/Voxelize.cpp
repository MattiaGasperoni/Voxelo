#include "core/Voxelize.h"

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace voxelo
{
namespace
{

constexpr unsigned kBitsPerAxis = 21;
// Massimo numero di celle per asse (con un po' di margine di sicurezza).
constexpr double kMaxCells = static_cast<double>(1ull << kBitsPerAxis) - 2.0;

// Accumulatore per un voxel: somma delle posizioni (relative all'origine
// della griglia, in double) e dei colori.
struct Accum
{
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    std::uint64_t r{0}, g{0}, b{0};
    std::uint64_t n{0};
};

// 21 bit per asse -> chiave a 63 bit, non serve un hasher custom.
// Gli indici sono >= 0 perche' la griglia parte dal minimo del bounding box.
inline std::uint64_t packKey(std::uint64_t x, std::uint64_t y, std::uint64_t z)
{
    return (x << (2 * kBitsPerAxis)) | (y << kBitsPerAxis) | z;
}

} // namespace

PointCloud voxelDownsample(const PointCloud& in, float voxelSize)
{
    if (!(voxelSize > 0.f) || !std::isfinite(voxelSize))
        throw std::invalid_argument("La dimensione del voxel deve essere > 0.");

    if (in.isEmpty()) return in;

    const BoundingBox bb = in.boundingBox();
    const Eigen::Vector3d origin = bb.min.cast<double>();
    const Eigen::Vector3d extent = (bb.max - bb.min).cast<double>();
    const double inv = 1.0 / static_cast<double>(voxelSize);

    if (!extent.allFinite())
        throw std::invalid_argument("La nuvola contiene coordinate non finite.");
    if (extent.maxCoeff() * inv >= kMaxCells)
        throw std::invalid_argument("Voxel troppo piccolo rispetto alla nuvola: aumenta la dimensione.");

    const auto& pts = in.points();
    const bool hasCol = in.hasColors();

    std::unordered_map<std::uint64_t, std::uint32_t> index; // chiave voxel -> posizione in accs
    std::vector<Accum> accs;                                // in ordine di prima comparsa
    index.reserve(pts.size() / 8 + 16);

    for (std::size_t i = 0; i < pts.size(); ++i)
    {
        const Eigen::Vector3d d = pts[i].cast<double>() - origin;
        if (!d.allFinite()) continue;

        const std::uint64_t key = packKey(static_cast<std::uint64_t>(d.x() * inv),
                                          static_cast<std::uint64_t>(d.y() * inv),
                                          static_cast<std::uint64_t>(d.z() * inv));

        const auto [it, inserted] = index.try_emplace(key, static_cast<std::uint32_t>(accs.size()));
        if (inserted) accs.emplace_back();

        Accum& a = accs[it->second];
        a.sum += d;
        if (hasCol)
        {
            const Color& c = in.colors()[i];
            a.r += c.r;
            a.g += c.g;
            a.b += c.b;
        }
        ++a.n;
    }

    std::vector<Eigen::Vector3f> outPts;
    std::vector<Color> outCols;
    outPts.reserve(accs.size());
    if (hasCol) outCols.reserve(accs.size());

    for (const Accum& a : accs)
    {
        const double n = static_cast<double>(a.n);
        outPts.push_back((origin + a.sum / n).cast<float>());
        if (hasCol)
        {
            outCols.push_back(Color{static_cast<std::uint8_t>(a.r / a.n),
                                    static_cast<std::uint8_t>(a.g / a.n),
                                    static_cast<std::uint8_t>(a.b / a.n)});
        }
    }

    PointCloud out(std::move(outPts), std::move(outCols));
    if (in.cameraOrientation()) out.setCameraOrientation(*in.cameraOrientation());
    return out;
}

} // namespace voxelo
