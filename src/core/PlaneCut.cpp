#include "core/PlaneCut.h"

#include <cmath>

namespace voxelo
{

PointCloud cutPointCloud(const PointCloud& cloud, const std::vector<CutPlane>& planes)
{
    if (planes.empty()) return cloud;

    // Normale e offset precalcolati: d = n.(p - o) = n.p - n.o
    struct Half { Eigen::Vector3d n; double c; double eps; };
    std::vector<Half> halves;
    halves.reserve(planes.size());
    for (const CutPlane& pl : planes)
    {
        const Eigen::Vector3d n = pl.keepNormal();
        const double c = n.dot(pl.origin);
        // Tolleranza per i punti sul piano (errori di arrotondamento della normale)
        halves.push_back({n, c, 1e-9 * (1.0 + std::abs(c))});
    }

    const auto& pts = cloud.points();
    const bool colored = cloud.hasColors();

    PointCloud out;
    out.reserve(pts.size() / 2, colored);
    for (std::size_t i = 0; i < pts.size(); ++i)
    {
        const Eigen::Vector3d p = pts[i].cast<double>();
        bool keep = true;
        for (const Half& h : halves)
        {
            if (h.n.dot(p) - h.c < -h.eps) { keep = false; break; }
        }
        if (!keep) continue;
        if (colored) out.addPoint(pts[i], cloud.colors()[i]);
        else out.addPoint(pts[i]);
    }

    if (const auto& o = cloud.cameraOrientation()) out.setCameraOrientation(*o);
    return out;
}

} // namespace voxelo
