#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace voxelo 
{

struct Color 
{
    std::uint8_t r{255};
    std::uint8_t g{255};
    std::uint8_t b{255};
};

struct BoundingBox 
{
    Eigen::Vector3f min{Eigen::Vector3f::Zero()};
    Eigen::Vector3f max{Eigen::Vector3f::Zero()};

    Eigen::Vector3f center() const { return 0.5f * (min + max); }
    Eigen::Vector3f size() const { return max - min; }
    float diagonal() const { return size().norm(); }
};

// Nuvola di punti 3D con colori opzionali.
// Invariante: colors_ e' vuoto oppure ha la stessa lunghezza di points_.
class PointCloud 
{
public:
    std::size_t size() const noexcept { return points_.size(); }
    bool empty() const noexcept { return points_.empty(); }
    bool hasColors() const noexcept { return !colors_.empty(); }

    void reserve(std::size_t n, bool withColors = false)
    {
        points_.reserve(n);
        if (withColors) colors_.reserve(n);
    }

    void addPoint(const Eigen::Vector3f& p)
    {
        points_.push_back(p);
        if (!colors_.empty()) colors_.push_back(Color{});
    }

    void addPoint(const Eigen::Vector3f& p, Color c)
    {
        if (colors_.empty()) colors_.assign(points_.size(), Color{});
        points_.push_back(p);
        colors_.push_back(c);
    }

    const std::vector<Eigen::Vector3f>& points() const noexcept { return points_; }
    const std::vector<Color>& colors() const noexcept { return colors_; }

    BoundingBox boundingBox() const
    {
        BoundingBox bb;
        if (points_.empty()) return bb;
        bb.min = points_.front();
        bb.max = points_.front();
        for (const auto& p : points_) {
            bb.min = bb.min.cwiseMin(p);
            bb.max = bb.max.cwiseMax(p);
        }
        return bb;
    }

private:
    std::vector<Eigen::Vector3f> points_;
    std::vector<Color> colors_;
};

} // namespace voxelo
