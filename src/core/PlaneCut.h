#pragma once

#include "core/PointCloud.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>

namespace voxelo
{

// Piano di taglio: passa per `origin` e ha orientamento dato da tre angoli (gradi).
// Con angoli nulli e' orizzontale (normale = +Z).
// Rotazione = Rz(yaw) * Ry(pitch) * Rx(roll); normale = rotazione * (0,0,1).
struct CutPlane
{
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    double pitchDeg{0.0};
    double yawDeg{0.0};
    double rollDeg{0.0};
    bool keepPositive{true}; // true: si tengono i punti dal lato della normale

    Eigen::Matrix3d rotation() const
    {
        constexpr double k = 3.14159265358979323846 / 180.0;
        return (Eigen::AngleAxisd(yawDeg * k, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitchDeg * k, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(rollDeg * k, Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    }

    Eigen::Vector3d normal() const { return rotation() * Eigen::Vector3d::UnitZ(); }

    // Normale rivolta verso il lato che viene mantenuto
    Eigen::Vector3d keepNormal() const { return keepPositive ? normal() : Eigen::Vector3d(-normal()); }

    // Distanza con segno (positiva dal lato mantenuto)
    double keepDistance(const Eigen::Vector3d& p) const { return keepNormal().dot(p - origin); }
};

// Mantiene i punti che stanno dal lato "da mantenere" di TUTTI i piani
// (intersezione dei semispazi). Tagliare piano per piano o tutti insieme da' lo stesso risultato.
// Colori e orientamento camera vengono conservati. Con `planes` vuoto restituisce una copia.
PointCloud cutPointCloud(const PointCloud& cloud, const std::vector<CutPlane>& planes);

} // namespace voxelo
