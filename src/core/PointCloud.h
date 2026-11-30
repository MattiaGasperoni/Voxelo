#pragma once

#include <Eigen/Core>

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>
#include <optional>

namespace voxelo
{

// Colore RGB a 8 bit per canale.
// Di default ai punti senza un colore viene assegnato il bianco.
struct Color
{
    std::uint8_t r{255};
    std::uint8_t g{255};
    std::uint8_t b{255};
};

// Parallelepipedo allineato agli assi che racchiude un insieme di punti.
// Utile per centrare la camera e dimensionare la vista sulla nuvola.
struct BoundingBox
{
    Eigen::Vector3f min{Eigen::Vector3f::Zero()}; // angolo con le coordinate minori
    Eigen::Vector3f max{Eigen::Vector3f::Zero()}; // angolo con le coordinate maggiori

    // Punto medio del box.
    Eigen::Vector3f center() const { return 0.5f * (min + max); }

    // Dimensioni lungo x, y, z (larghezza, altezza, profondità).
    Eigen::Vector3f size() const { return max - min; }

    // Lunghezza della diagonale: misura sintetica della "scala" della nuvola.
    float diagonal() const { return size().norm(); }
};

// Orientamento della camera.
struct CameraOrientation
{
    float w{1.f}, x{0.f}, y{0.f}, z{0.f};
};

// Nuvola di punti 3D.
//
// Invariante di classe: colors_ è vuoto (nuvola senza colori) oppure
// contiene esattamente un colore per ogni punto.
class PointCloud
{
public:
    PointCloud() = default;

    // Costruzione diretta da dati già caricati (i vettori vengono spostati, non copiati).
    // Se `colors` non è vuoto deve avere la stessa dimensione di `points`,
    // altrimenti viene lanciata std::invalid_argument.
    explicit PointCloud(std::vector<Eigen::Vector3f> points,
                        std::vector<Color> colors = {})
        : points_(std::move(points)), colors_(std::move(colors))
    {
        if (!colors_.empty() && colors_.size() != points_.size())
        {
            throw std::invalid_argument("colors e points devono avere la stessa dimensione.");
        }
    }

    // Numero di punti presenti.
    [[nodiscard]] std::size_t size() const noexcept { return points_.size(); }

    // true se la nuvola non contiene punti.
    [[nodiscard]] bool isEmpty() const noexcept { return points_.empty(); }

    // true se la nuvola e' colorata.
    [[nodiscard]] bool hasColors() const noexcept { return !colors_.empty(); }

    // Pre-alloca la memoria per n punti, evitando riallocazioni durante il caricamento.
    // Riserva lo spazio per i colori se withColors è true o se la nuvola è già colorata.
    void reserve(std::size_t n, bool withColors = false)
    {
        points_.reserve(n);
        if (withColors || hasColors()) colors_.reserve(n);
    }
    
    // Aggiunge un punto senza colore.
    // Se la nuvola è già colorata, al nuovo punto viene assegnato il colore di default (bianco).
    void addPoint(const Eigen::Vector3f& p)
    {
        points_.push_back(p);
        if (hasColors()) colors_.push_back(Color{});
        assert(invariantHolds());
    }

    // Aggiunge un punto con il colore indicato.
    // Se fino a questo momento la nuvola non aveva colori, i punti esistenti
    // ricevono il colore di default (bianco).
    void addPoint(const Eigen::Vector3f& p, Color c)
    {
        if (!hasColors()) colors_.assign(points_.size(), Color{});
        points_.push_back(p);
        colors_.push_back(c);
        assert(invariantHolds());
    }

    // Accoda i punti di `other` (e i suoi colori, se presenti).
    // - Se `other` è vuota o coincide con *this, non fa nulla.
    // - Se solo uno dei due ha colori, ai punti privi di colore viene
    //   assegnato il colore di default (bianco).
    void addPoints(const PointCloud& other)
    {
        if (this == &other || other.isEmpty()) return;

        // Calcolato prima di modificare i dati: se *this è vuota, l'assign
        // sotto non produce elementi e hasColors() risulterebbe ancora false.
        const bool withColors = hasColors() || other.hasColors();

        // Se other ha colori e *this no, allinea i colori dei punti già presenti.
        if (other.hasColors() && !hasColors())
            colors_.assign(points_.size(), Color{});

        points_.insert(points_.end(), other.points_.begin(), other.points_.end());

        if (withColors)
        {
            if (other.hasColors())
                colors_.insert(colors_.end(), other.colors_.begin(), other.colors_.end());
            else
                colors_.resize(points_.size(), Color{}); // other senza colori: riempi col default
        }
        assert(invariantHolds());
    }

    // Svuota la nuvola ma mantiene la memoria allocata (utile se la riempi di nuovo).
    void clear() noexcept
    {
        points_.clear();
        colors_.clear();
    }

    // Svuota la nuvola e rilascia la memoria.
    // Lo swap con un vettore temporaneo garantisce la liberazione,
    // a differenza di shrink_to_fit() che è solo una richiesta non vincolante.
    void reset() noexcept
    {
        std::vector<Eigen::Vector3f>().swap(points_);
        std::vector<Color>().swap(colors_);
    }

    // Accesso in sola lettura ai dati (adatto, ad esempio, all'upload in un buffer OpenGL).
    [[nodiscard]] const std::vector<Eigen::Vector3f>& points() const noexcept { return points_; }

    // Vuoto se hasColors() è false.
    [[nodiscard]] const std::vector<Color>& colors() const noexcept { return colors_; }

    // Calcola il bounding box scorrendo tutti i punti (costo O(n), nessuna cache).
    // Per una nuvola vuota restituisce un box degenere con min = max = (0,0,0).
    [[nodiscard]] BoundingBox boundingBox() const
    {
        BoundingBox bb;
        if (points_.empty()) return bb;

        bb.min = bb.max = points_.front();
        for (const auto& p : points_)
        {
            bb.min = bb.min.cwiseMin(p); // minimo componente per componente
            bb.max = bb.max.cwiseMax(p); // massimo componente per componente
        }
        return bb;
    }

    // Orientamento della camera con cui la nuvola va mostrata all'apertura.
    // Vuoto se non è mai stato salvato (il viewer usa la vista di default).
    void setCameraOrientation(const CameraOrientation& o) noexcept { cameraOrientation_ = o; }
    [[nodiscard]] const std::optional<CameraOrientation>& cameraOrientation() const noexcept { return cameraOrientation_; }

private:
    // Verifica l'invariante di classe (usata solo negli assert).
    bool invariantHolds() const noexcept
    {
        return colors_.empty() || colors_.size() == points_.size();
    }

    std::vector<Eigen::Vector3f>     points_;
    std::vector<Color>               colors_;
    std::optional<CameraOrientation> cameraOrientation_;
};

} // namespace voxelo