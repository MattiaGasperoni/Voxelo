#pragma once

#include "core/PointCloud.h"

#include <filesystem>
#include <iosfwd>

// Tutte le funzioni lanciano std::runtime_error con un messaggio leggibile
// in caso di file non valido o non supportato.
namespace voxelo::io {

// Testo: "x y z" oppure "x y z r g b" (separatori: spazio, tab, virgola, ';').
// Righe vuote, commenti (#) e righe non numeriche (header) vengono ignorati.
PointCloud loadXYZ(std::istream& in);

// PLY: ascii e binary_little_endian. Legge x,y,z e (opzionale) red,green,blue.
// Lo stream va aperto in modalita' binaria.
PointCloud loadPLY(std::istream& in);

// PCD (Point Cloud Library): DATA ascii, binary e binary_compressed.
// Legge x,y,z e (opzionale) rgb/rgba. I punti con coordinate NaN/inf vengono scartati.
// Lo stream va aperto in modalita' binaria.
PointCloud loadPCD(std::istream& in);

// Sceglie il formato dall'estensione: .ply, .pcd, .xyz, .txt, .pts, .csv
PointCloud load(const std::filesystem::path& path);

} // namespace voxelo::io
