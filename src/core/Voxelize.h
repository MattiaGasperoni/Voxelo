#pragma once

#include "core/PointCloud.h"

namespace voxelo
{

// Downsampling a griglia di voxel.
//
// Divide lo spazio in cubi di lato `voxelSize` (stessa unita' delle coordinate
// della nuvola, griglia ancorata all'angolo min del bounding box) e sostituisce
// i punti di ogni voxel con un solo punto:
//   - posizione: centroide dei punti del voxel
//   - colore:    media dei colori dei punti del voxel (se la nuvola e' colorata)
// L'ordine dei punti in uscita e' deterministico (ordine di prima comparsa del voxel).
// L'orientamento camera salvato nella nuvola viene mantenuto.
// I punti con coordinate non finite (NaN/inf) vengono scartati.
//
// Una nuvola vuota viene restituita invariata.
// Lancia std::invalid_argument se voxelSize non e' > 0 e finito, oppure se e' cosi'
// piccolo rispetto alle dimensioni della nuvola da superare 2^21 celle per asse.
PointCloud voxelDownsample(const PointCloud& in, float voxelSize);

} // namespace voxelo
