#pragma once

#include "core/PointCloud.h"

#include <filesystem>
#include <iosfwd>

// Modulo di input per le nuvole di punti: legge file di vari formati e
// produce un oggetto PointCloud.
//
// Gestione errori: tutte le funzioni lanciano std::runtime_error con un messaggio
// leggibile in caso di file non valido o non supportato.
namespace voxelo::io 
{

// Legge un file di testo con un punto per riga.
//   - Formato: "x y z" oppure "x y z r g b" (separatori: spazio, tab, virgola, ';').
//   - Righe vuote, commenti (#) e righe non numeriche (header) vengono ignorati.
//   - Le colonne extra oltre la sesta (es. intensita', normali) vengono ignorate.
//   - I colori (0-255) vengono riconosciuti con un'euristica: se le colonne 4-6 hanno
//     tutte valori >= 0 e almeno uno > 1 sono colori; altrimenti si assume
//     che siano normali (range [-1, 1]) e vengono scartate.
// Lancia un'eccezione se non trova nessun punto valido.
PointCloud loadXYZ(std::istream& in);

// Legge un file PLY: ascii e binary_little_endian. Legge x,y,z e (opzionale) red,green,blue.
//   - Lo stream va aperto in modalita' binaria.
//   - Le altre proprieta' dei vertici (normali, intensita', ...) sono lette ma ignorate.
//   - Non sono supportati: binary_big_endian, proprieta' 'list' nei vertici ed elementi
//     dichiarati prima di 'vertex'. Le facce (elementi dopo 'vertex') non vengono lette.
//   - Colori di tipo float: interpretati nel range [0, 1] e scalati a 0-255.
PointCloud loadPLY(std::istream& in);

// Legge un file PCD (Point Cloud Library): DATA ascii, binary e binary_compressed (LZF).
// Legge x,y,z e (opzionale) rgb/rgba. I punti con coordinate NaN/inf vengono scartati
// (tipici delle nuvole "organizzate" provenienti da sensori di profondita').
//   - Lo stream va aperto in modalita' binaria.
//   - Il colore e' un campo a 32 bit con layout 0xXXRRGGBB (uint32 o float con gli stessi bit).
PointCloud loadPCD(std::istream& in);

// Apre il file e sceglie il parser in base all'estensione:
//   .ply -> loadPLY, .pcd -> loadPCD, .xyz/.txt/.pts/.csv -> loadXYZ.
// Lancia un'eccezione se il file non si apre o l'estensione non e' supportata.
// E' il punto di ingresso da usare dalla GUI.
PointCloud load(const std::filesystem::path& path);

} // namespace voxelo::io
