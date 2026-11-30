#include "core/PointCloudIO.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace voxelo::io 
{
namespace 
{

// ============================================================================
// Utilita' interne
// ============================================================================

// Lancia std::runtime_error con il messaggio dato. [[noreturn]] permette al
// compilatore di capire che il flusso non prosegue (evita warning "manca return").
[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error(msg); }

// true se c e' una cifra decimale ASCII. Volutamente non usa std::isdigit,
// che dipende dal locale e richiede un cast a unsigned char.
bool isDigit(char c) 
{ 
    return c >= '0' && c <= '9'; 
}

// Parser di float indipendente dal locale (strtof dipende dal locale C,
// e con locale italiano potrebbe aspettarsi la virgola come separatore).
//
// Riconosce: segno opzionale, parte intera, parte decimale con '.', esponente
// (e/E) opzionale. NON riconosce "nan"/"inf" (vedi parseToken).
//
// Parametri:
//   p   [in/out] puntatore alla stringa. In caso di successo viene fatto avanzare
//       subito dopo il numero letto; in caso di fallimento resta invariato.
//   out [out]    valore letto (scritto solo in caso di successo).
// Ritorna true se e' stato letto un numero.
//
// Strategia: accumula fino a ~18 cifre significative in un intero a 64 bit (la
// "mantissa") e tiene traccia dell'esponente decimale, poi calcola
// mantissa * 10^esponente in double. Le cifre oltre le 18 significative
// vengono scartate (nella parte intera incrementano l'esponente, in quella
// decimale vengono ignorate): e' piu' che sufficiente per un float.
bool parseFloat(const char*& p, float& out)
{
    const char* s = p;
    bool neg = false;
    if (*s == '+' || *s == '-') 
    {
        neg = (*s == '-');
        ++s;
    }

    std::uint64_t mant = 0; // cifre significative accumulate
    int exp10 = 0;          // esponente decimale da applicare alla mantissa
    int digits = 0;         // quante cifre significative sono state accumulate
    bool any = false;       // e' stata letta almeno una cifra?

    // Parte intera. Gli zeri iniziali non contano come cifre significative
    // (digits cresce solo quando mant != 0).
    for (; isDigit(*s); ++s) {
        any = true;
        if (digits < 18) {
            mant = mant * 10 + static_cast<unsigned>(*s - '0');
            if (mant != 0) ++digits;
        } else {
            ++exp10; // cifra scartata: il numero e' 10 volte piu' grande
        }
    }
    // Parte decimale: ogni cifra accumulata sposta la virgola di una posizione (exp10--).
    if (*s == '.') {
        ++s;
        for (; isDigit(*s); ++s) {
            any = true;
            if (digits < 18) {
                mant = mant * 10 + static_cast<unsigned>(*s - '0');
                --exp10;
                if (mant != 0) ++digits;
            }
        }
    }
    if (!any) return false; // nessuna cifra: non e' un numero

    // Esponente opzionale ("e+05", "E-3", ...). Se dopo 'e' non ci sono cifre,
    // la 'e' non viene consumata (s non avanza) e il numero termina prima.
    if (*s == 'e' || *s == 'E') {
        const char* t = s + 1;
        bool eneg = false;
        if (*t == '+' || *t == '-') {
            eneg = (*t == '-');
            ++t;
        }
        if (isDigit(*t)) {
            int e = 0;
            for (; isDigit(*t); ++t)
                if (e < 10000) e = e * 10 + (*t - '0'); // satura per evitare overflow di int
            exp10 += eneg ? -e : e;
            s = t;
        }
    }

    const double v = static_cast<double>(mant) * std::pow(10.0, exp10);
    out = static_cast<float>(neg ? -v : v);
    p = s;
    return true;
}

// Converte un valore double in un byte [0, 255]: satura ai bordi e arrotonda
// al piu' vicino (+0.5 prima del troncamento).
std::uint8_t toByte(double v)
{
    return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0) + 0.5);
}

// Rimuove spazi, tab e '\r' finali e spazi/tab iniziali. Il '\r' serve per i file
// con fine riga Windows (CRLF) letti con std::getline.
std::string trim(std::string s)
{
    while (!s.empty() && (s.back() == '\r' || s.back() == ' ' || s.back() == '\t')) s.pop_back();
    std::size_t i = 0;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    return s.substr(i);
}

// ---------------------------------------------------------------- PLY types

// Tipi scalari ammessi per le proprieta' di un vertice PLY.
enum class PlyType { I8, U8, I16, U16, I32, U32, F32, F64 };

// Traduce il nome di un tipo PLY (accetta sia la forma classica "uchar"/"float"
// sia quella con larghezza esplicita "uint8"/"float32") nell'enum PlyType.
// Lancia un'eccezione per tipi sconosciuti.
PlyType parsePlyType(const std::string& t)
{
    if (t == "char"   || t == "int8")    return PlyType::I8;
    if (t == "uchar"  || t == "uint8")   return PlyType::U8;
    if (t == "short"  || t == "int16")   return PlyType::I16;
    if (t == "ushort" || t == "uint16")  return PlyType::U16;
    if (t == "int"    || t == "int32")   return PlyType::I32;
    if (t == "uint"   || t == "uint32")  return PlyType::U32;
    if (t == "float"  || t == "float32") return PlyType::F32;
    if (t == "double" || t == "float64") return PlyType::F64;
    fail("PLY: tipo di dato non supportato: " + t);
}

// Dimensione in byte di un tipo PLY (serve per calcolare offset e stride dei record binari).
std::size_t plySize(PlyType t)
{
    switch (t) 
    {
    case PlyType::I8:
    case PlyType::U8: return 1;
    case PlyType::I16:
    case PlyType::U16: return 2;
    case PlyType::I32:
    case PlyType::U32:
    case PlyType::F32: return 4;
    case PlyType::F64: return 8;
    }
    return 0;
}

// true per i tipi in virgola mobile (influisce sull'interpretazione dei colori: [0,1] vs [0,255]).
bool plyIsFloat(PlyType t) { return t == PlyType::F32 || t == PlyType::F64; }

// Legge un valore di tipo T da un buffer di byte e lo converte in double.
// Usa memcpy invece di un cast di puntatore per evitare problemi di allineamento
// e di strict aliasing (comportamento indefinito).
template <class T>
double readAs(const char* src)
{
    T v;
    std::memcpy(&v, src, sizeof(T));
    return static_cast<double>(v);
}

// Legge dal buffer una proprieta' PLY binaria del tipo dato e la restituisce come double.
// Assume host little-endian (x86-64, ARM64: Windows e macOS)
double readBinary(const char* src, PlyType t)
{
    switch (t) {
    case PlyType::I8: return readAs<std::int8_t>(src);
    case PlyType::U8: return readAs<std::uint8_t>(src);
    case PlyType::I16: return readAs<std::int16_t>(src);
    case PlyType::U16: return readAs<std::uint16_t>(src);
    case PlyType::I32: return readAs<std::int32_t>(src);
    case PlyType::U32: return readAs<std::uint32_t>(src);
    case PlyType::F32: return readAs<float>(src);
    case PlyType::F64: return readAs<double>(src);
    }
    return 0.0;
}

// "Ruolo" semantico di una proprieta' del vertice: indica a quale componente
// di punto/colore corrisponde. Serve anche come indice nell'array roleIndex.
enum Role { RoleNone = -1, RoleX = 0, RoleY, RoleZ, RoleR, RoleG, RoleB, RoleCount };

// Descrizione di una proprieta' di vertice dichiarata nell'header PLY.
struct PlyProperty {
    PlyType type{PlyType::F32};
    int role{RoleNone};
    std::size_t offset{0}; // offset nel record binario
};

// Associa il nome di una proprieta' PLY al suo ruolo (x/y/z, red/green/blue
// o le abbreviazioni r/g/b). Le proprieta' sconosciute hanno RoleNone e vengono ignorate.
int roleFromName(const std::string& n)
{
    if (n == "x") return RoleX;
    if (n == "y") return RoleY;
    if (n == "z") return RoleZ;
    if (n == "red" || n == "r") return RoleR;
    if (n == "green" || n == "g") return RoleG;
    if (n == "blue" || n == "b") return RoleB;
    return RoleNone;
}

// ---------------------------------------------------------------- PCD utils

// Legge un numero da un buffer binario PCD, dato il carattere di tipo
// PCD ('F' float, 'U' unsigned, 'I' signed) e la dimensione in byte (1/2/4/8).
// Il valore e' restituito come double. Per 'F' size e' 4 o 8 (validato in loadPCD).
double readNumber(const char* src, char type, std::size_t size)
{
    switch (type) {
    case 'F': return size == 4 ? readAs<float>(src) : readAs<double>(src);
    case 'U':
        switch (size) {
        case 1: return readAs<std::uint8_t>(src);
        case 2: return readAs<std::uint16_t>(src);
        case 4: return readAs<std::uint32_t>(src);
        default: return readAs<std::uint64_t>(src);
        }
    case 'I':
        switch (size) {
        case 1: return readAs<std::int8_t>(src);
        case 2: return readAs<std::int16_t>(src);
        case 4: return readAs<std::int32_t>(src);
        default: return readAs<std::int64_t>(src);
        }
    }
    return 0.0;
}

// Come parseFloat, ma accetta anche "nan" e "inf" (PCL li scrive per i punti non validi)
// Ritorna true se ha riconosciuto un numero o un token nan/inf (anche col segno);
// in tal caso p avanza oltre il token e out contiene il valore (NaN o +inf).
// Nota: "-inf" viene letto come +inf; non importa, in entrambi i casi il punto viene scartato.
bool parseToken(const char*& p, double& out)
{
    float f = 0.f;
    if (parseFloat(p, f)) {
        out = f;
        return true;
    }
    const char* s = p;
    if (*s == '+' || *s == '-') ++s;
    // tolower locale-indipendente nel contesto pratico (solo lettere ASCII)
    auto lower = [](char c) { return static_cast<char>(std::tolower(static_cast<unsigned char>(c))); };
    const bool isNan = lower(s[0]) == 'n' && lower(s[1]) == 'a' && lower(s[2]) == 'n';
    const bool isInf = lower(s[0]) == 'i' && lower(s[1]) == 'n' && lower(s[2]) == 'f';
    if (!isNan && !isInf) return false;
    out = isNan ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity();
    while (*s != '\0' && *s != ' ' && *s != '\t') ++s; // salta eventuali suffissi, es. "-nan(ind)"
    p = s;
    return true;
}

// Decompressione LZF (la usa PCD "binary_compressed"). Ritorna true se
// l'output ha esattamente la lunghezza attesa.
//
// Formato LZF: sequenza di blocchi, ognuno introdotto da un byte di controllo `ctrl`:
//   - ctrl < 32  : copia letterale di (ctrl + 1) byte presi dall'input.
//   - ctrl >= 32 : riferimento all'indietro (back-reference). I 3 bit alti di ctrl sono
//                  la lunghezza (7 = lunghezza estesa, con un byte in piu'), i 5 bit bassi
//                  piu' il byte successivo formano l'offset all'indietro nell'output
//                  gia' prodotto. La lunghezza effettiva e' len + 2.
// Tutti gli accessi sono controllati: input malformato ritorna false invece di
// leggere/scrivere fuori dai buffer.
//
// Parametri: in/inLen = dati compressi; out/outLen = buffer di destinazione gia' allocato.
bool lzfDecompress(const std::uint8_t* in, std::size_t inLen, std::uint8_t* out, std::size_t outLen)
{
    std::size_t ip = 0, op = 0; // posizioni correnti in input e output
    while (ip < inLen) {
        const unsigned ctrl = in[ip++];
        if (ctrl < 32) { // sequenza di (ctrl + 1) byte letterali
            const std::size_t len = ctrl + 1;
            if (ip + len > inLen || op + len > outLen) return false;
            std::memcpy(out + op, in + ip, len);
            ip += len;
            op += len;
        } else { // riferimento all'indietro
            std::size_t len = ctrl >> 5;
            if (len == 7) { // lunghezza estesa: un byte aggiuntivo
                if (ip >= inLen) return false;
                len += in[ip++];
            }
            if (ip >= inLen) return false;
            const std::size_t off = (static_cast<std::size_t>(ctrl & 0x1f) << 8) + in[ip++] + 1;
            len += 2;
            if (off > op || op + len > outLen) return false; // offset oltre l'inizio o overflow dell'output
            // Copia byte per byte (NON memcpy/memmove): sorgente e destinazione possono
            // sovrapporsi, ed e' proprio cosi' che LZF codifica le ripetizioni.
            for (std::size_t k = 0; k < len; ++k) out[op + k] = out[op - off + k]; // puo' sovrapporsi
            op += len;
        }
    }
    return op == outLen;
}

} // namespace

// ============================================================================
// Metodi Pubblici
// ============================================================================

// ------------------------------------------------------------------- XYZ

// Vedi PointCloudIO.h. Implementazione: lettura riga per riga; ogni riga viene
// normalizzata (separatori -> spazi) e da essa si estraggono fino a 9 numeri.
// Se ne servono almeno 3 la riga e' un punto, altrimenti e' considerata header e saltata.
PointCloud loadXYZ(std::istream& in)
{
    PointCloud cloud;
    std::string line;

    while (std::getline(in, line)) {
        // Unifica tutti i separatori supportati in spazi, cosi' il parsing e' uno solo.
        for (char& ch : line)
            if (ch == ',' || ch == ';' || ch == '\t' || ch == '\r') ch = ' ';

        const char* p = line.c_str();
        while (*p == ' ') ++p;
        if (*p == '\0' || *p == '#') continue; // riga vuota o commento

        // Legge fino a 9 valori (x y z r g b + eventuali extra, es. normali).
        float v[9];
        int n = 0;
        while (n < 9) {
            while (*p == ' ') ++p;
            if (*p == '\0') break;
            if (!parseFloat(p, v[n])) break; // token non numerico
            ++n;
        }
        if (n < 3) continue; // header, conteggio punti, ecc.

        const Eigen::Vector3f pos(v[0], v[1], v[2]);
        // Con 6+ colonne: colori solo se almeno un valore > 1 (altrimenti
        // sono molto probabilmente normali in [-1, 1]).
        const bool looksLikeColor =
            n >= 6 && (v[3] > 1.0f || v[4] > 1.0f || v[5] > 1.0f) && v[3] >= 0 && v[4] >= 0 && v[5] >= 0;
        if (looksLikeColor)
            cloud.addPoint(pos, Color{toByte(v[3]), toByte(v[4]), toByte(v[5])});
        else
            cloud.addPoint(pos);
    }

    if (cloud.isEmpty()) fail("Nessun punto valido trovato nel file.");
    return cloud;
}

// ------------------------------------------------------------------- PLY

// Vedi PointCloudIO.h. Fasi:
//   1. Parsing dell'header: formato, numero di vertici, elenco delle proprieta'.
//   2. Costruzione della mappa proprieta' -> ruolo (x,y,z,r,g,b), con offset binari.
//   3. Lettura dei vertici (ascii riga per riga, binario a blocchi) e riempimento della nuvola.
PointCloud loadPLY(std::istream& in)
{
    // La prima riga deve essere esattamente "ply" (magic number).
    std::string line;
    if (!std::getline(in, line) || trim(line) != "ply") fail("File PLY non valido (manca l'intestazione 'ply').");

    enum class Format { Ascii, BinaryLE } format = Format::Ascii;
    bool formatSeen = false;
    std::size_t vertexCount = 0;
    bool inVertexElement = false;        // siamo dentro la dichiarazione dell'elemento "vertex"?
    bool vertexSeen = false;
    bool otherElementBeforeVertex = false; // se c'e' un altro elemento prima, l'offset dei dati sarebbe sbagliato
    std::vector<std::pair<std::string, PlyType>> rawProps; // (nome, tipo) delle proprieta' dei vertici
    bool headerEnded = false;

    // --- Fase 1: header ---
    while (std::getline(in, line)) {
        std::istringstream ls(trim(line));
        std::string key;
        ls >> key;
        if (key == "end_header") {
            headerEnded = true;
            break;
        }
        if (key == "format") {
            std::string f;
            ls >> f;
            if (f == "ascii") format = Format::Ascii;
            else if (f == "binary_little_endian") format = Format::BinaryLE;
            else fail("PLY: formato '" + f + "' non supportato (usa ascii o binary_little_endian).");
            formatSeen = true;
        } else if (key == "element") {
            std::string name;
            std::size_t count = 0;
            ls >> name >> count;
            if (name == "vertex") {
                vertexSeen = true;
                inVertexElement = true;
                vertexCount = count;
            } else {
                inVertexElement = false;
                // Gli elementi DOPO i vertici (es. "face") non ci interessano: i vertici
                // vengono letti per primi e il resto del file viene ignorato.
                if (!vertexSeen) otherElementBeforeVertex = true;
            }
        } else if (key == "property" && inVertexElement) {
            // Le proprieta' che seguono "element vertex" descrivono il record di ogni vertice.
            std::string type;
            ls >> type;
            if (type == "list") fail("PLY: proprieta' di tipo 'list' nei vertici non supportate.");
            std::string name;
            ls >> name;
            rawProps.emplace_back(name, parsePlyType(type));
        }
    }

    if (!headerEnded || !formatSeen) fail("Intestazione PLY incompleta.");
    if (!vertexSeen || vertexCount == 0) fail("Il file PLY non contiene vertici.");
    if (otherElementBeforeVertex) fail("PLY: elementi prima di 'vertex' non supportati.");

    // --- Fase 2: layout del record ---
    // Calcola offset di ogni proprieta' (somma delle dimensioni precedenti) e lo
    // stride (dimensione totale di un record), e individua gli indici di x,y,z,r,g,b.
    std::vector<PlyProperty> props;
    props.reserve(rawProps.size());
    std::size_t stride = 0;
    int roleIndex[RoleCount]; // roleIndex[ruolo] = indice della proprieta' che lo ricopre, o -1
    std::fill(std::begin(roleIndex), std::end(roleIndex), -1);
    for (std::size_t i = 0; i < rawProps.size(); ++i) {
        PlyProperty p;
        p.type = rawProps[i].second;
        p.role = roleFromName(rawProps[i].first);
        p.offset = stride;
        stride += plySize(p.type);
        if (p.role != RoleNone && roleIndex[p.role] < 0) roleIndex[p.role] = static_cast<int>(i);
        else p.role = RoleNone; // duplicati ignorati
        props.push_back(p);
    }
    if (roleIndex[RoleX] < 0 || roleIndex[RoleY] < 0 || roleIndex[RoleZ] < 0)
        fail("PLY: mancano le proprieta' x, y, z.");
    // Il colore e' usato solo se sono presenti TUTTI e tre i canali.
    const bool hasColor = roleIndex[RoleR] >= 0 && roleIndex[RoleG] >= 0 && roleIndex[RoleB] >= 0;

    PointCloud cloud;
    cloud.reserve(vertexCount, hasColor);

    // Converte un canale colore grezzo in byte 0-255.
    auto colorValue = [&](int idx, double raw) {
        // colori float: si assume range [0,1]
        return toByte(plyIsFloat(props[static_cast<std::size_t>(idx)].type) ? raw * 255.0 : raw);
    };
    // Costruisce un punto (ed eventualmente il colore) a partire dai valori
    // di tutte le proprieta' di un vertice (val[i] = i-esima proprieta').
    auto emit = [&](const double* val) {
        const Eigen::Vector3f pos(static_cast<float>(val[roleIndex[RoleX]]),
                                  static_cast<float>(val[roleIndex[RoleY]]),
                                  static_cast<float>(val[roleIndex[RoleZ]]));
        if (hasColor)
            cloud.addPoint(pos, Color{colorValue(roleIndex[RoleR], val[roleIndex[RoleR]]),
                                      colorValue(roleIndex[RoleG], val[roleIndex[RoleG]]),
                                      colorValue(roleIndex[RoleB], val[roleIndex[RoleB]])});
        else
            cloud.addPoint(pos);
    };

    std::vector<double> val(props.size()); // buffer riusato per ogni vertice

    // --- Fase 3: lettura dei vertici ---
    if (format == Format::Ascii) {
        // Un vertice per riga, valori separati da spazi nell'ordine dell'header.
        std::size_t done = 0;
        while (done < vertexCount && std::getline(in, line)) {
            const char* p = line.c_str();
            while (*p == ' ' || *p == '\t' || *p == '\r') ++p;
            if (*p == '\0') continue; // riga vuota
            for (std::size_t i = 0; i < props.size(); ++i) {
                while (*p == ' ' || *p == '\t') ++p;
                float f = 0.f;
                if (!parseFloat(p, f)) fail("PLY: riga di vertice non valida.");
                val[i] = f;
            }
            emit(val.data());
            ++done;
        }
        if (done < vertexCount) fail("File PLY troncato: meno vertici di quelli dichiarati.");
    } else {
        // Binario: legge a blocchi di kChunk record (invece di un read per vertice)
        // per ridurre le chiamate di I/O, poi decodifica ogni record in memoria.
        constexpr std::size_t kChunk = 1u << 16;
        std::vector<char> buf(kChunk * stride);
        for (std::size_t done = 0; done < vertexCount;) {
            const std::size_t n = std::min(kChunk, vertexCount - done);
            const auto bytes = static_cast<std::streamsize>(n * stride);
            in.read(buf.data(), bytes);
            if (in.gcount() != bytes) fail("File PLY troncato: meno vertici di quelli dichiarati.");
            for (std::size_t i = 0; i < n; ++i) {
                const char* rec = buf.data() + i * stride;
                for (std::size_t k = 0; k < props.size(); ++k) val[k] = readBinary(rec + props[k].offset, props[k].type);
                emit(val.data());
            }
            done += n;
        }
    }
    return cloud;
}

// ------------------------------------------------------------------- PCD

// Vedi PointCloudIO.h. Fasi:
//   1. Parsing dell'header testuale (FIELDS, SIZE, TYPE, COUNT, WIDTH, HEIGHT, POINTS, DATA).
//   2. Validazione e calcolo del layout dei campi (offset, stride, colonne).
//   3. Lettura dei dati secondo la modalita' DATA (ascii / binary / binary_compressed).
PointCloud loadPCD(std::istream& in)
{
    std::vector<std::string> names;                  // FIELDS: nomi dei campi
    std::vector<std::size_t> sizes, counts;          // SIZE (byte per elemento) e COUNT (elementi per campo)
    std::vector<char> types;                         // TYPE: 'F', 'U' o 'I'
    std::size_t width = 0, height = 1, points = 0;
    bool pointsSeen = false;
    std::string dataMode;
    std::string line;

    // --- Fase 1: header (termina alla riga DATA) ---
    while (std::getline(in, line)) {
        std::istringstream ls(trim(line));
        std::string key;
        ls >> key;
        if (key.empty() || key[0] == '#') continue;
        if (key == "FIELDS") {
            std::string t;
            while (ls >> t) names.push_back(t);
        } else if (key == "SIZE") {
            std::size_t v;
            while (ls >> v) sizes.push_back(v);
        } else if (key == "TYPE") {
            std::string t;
            while (ls >> t) types.push_back(t[0]);
        } else if (key == "COUNT") {
            std::size_t v;
            while (ls >> v) counts.push_back(v);
        } else if (key == "WIDTH") {
            ls >> width;
        } else if (key == "HEIGHT") {
            ls >> height;
        } else if (key == "POINTS") {
            ls >> points;
            pointsSeen = true;
        } else if (key == "DATA") {
            ls >> dataMode;
            break; // dopo DATA iniziano i dati veri e propri: lo stream e' posizionato li'
        }
    }

    // --- Fase 2: validazione e layout ---
    if (dataMode.empty()) fail("Intestazione PCD incompleta (manca la riga DATA).");
    if (names.empty() || sizes.size() != names.size() || types.size() != names.size())
        fail("PCD: le righe FIELDS, SIZE e TYPE non sono coerenti.");
    if (counts.empty()) counts.assign(names.size(), 1); // COUNT e' opzionale: default 1 per campo
    if (counts.size() != names.size()) fail("PCD: la riga COUNT non e' coerente con FIELDS.");
    if (!pointsSeen) points = width * height; // POINTS assente: si deduce da WIDTH*HEIGHT
    if (points == 0) fail("Il file PCD non contiene punti.");

    // Descrizione di un campo nel record di un punto:
    //   type/size/count = tipo PCD, byte per elemento, elementi per campo;
    //   offset = posizione in byte nel record binario (layout "per punto");
    //   column = indice della prima colonna nelle righe ASCII.
    struct Field {
        char type;
        std::size_t size, count, offset, column;
    };
    std::vector<Field> fields;
    std::size_t stride = 0, columns = 0; // byte per punto / numero di valori per riga ASCII
    int ix = -1, iy = -1, iz = -1, ic = -1; // indici dei campi x, y, z e colore
    for (std::size_t i = 0; i < names.size(); ++i) {
        const char t = types[i];
        const std::size_t sz = sizes[i];
        const bool okSize = (t == 'F' && (sz == 4 || sz == 8)) ||
                            ((t == 'U' || t == 'I') && (sz == 1 || sz == 2 || sz == 4 || sz == 8));
        if (!okSize || counts[i] == 0) fail("PCD: tipo o dimensione del campo '" + names[i] + "' non supportati.");
        fields.push_back({t, sz, counts[i], stride, columns});
        stride += sz * counts[i];
        columns += counts[i];
        const int idx = static_cast<int>(i);
        if (names[i] == "x") ix = idx;
        else if (names[i] == "y") iy = idx;
        else if (names[i] == "z") iz = idx;
        else if (names[i] == "rgb" || names[i] == "rgba") ic = idx;
    }
    if (ix < 0 || iy < 0 || iz < 0) fail("PCD: mancano i campi x, y, z.");
    const auto& fx = fields[static_cast<std::size_t>(ix)];
    const auto& fy = fields[static_cast<std::size_t>(iy)];
    const auto& fz = fields[static_cast<std::size_t>(iz)];
    // Il colore e' accettato solo se e' un singolo valore a 32 bit (formato PCL standard).
    const bool hasColor = ic >= 0 && fields[static_cast<std::size_t>(ic)].size == 4 && fields[static_cast<std::size_t>(ic)].count == 1;

    PointCloud cloud;
    cloud.reserve(points, hasColor);

    // --- Fase 3: lettura dei dati ---

    // Aggiunge un punto alla nuvola. rgb e' il valore a 32 bit nel layout 0x00RRGGBB.
    // I punti non validi (NaN/inf, tipici delle nuvole "organizzate") vengono scartati.
    auto emit = [&](double x, double y, double z, std::uint32_t rgb) {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
        const Eigen::Vector3f p(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        if (hasColor)
            cloud.addPoint(p, Color{static_cast<std::uint8_t>((rgb >> 16) & 0xFF),
                                    static_cast<std::uint8_t>((rgb >> 8) & 0xFF),
                                    static_cast<std::uint8_t>(rgb & 0xFF)});
        else
            cloud.addPoint(p);
    };
    // Decodifica un punto da puntatori a x, y, z e (se presente) al colore in un buffer binario.
    // pc puo' essere nullptr quando non c'e' colore.
    auto emitBinary = [&](const char* px, const char* py, const char* pz, const char* pc) {
        std::uint32_t rgb = 0;
        if (hasColor) std::memcpy(&rgb, pc, 4); // il colore e' un uint32 (o un float con gli stessi bit)
        emit(readNumber(px, fx.type, fx.size), readNumber(py, fy.type, fy.size), readNumber(pz, fz.type, fz.size), rgb);
    };
    const std::size_t colorOffset = hasColor ? fields[static_cast<std::size_t>(ic)].offset : 0;

    if (dataMode == "ascii") {
        // Un punto per riga: `columns` valori numerici (o nan/inf) separati da spazi.
        std::vector<double> row(columns);
        std::size_t done = 0;
        while (done < points && std::getline(in, line)) {
            const char* p = line.c_str();
            while (*p == ' ' || *p == '\t' || *p == '\r') ++p;
            if (*p == '\0') continue; // riga vuota
            for (std::size_t i = 0; i < columns; ++i) {
                while (*p == ' ' || *p == '\t') ++p;
                if (!parseToken(p, row[i])) fail("PCD: riga di punto non valida.");
            }
            // Ricostruisce i 32 bit del colore. Se il campo e' 'F', PCL scrive il float
            // che ha gli stessi bit dell'uint32 RGB: se ne riproducono i bit con memcpy.
            // Se invece e' un intero, il valore numerico e' direttamente l'RGB.
            std::uint32_t rgb = 0;
            if (hasColor) {
                const Field& f = fields[static_cast<std::size_t>(ic)];
                const double v = row[f.column];
                if (f.type == 'F') {
                    const float fv = static_cast<float>(v);
                    std::memcpy(&rgb, &fv, 4);
                } else if (std::isfinite(v)) {
                    rgb = static_cast<std::uint32_t>(static_cast<std::int64_t>(v));
                }
            }
            emit(row[fx.column], row[fy.column], row[fz.column], rgb);
            ++done;
        }
        if (done < points) fail("File PCD troncato: meno punti di quelli dichiarati.");
    } else if (dataMode == "binary") {
        // Record contigui di `stride` byte, un punto dopo l'altro. Letti a blocchi
        // di kChunk punti per ridurre le chiamate di I/O.
        constexpr std::size_t kChunk = 1u << 16;
        std::vector<char> buf(kChunk * stride);
        for (std::size_t done = 0; done < points;) {
            const std::size_t n = std::min(kChunk, points - done);
            const auto bytes = static_cast<std::streamsize>(n * stride);
            in.read(buf.data(), bytes);
            if (in.gcount() != bytes) fail("File PCD troncato: meno punti di quelli dichiarati.");
            for (std::size_t i = 0; i < n; ++i) {
                const char* rec = buf.data() + i * stride;
                emitBinary(rec + fx.offset, rec + fy.offset, rec + fz.offset, rec + colorOffset);
            }
            done += n;
        }
    } else if (dataMode == "binary_compressed") {
        // Layout: [uint32 dimensione compressa][uint32 dimensione decompressa][dati LZF].
        std::uint32_t compressedSize = 0, uncompressedSize = 0;
        in.read(reinterpret_cast<char*>(&compressedSize), 4);
        in.read(reinterpret_cast<char*>(&uncompressedSize), 4);
        if (!in) fail("File PCD troncato.");
        // Controllo di coerenza con l'header (protegge anche da allocazioni enormi su file corrotti).
        if (static_cast<std::uint64_t>(uncompressedSize) != static_cast<std::uint64_t>(points) * stride)
            fail("PCD: dimensione dei dati compressi incoerente con l'intestazione.");

        std::vector<std::uint8_t> compressed(compressedSize);
        in.read(reinterpret_cast<char*>(compressed.data()), static_cast<std::streamsize>(compressedSize));
        if (in.gcount() != static_cast<std::streamsize>(compressedSize)) fail("File PCD troncato.");

        std::vector<char> data(uncompressedSize);
        if (!lzfDecompress(compressed.data(), compressed.size(), reinterpret_cast<std::uint8_t*>(data.data()), data.size()))
            fail("PCD: dati compressi (LZF) corrotti.");

        // Dopo la decompressione i dati sono organizzati per colonne:
        // prima tutte le x, poi tutte le y, ecc.
        // Quindi il campo f parte a `points * f.offset` e il punto i-esimo si trova
        // a `i * size * count` da li'.
        for (std::size_t i = 0; i < points; ++i) {
            auto at = [&](const Field& f) { return data.data() + points * f.offset + i * f.size * f.count; };
            emitBinary(at(fx), at(fy), at(fz), hasColor ? at(fields[static_cast<std::size_t>(ic)]) : nullptr);
        }
    } else {
        fail("PCD: modalita' DATA '" + dataMode + "' non supportata.");
    }

    // Se tutti i punti erano NaN/inf la nuvola e' vuota e non e' utilizzabile.
    if (cloud.isEmpty()) fail("Il file PCD non contiene punti validi.");
    return cloud;
}

// ------------------------------------------------------------------ load

// Vedi PointCloudIO.h. Sceglie il parser in base all'estensione (case-insensitive)
// e apre il file in modalita' binaria (necessario per PLY/PCD binari; per i formati
// testuali i parser gestiscono comunque da soli i fine riga CRLF).
PointCloud load(const std::filesystem::path& path)
{
    // Estensione in minuscolo, cosi' ".PLY" e ".ply" sono equivalenti.
    std::string ext = path.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    std::ifstream file(path, std::ios::binary);
    if (!file) fail("Impossibile aprire il file: " + path.string());

    if (ext == ".ply") return loadPLY(file);
    if (ext == ".pcd") return loadPCD(file);
    if (ext == ".xyz" || ext == ".txt" || ext == ".pts" || ext == ".csv") return loadXYZ(file);
    fail("Formato non supportato: '" + ext + "'. Usa .ply, .pcd, .xyz, .txt, .pts o .csv.");
}

} // namespace voxelo::io
