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

namespace voxelo::io {
namespace {

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error(msg); }

bool isDigit(char c) { return c >= '0' && c <= '9'; }

// Parser di float indipendente dal locale (strtof dipende dal locale C,
// e con locale italiano potrebbe aspettarsi la virgola come separatore).
bool parseFloat(const char*& p, float& out)
{
    const char* s = p;
    bool neg = false;
    if (*s == '+' || *s == '-') {
        neg = (*s == '-');
        ++s;
    }

    std::uint64_t mant = 0;
    int exp10 = 0;
    int digits = 0;
    bool any = false;

    for (; isDigit(*s); ++s) {
        any = true;
        if (digits < 18) {
            mant = mant * 10 + static_cast<unsigned>(*s - '0');
            if (mant != 0) ++digits;
        } else {
            ++exp10;
        }
    }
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
    if (!any) return false;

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
                if (e < 10000) e = e * 10 + (*t - '0');
            exp10 += eneg ? -e : e;
            s = t;
        }
    }

    const double v = static_cast<double>(mant) * std::pow(10.0, exp10);
    out = static_cast<float>(neg ? -v : v);
    p = s;
    return true;
}

std::uint8_t toByte(double v)
{
    return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0) + 0.5);
}

std::string trim(std::string s)
{
    while (!s.empty() && (s.back() == '\r' || s.back() == ' ' || s.back() == '\t')) s.pop_back();
    std::size_t i = 0;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    return s.substr(i);
}

// ---------------------------------------------------------------- PLY types

enum class PlyType { I8, U8, I16, U16, I32, U32, F32, F64 };

PlyType parsePlyType(const std::string& t)
{
    if (t == "char" || t == "int8") return PlyType::I8;
    if (t == "uchar" || t == "uint8") return PlyType::U8;
    if (t == "short" || t == "int16") return PlyType::I16;
    if (t == "ushort" || t == "uint16") return PlyType::U16;
    if (t == "int" || t == "int32") return PlyType::I32;
    if (t == "uint" || t == "uint32") return PlyType::U32;
    if (t == "float" || t == "float32") return PlyType::F32;
    if (t == "double" || t == "float64") return PlyType::F64;
    fail("PLY: tipo di dato non supportato: " + t);
}

std::size_t plySize(PlyType t)
{
    switch (t) {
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

bool plyIsFloat(PlyType t) { return t == PlyType::F32 || t == PlyType::F64; }

template <class T>
double readAs(const char* src)
{
    T v;
    std::memcpy(&v, src, sizeof(T));
    return static_cast<double>(v);
}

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

enum Role { RoleNone = -1, RoleX = 0, RoleY, RoleZ, RoleR, RoleG, RoleB, RoleCount };

struct PlyProperty {
    PlyType type{PlyType::F32};
    int role{RoleNone};
    std::size_t offset{0}; // offset nel record binario
};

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
bool parseToken(const char*& p, double& out)
{
    float f = 0.f;
    if (parseFloat(p, f)) {
        out = f;
        return true;
    }
    const char* s = p;
    if (*s == '+' || *s == '-') ++s;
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
bool lzfDecompress(const std::uint8_t* in, std::size_t inLen, std::uint8_t* out, std::size_t outLen)
{
    std::size_t ip = 0, op = 0;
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
            if (len == 7) {
                if (ip >= inLen) return false;
                len += in[ip++];
            }
            if (ip >= inLen) return false;
            const std::size_t off = (static_cast<std::size_t>(ctrl & 0x1f) << 8) + in[ip++] + 1;
            len += 2;
            if (off > op || op + len > outLen) return false;
            for (std::size_t k = 0; k < len; ++k) out[op + k] = out[op - off + k]; // puo' sovrapporsi
            op += len;
        }
    }
    return op == outLen;
}

} // namespace

// ------------------------------------------------------------------- XYZ

PointCloud loadXYZ(std::istream& in)
{
    PointCloud cloud;
    std::string line;

    while (std::getline(in, line)) {
        for (char& ch : line)
            if (ch == ',' || ch == ';' || ch == '\t' || ch == '\r') ch = ' ';

        const char* p = line.c_str();
        while (*p == ' ') ++p;
        if (*p == '\0' || *p == '#') continue;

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

    if (cloud.empty()) fail("Nessun punto valido trovato nel file.");
    return cloud;
}

// ------------------------------------------------------------------- PLY

PointCloud loadPLY(std::istream& in)
{
    std::string line;
    if (!std::getline(in, line) || trim(line) != "ply") fail("File PLY non valido (manca l'intestazione 'ply').");

    enum class Format { Ascii, BinaryLE } format = Format::Ascii;
    bool formatSeen = false;
    std::size_t vertexCount = 0;
    bool inVertexElement = false;
    bool vertexSeen = false;
    bool otherElementBeforeVertex = false;
    std::vector<std::pair<std::string, PlyType>> rawProps;
    bool headerEnded = false;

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
                if (!vertexSeen) otherElementBeforeVertex = true;
            }
        } else if (key == "property" && inVertexElement) {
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

    std::vector<PlyProperty> props;
    props.reserve(rawProps.size());
    std::size_t stride = 0;
    int roleIndex[RoleCount];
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
    const bool hasColor = roleIndex[RoleR] >= 0 && roleIndex[RoleG] >= 0 && roleIndex[RoleB] >= 0;

    PointCloud cloud;
    cloud.reserve(vertexCount, hasColor);

    auto colorValue = [&](int idx, double raw) {
        // colori float: si assume range [0,1]
        return toByte(plyIsFloat(props[static_cast<std::size_t>(idx)].type) ? raw * 255.0 : raw);
    };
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

    std::vector<double> val(props.size());

    if (format == Format::Ascii) {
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

PointCloud loadPCD(std::istream& in)
{
    std::vector<std::string> names;
    std::vector<std::size_t> sizes, counts;
    std::vector<char> types;
    std::size_t width = 0, height = 1, points = 0;
    bool pointsSeen = false;
    std::string dataMode;
    std::string line;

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
            break;
        }
    }

    if (dataMode.empty()) fail("Intestazione PCD incompleta (manca la riga DATA).");
    if (names.empty() || sizes.size() != names.size() || types.size() != names.size())
        fail("PCD: le righe FIELDS, SIZE e TYPE non sono coerenti.");
    if (counts.empty()) counts.assign(names.size(), 1);
    if (counts.size() != names.size()) fail("PCD: la riga COUNT non e' coerente con FIELDS.");
    if (!pointsSeen) points = width * height;
    if (points == 0) fail("Il file PCD non contiene punti.");

    struct Field {
        char type;
        std::size_t size, count, offset, column;
    };
    std::vector<Field> fields;
    std::size_t stride = 0, columns = 0;
    int ix = -1, iy = -1, iz = -1, ic = -1;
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
    const bool hasColor = ic >= 0 && fields[static_cast<std::size_t>(ic)].size == 4 && fields[static_cast<std::size_t>(ic)].count == 1;

    PointCloud cloud;
    cloud.reserve(points, hasColor);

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
    auto emitBinary = [&](const char* px, const char* py, const char* pz, const char* pc) {
        std::uint32_t rgb = 0;
        if (hasColor) std::memcpy(&rgb, pc, 4); // il colore e' un uint32 (o un float con gli stessi bit)
        emit(readNumber(px, fx.type, fx.size), readNumber(py, fy.type, fy.size), readNumber(pz, fz.type, fz.size), rgb);
    };
    const std::size_t colorOffset = hasColor ? fields[static_cast<std::size_t>(ic)].offset : 0;

    if (dataMode == "ascii") {
        std::vector<double> row(columns);
        std::size_t done = 0;
        while (done < points && std::getline(in, line)) {
            const char* p = line.c_str();
            while (*p == ' ' || *p == '\t' || *p == '\r') ++p;
            if (*p == '\0') continue;
            for (std::size_t i = 0; i < columns; ++i) {
                while (*p == ' ' || *p == '\t') ++p;
                if (!parseToken(p, row[i])) fail("PCD: riga di punto non valida.");
            }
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
        std::uint32_t compressedSize = 0, uncompressedSize = 0;
        in.read(reinterpret_cast<char*>(&compressedSize), 4);
        in.read(reinterpret_cast<char*>(&uncompressedSize), 4);
        if (!in) fail("File PCD troncato.");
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
        for (std::size_t i = 0; i < points; ++i) {
            auto at = [&](const Field& f) { return data.data() + points * f.offset + i * f.size * f.count; };
            emitBinary(at(fx), at(fy), at(fz), hasColor ? at(fields[static_cast<std::size_t>(ic)]) : nullptr);
        }
    } else {
        fail("PCD: modalita' DATA '" + dataMode + "' non supportata.");
    }

    if (cloud.empty()) fail("Il file PCD non contiene punti validi.");
    return cloud;
}

// ------------------------------------------------------------------ load

PointCloud load(const std::filesystem::path& path)
{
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
