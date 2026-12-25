// Option C9: C++ port of decode.py (the .mpf container, the SysEx transfer, the 7-bit unpack
// and the two header words). Verified byte-identical against decode.py's decoded.bin.
#include "poddecode.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

#include <zlib.h>

namespace pod
{

namespace
{

uint32_t be32(const uint8_t* p)
{
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
}

uint32_t le32(const uint8_t* p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

constexpr uint8_t kMfr[5] = {0xF0, 0x00, 0x01, 0x0C, 0x01};   // Line 6
constexpr uint8_t kCmdStart = 0x5A, kCmdData = 0x5B, kCmdEnd = 0x5C, kCmdEof = 0x5D;

// decode.py's unpack_block: groups of [carrier][d0..d6]; carrier bit (6-N) is bit 7 of dN.
void unpackBlock(const uint8_t* packed, size_t n, std::vector<uint8_t>& out)
{
    size_t k = 0;
    while (k < n)
    {
        const uint8_t carrier = packed[k++];
        for (int b = 0; b < 7 && k < n; ++b)
        {
            uint8_t v = packed[k++];
            if ((carrier >> (6 - b)) & 1) v |= 0x80;
            out.push_back(v);
        }
    }
}

bool inflateAll(const std::vector<uint8_t>& in, std::vector<uint8_t>& out, std::string& err)
{
    // the container states the inflated size in HEAD and dinf; grow until zlib is done
    uLongf cap = 1u << 20;
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        out.resize(cap);
        uLongf destLen = cap;
        const int rc = ::uncompress(out.data(), &destLen, in.data(), static_cast<uLong>(in.size()));
        if (rc == Z_OK)
        {
            out.resize(destLen);
            return true;
        }
        if (rc != Z_BUF_ERROR)
        {
            err = "zlib inflate failed: " + std::to_string(rc);
            return false;
        }
        cap *= 4;
    }
    err = "zlib inflate: output larger than expected";
    return false;
}

} // namespace

bool decodeMpf(const std::vector<uint8_t>& mpf, std::vector<uint8_t>& image, FirmwareInfo& info)
{
    image.clear();
    info = FirmwareInfo{};
    if (mpf.size() < 12 || std::memcmp(mpf.data(), "FORM", 4) != 0 ||
        std::memcmp(mpf.data() + 8, "L6FF", 4) != 0)
    {
        info.error = "not a FORM/L6FF container";
        return false;
    }

    const uint8_t* dataChunk = nullptr;
    size_t dataLen = 0;
    const uint8_t* headChunk = nullptr;
    size_t headLen = 0;
    const uint8_t* dinfChunk = nullptr;
    size_t dinfLen = 0;
    size_t off = 12;
    while (off + 8 <= mpf.size())
    {
        const uint32_t len = be32(&mpf[off + 4]);
        const uint8_t* p = &mpf[off + 8];
        if (off + 8 + len > mpf.size()) break;
        if (std::memcmp(&mpf[off], "data", 4) == 0) { dataChunk = p; dataLen = len; }
        else if (std::memcmp(&mpf[off], "HEAD", 4) == 0) { headChunk = p; headLen = len; }
        else if (std::memcmp(&mpf[off], "dinf", 4) == 0) { dinfChunk = p; dinfLen = len; }
        off += 8 + len + (len & 1);
    }
    if (!dataChunk)
    {
        info.error = "no data chunk";
        return false;
    }

    std::vector<uint8_t> sysex;
    {
        std::vector<uint8_t> comp(dataChunk, dataChunk + dataLen);
        if (!inflateAll(comp, sysex, info.error)) return false;
    }
    info.sysexLen = static_cast<uint32_t>(sysex.size());
    if (headChunk && headLen >= 20)
    {
        info.version = be32(headChunk + 4) >> 16;
        info.headSysexLen = be32(headChunk + 16);
        // MD5 is not needed to decode; the length check is what rejects a wrong file
    }
    if (dinfChunk && dinfLen >= 16 && info.headSysexLen == 0)
        info.headSysexLen = be32(dinfChunk + 12);

    // walk the F0..F7 messages: [F0 00 01 0C 01 cmd ... F7]
    std::vector<uint8_t> body;
    size_t i = 0;
    while (i < sysex.size())
    {
        if (sysex[i] != 0xF0)
        {
            info.error = "expected F0 at " + std::to_string(i);
            return false;
        }
        size_t j = i;
        while (j < sysex.size() && sysex[j] != 0xF7) ++j;
        if (j >= sysex.size())
        {
            info.error = "unterminated SysEx message";
            return false;
        }
        const uint8_t* m = &sysex[i];
        const size_t n = j + 1 - i;
        if (n < 6 || std::memcmp(m, kMfr, 5) != 0)
        {
            info.error = "unexpected SysEx message header";
            return false;
        }
        if (m[5] == kCmdData)
        {
            // F0 00 01 0C 01 5B seq 7F <packed...> <cks> F7
            if (n < 10)
            {
                info.error = "short data block";
                return false;
            }
            const size_t packedOff = 8;
            const size_t packedLen = n - 2 - packedOff;     // up to (not including) the checksum
            const uint8_t* packed = m + packedOff;
            const uint8_t cks = m[n - 2];
            uint32_t sum = 0x7F;
            for (size_t k = 0; k < packedLen; ++k) sum += packed[k];
            if ((sum & 0x7F) != cks) ++info.blockChecksumBad;
            unpackBlock(packed, packedLen, body);
            ++info.blocks;
        }
        i = j + 1;
    }

    // the transfer header: word0 = sum of the body as LE u32, word1 = body length
    if (body.size() < 8 || (body.size() % 4) != 0)
    {
        info.error = "image too short or not word aligned (sysex " + std::to_string(sysex.size()) +
                     ", blocks " + std::to_string(info.blocks) + ", body " +
                     std::to_string(body.size()) + ")";
        return false;
    }
    info.headerSum0 = le32(&body[0]);
    info.bodyLen = le32(&body[4]);
    uint32_t sum32 = 0;
    for (size_t k = 8; k < body.size(); k += 4) sum32 += le32(&body[k]);
    info.bodySum32 = sum32;
    info.imageLen = static_cast<uint32_t>(body.size());
    info.headerOk = (info.headerSum0 == sum32) && (info.bodyLen == info.imageLen - 8);
    if (!info.headerOk)
    {
        info.error = "transfer header does not match the body";
        return false;
    }
    image = std::move(body);
    return true;
}

bool loadMpf(const std::string& path, std::vector<uint8_t>& image, FirmwareInfo& info)
{
    // C38: the plugin's path is UTF-8; std::ifstream(std::string) takes the system code page on
    // Windows, so a folder with an accent or Cyrillic in its name never opened. A caller that
    // passes a code-page path (a command line) still works through the plain open.
    std::ifstream f;
    try { f.open(std::filesystem::u8path(path), std::ios::binary); }
    catch (const std::exception&) {}
    if (!f.is_open()) { f.clear(); f.open(path, std::ios::binary); }
    if (!f.is_open())
    {
        info = FirmwareInfo{};
        info.error = "cannot open " + path;
        return false;
    }
    std::vector<uint8_t> mpf((std::istreambuf_iterator<char>(f)), {});
    if (mpf.empty())
    {
        info = FirmwareInfo{};
        info.error = "empty file";
        return false;
    }
    return decodeMpf(mpf, image, info);
}

} // namespace pod
