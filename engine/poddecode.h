// Option C9: the .mpf firmware decoder, a C++ port of decode.py.
//
// The plugin user supplies Line 6's firmware file (motopod_2.54.mpf); the engine must not need
// the pre-decoded decoded.bin the earlier rounds used. This header is the whole public surface:
// loadMpf() returns the 8-byte transfer header + ARM image, byte-identical to decode.py's
// decoded.bin, plus the facts the container states about itself (version, MD5 of the inflated
// SysEx stream) so a wrong file is rejected early.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace pod
{

struct FirmwareInfo
{
    uint32_t version = 0;           // HEAD block, 0x0254 = v2.54
    uint32_t sysexLen = 0;          // inflated SysEx stream length
    uint32_t headSysexLen = 0;      // what the container says it is
    bool     md5Ok = false;         // reserved: the MD5 comparison is NOT implemented
    uint32_t imageLen = 0;          // header + body
    uint32_t bodySum32 = 0;         // sum of the body as little-endian u32
    uint32_t headerSum0 = 0;        // image[0..3] = that sum
    uint32_t bodyLen = 0;           // image[4..7] = that length
    bool     headerOk = false;
    uint32_t blocks = 0;            // SysEx data blocks
    uint32_t blockChecksumBad = 0;  // blocks whose stored checksum does not match
    std::string error;              // empty on success
};

// Decode an in-memory .mpf file. Returns false and fills info.error on a bad container.
bool decodeMpf(const std::vector<uint8_t>& mpf, std::vector<uint8_t>& image, FirmwareInfo& info);

// Read the file and decode it.
bool loadMpf(const std::string& path, std::vector<uint8_t>& image, FirmwareInfo& info);

} // namespace pod
