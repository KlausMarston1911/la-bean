// Option C9: poddecode_main - decode a .mpf and write the image, with the container's facts.
//   poddecode <in.mpf> <out.bin>
// Used to verify the C++ port byte-identically against decode.py's decoded.bin.
#include "poddecode.h"

#include <cstdio>
#include <cstdlib>
#include <string>

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::fprintf(stderr, "usage: %s <in.mpf> <out.bin>\n", argv[0]);
        return 2;
    }
    std::vector<uint8_t> image;
    pod::FirmwareInfo info;
    if (!pod::loadMpf(argv[1], image, info))
    {
        std::printf("decode failed: %s\n", info.error.c_str());
        std::printf("  sysex %u ; blocks %u ; image %u ; body %u\n", info.sysexLen, info.blocks,
                    info.imageLen, info.bodyLen);
        return 1;
    }
    std::FILE* f = std::fopen(argv[2], "wb");
    if (!f)
    {
        std::fprintf(stderr, "cannot write %s\n", argv[2]);
        return 1;
    }
    std::fwrite(image.data(), 1, image.size(), f);
    std::fclose(f);
    std::printf("version %u.%02X ; sysex %u bytes ; image %u bytes (body %u) ; blocks %u ; "
                "bad checksums %u ; header %08X/%u %s\n",
                info.version >> 8, info.version & 0xFF, info.sysexLen, info.imageLen, info.bodyLen,
                info.blocks, info.blockChecksumBad, info.headerSum0, info.bodyLen,
                info.headerOk ? "OK" : "MISMATCH");
    unsigned md5 = 0;
    (void)md5;
    return 0;
}
