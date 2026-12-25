// La BEAN's own ARM7TDMI (ARMv4T) interpreter.
//
// Written for the POD's LPC2210 from the ARM architecture's published behaviour, and compared with another
// emulator by running both; no code was taken from one. Where the architecture leaves a case open, the
// choice is marked "choice:".
//
// One object = one processor with its memory map. Not thread safe: one thread at a time.
#pragma once
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

class ArmCore
{
public:
    enum Err { ok = 0, fetchUnmapped, readUnmapped, writeUnmapped, writeProtected, badInstruction, softwareInterrupt, badArgument };
    enum Prot { protRead = 1, protWrite = 2, protExec = 4, protAll = 7 };

    using MmioRead = uint32_t (*)(void* user, uint32_t offset, unsigned size);
    using MmioWrite = void (*)(void* user, uint32_t offset, unsigned size, uint32_t value);
    using CodeFn = void (*)(void* user, uint32_t address);
    using BlockFn = void (*)(void* user, uint32_t address, uint32_t bytes);
    using MemFn = void (*)(void* user, uint32_t address, unsigned size, uint32_t value);
    using ProtFn = bool (*)(void* user, uint32_t address, unsigned size, uint32_t value);   // true: handled, go on

    bool map(uint32_t base, uint32_t size, int prot);
    bool mapIo(uint32_t base, uint32_t size, MmioRead rd, void* rdUser, MmioWrite wr, void* wrUser);
    bool protect(uint32_t base, uint32_t size, int prot);
    bool read(uint32_t address, void* to, uint32_t size) const;      // plain memory only
    bool write(uint32_t address, const void* from, uint32_t size);   // ignores the protection

    bool onCode(uint32_t address, CodeFn fn, void* user);
    // Called where a block of code begins, with the block's whole length: up to and including the next
    // instruction that can jump or that writes the status register, at most to the end of the 1 KB page. A run
    // that ends inside a block still reports the whole block, and the next run reports the rest as a new one;
    // a run that ends where a block begins reports that one too.
    // The co-simulator's clock model is calibrated on this way of counting.
    void onBlock(BlockFn fn, void* user) { m_block = fn; m_blockUser = user; }
    void onRead(uint32_t first, uint32_t last, MemFn fn, void* user) { m_onRead.push_back({ first, last, fn, user }); }
    void onWrite(uint32_t first, uint32_t last, MemFn fn, void* user) { m_onWrite.push_back({ first, last, fn, user }); }
    void onProtected(ProtFn fn, void* user) { m_prot = fn; m_protUser = user; }

    // Exactly `count` instructions (one whose condition fails counts; a Thumb BL pair is one).
    Err run(uint64_t count);
    void stop() { m_stop = true; }
    uint64_t executed() const { return m_executed; }                 // by the last run()

    uint32_t reg(int i) const { return i == 15 ? m_pc : m_r[i]; }
    void setReg(int i, uint32_t v) { if (i == 15) m_pc = v & ~1u; else m_r[i] = v; }
    bool thumb() const { return m_t; }
    void setThumb(bool t) { m_t = t; }
    uint32_t cpsr() const;
    void setCpsr(uint32_t v);                                         // switches the register bank and T
    uint32_t spsr() const { return m_spsr[m_bank]; }
    void setSpsr(uint32_t v) { m_spsr[m_bank] = v; }

private:
    struct Region
    {
        uint32_t base = 0, size = 0;
        int prot = 0;
        std::unique_ptr<uint8_t[]> mem;                               // null: input/output
        std::unique_ptr<uint16_t[]> lengths[2];                       // block lengths (ARM, Thumb), 0 = not known yet; read-only memory only
        bool measured = false;                                        // some of them are filled in
        std::unique_ptr<uint8_t[]> hooked;                            // one flag per halfword, made on demand
        MmioRead rd = nullptr; void* rdUser = nullptr;
        MmioWrite wr = nullptr; void* wrUser = nullptr;
    };
    struct CodeHook { uint32_t address; CodeFn fn; void* user; };
    struct MemHook { uint32_t first, last; MemFn fn; void* user; };

    Region* find(uint32_t a) const
    {
        for (Region* r : m_map[a >> 28]) if (r != nullptr && a - r->base < r->size) return r;
        return nullptr;
    }
    static int bankOf(uint32_t mode);
    void switchBank(int to);
    void fail(Err e) { if (m_err == ok) m_err = e; m_stop = true; }
    void callCode(uint32_t a);
    static bool endsBlock(uint32_t op, bool thumb);
    uint32_t blockLength(Region* r, uint32_t a);
    static void forgetLengths(Region* r, uint32_t off, uint32_t size);

    uint32_t load(uint32_t a, unsigned size);
    void store(uint32_t a, unsigned size, uint32_t v);
    uint32_t loadSlow(Region* r, uint32_t a, unsigned size);
    void storeSlow(Region* r, uint32_t a, unsigned size, uint32_t v);

    void arm(uint32_t op);
    void armData(uint32_t op);
    void armMultiply(uint32_t op);
    void armHalf(uint32_t op);
    void armSingle(uint32_t op);
    void armBlock(uint32_t op);
    void thumbOp(uint32_t op);
    bool passes(uint32_t cond) const;

    uint32_t get(uint32_t i) const { return i == 15 ? m_pc + (m_t ? 4u : 8u) : m_r[i]; }
    void jump(uint32_t a) { m_next = a & (m_t ? ~1u : ~3u); }
    void jumpExchange(uint32_t a) { m_t = (a & 1u) != 0; m_next = a & (m_t ? ~1u : ~3u); }
    void exceptionReturn(uint32_t a) { setCpsr(spsr()); m_next = a & (m_t ? ~1u : ~3u); }
    void nz(uint32_t v) { m_n = v >> 31; m_z = v == 0; }
    uint32_t add(uint32_t a, uint32_t b, uint32_t c, bool flags)
    {
        const uint64_t s = uint64_t(a) + b + c;
        const uint32_t v = uint32_t(s);
        if (flags) { nz(v); m_c = uint32_t(s >> 32); m_v = (~(a ^ b) & (a ^ v)) >> 31; }
        return v;
    }
    uint32_t shift(uint32_t kind, uint32_t v, uint32_t by, uint32_t& carry) const;     // by a register: 0..255

    uint32_t m_r[15] = {};
    uint32_t m_pc = 0, m_next = 0;
    uint32_t m_n = 0, m_z = 0, m_c = 0, m_v = 0;                      // 0 or 1 each
    bool m_t = false;
    uint32_t m_mode = 0x13, m_masks = 0xC0;                           // the mode bits; I and F
    int m_bank = 1;                                                   // 0 user/system, 1 svc, 2 abt, 3 und, 4 irq, 5 fiq
    uint32_t m_sp[6] = {}, m_lr[6] = {}, m_spsr[6] = {};
    uint32_t m_high[2][5] = {};                                       // r8..r12: [0] everyone's, [1] fiq's

    bool m_stop = false;
    Err m_err = ok;
    uint64_t m_executed = 0;

    std::vector<std::unique_ptr<Region>> m_regions;
    Region* m_map[16][4] = {};
    std::vector<CodeHook> m_code;
    std::vector<MemHook> m_onRead, m_onWrite;
    BlockFn m_block = nullptr; void* m_blockUser = nullptr;
    ProtFn m_prot = nullptr; void* m_protUser = nullptr;
};
