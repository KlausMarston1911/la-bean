// See armcore.h.
#include "armcore.h"
#include <algorithm>

namespace
{
inline uint32_t ror(uint32_t v, uint32_t by) { by &= 31; return by == 0 ? v : (v >> by) | (v << (32 - by)); }
inline uint32_t bit(uint32_t v, int i) { return (v >> i) & 1u; }
inline uint32_t peek(const uint8_t* p, unsigned size)
{
    if (size == 4) { uint32_t v; std::memcpy(&v, p, 4); return v; }
    if (size == 2) { uint16_t v; std::memcpy(&v, p, 2); return v; }
    return *p;
}
inline void poke(uint8_t* p, unsigned size, uint32_t v)
{
    if (size == 4) std::memcpy(p, &v, 4);
    else if (size == 2) { const uint16_t h = uint16_t(v); std::memcpy(p, &h, 2); }
    else *p = uint8_t(v);
}
inline int count(uint32_t list) { int n = 0; for (; list != 0; list &= list - 1) ++n; return n; }
}

// ---------------------------------------------------------------- the memory map
bool ArmCore::map(uint32_t base, uint32_t size, int prot)
{
    if (size == 0 || uint64_t(base) + size > 0x100000000ull || (base >> 28) != ((base + size - 1) >> 28)) return false;
    for (Region*& slot : m_map[base >> 28])
        if (slot == nullptr)
        {
            m_regions.push_back(std::make_unique<Region>());
            slot = m_regions.back().get();
            slot->base = base; slot->size = size; slot->prot = prot;
            slot->mem = std::make_unique<uint8_t[]>(size);
            std::memset(slot->mem.get(), 0, size);
            // all memory is taken here: nothing may be allocated while the emulation runs (real-time threads)
            for (auto& l : slot->lengths)
            {
                l = std::make_unique<uint16_t[]>(size / 2 + 1);
                std::memset(l.get(), 0, (size / 2 + 1) * sizeof(uint16_t));
            }
            return true;
        }
    return false;
}

bool ArmCore::mapIo(uint32_t base, uint32_t size, MmioRead rd, void* rdUser, MmioWrite wr, void* wrUser)
{
    if (!map(base, size, protRead | protWrite)) return false;
    Region* r = m_regions.back().get();
    r->mem.reset();
    r->lengths[0].reset();
    r->lengths[1].reset();
    r->rd = rd; r->rdUser = rdUser; r->wr = wr; r->wrUser = wrUser;
    return true;
}

bool ArmCore::protect(uint32_t base, uint32_t size, int prot)
{
    Region* r = find(base);
    if (r == nullptr || !r->mem || r->base != base || r->size != size) return false;    // whole regions only
    r->prot = prot;
    return true;
}

bool ArmCore::read(uint32_t a, void* to, uint32_t size) const
{
    const Region* r = find(a);
    if (r == nullptr || !r->mem || size > r->size - (a - r->base)) return false;
    std::memcpy(to, r->mem.get() + (a - r->base), size);
    return true;
}

bool ArmCore::write(uint32_t a, const void* from, uint32_t size)
{
    Region* r = find(a);
    if (r == nullptr || !r->mem || size > r->size - (a - r->base)) return false;
    if (size == 0) return true;
    const uint32_t off = a - r->base;
    std::memcpy(r->mem.get() + off, from, size);
    if (r->measured) forgetLengths(r, off, size);
    return true;
}

// The code there has changed: its 1 KB pages are measured again (no block crosses a page).
void ArmCore::forgetLengths(Region* r, uint32_t off, uint32_t size)
{
    const uint32_t first = (off & ~1023u) / 2, end = std::min(((off + size - 1) | 1023u) + 1, r->size) / 2;
    for (auto& l : r->lengths) std::memset(l.get() + first, 0, (end - first) * sizeof(uint16_t));
}

bool ArmCore::onCode(uint32_t a, CodeFn fn, void* user)
{
    Region* r = find(a);
    if (r == nullptr || !r->mem) return false;
    if (!r->hooked)
    {
        r->hooked = std::make_unique<uint8_t[]>(r->size / 2 + 1);
        std::memset(r->hooked.get(), 0, r->size / 2 + 1);
    }
    r->hooked[(a - r->base) >> 1] = 1;
    m_code.push_back({ a, fn, user });
    return true;
}

void ArmCore::callCode(uint32_t a)
{
    for (const CodeHook& h : m_code) if (h.address == a) h.fn(h.user, a);
}

// choice: an address that is not a multiple of the size reads and writes just there (no rotation, as on
// later ARMs). The POD's firmware doesn't do it.
uint32_t ArmCore::load(uint32_t a, unsigned size)
{
    Region* r = find(a);
    if (r != nullptr && r->mem && size <= r->size - (a - r->base) && m_onRead.empty())
        return peek(r->mem.get() + (a - r->base), size);
    return loadSlow(r, a, size);
}

uint32_t ArmCore::loadSlow(Region* r, uint32_t a, unsigned size)
{
    if (r == nullptr || size > r->size - (a - r->base)) { fail(readUnmapped); return 0; }
    if (!r->mem)
    {
        const uint32_t v = r->rd(r->rdUser, a - r->base, size);
        return size == 4 ? v : v & (size == 2 ? 0xFFFFu : 0xFFu);
    }
    const uint32_t v = peek(r->mem.get() + (a - r->base), size);
    for (const MemHook& h : m_onRead) if (a >= h.first && a <= h.last) h.fn(h.user, a, size, 0);
    return v;
}

void ArmCore::store(uint32_t a, unsigned size, uint32_t v)
{
    Region* r = find(a);
    if (r != nullptr && r->mem && (r->prot & protWrite) != 0 && !r->measured && size <= r->size - (a - r->base) && m_onWrite.empty())
        poke(r->mem.get() + (a - r->base), size, v);
    else
        storeSlow(r, a, size, v);
}

void ArmCore::storeSlow(Region* r, uint32_t a, unsigned size, uint32_t v)
{
    if (size != 4) v &= size == 2 ? 0xFFFFu : 0xFFu;
    if (r == nullptr || size > r->size - (a - r->base)) { fail(writeUnmapped); return; }
    if (!r->mem) { r->wr(r->wrUser, a - r->base, size, v); return; }
    for (const MemHook& h : m_onWrite) if (a >= h.first && a <= h.last) h.fn(h.user, a, size, v);
    if ((r->prot & protWrite) == 0)
    {
        if (m_prot == nullptr || !m_prot(m_protUser, a, size, v)) fail(writeProtected);
        return;
    }
    poke(r->mem.get() + (a - r->base), size, v);
    if (r->measured) forgetLengths(r, a - r->base, size);
}

// ---------------------------------------------------------------- the status register and the banks
int ArmCore::bankOf(uint32_t mode)
{
    switch (mode & 0x1F)
    {
        case 0x13: return 1;
        case 0x17: return 2;
        case 0x1B: return 3;
        case 0x12: return 4;
        case 0x11: return 5;
        default: return 0;                                            // user, system
    }
}

void ArmCore::switchBank(int to)
{
    if (to == m_bank) return;
    m_sp[m_bank] = m_r[13];
    m_lr[m_bank] = m_r[14];
    if ((m_bank == 5) != (to == 5))
        for (int i = 0; i < 5; ++i)
        {
            m_high[m_bank == 5][i] = m_r[8 + i];
            m_r[8 + i] = m_high[to == 5][i];
        }
    m_bank = to;
    m_r[13] = m_sp[to];
    m_r[14] = m_lr[to];
}

uint32_t ArmCore::cpsr() const
{
    return (m_n << 31) | (m_z << 30) | (m_c << 29) | (m_v << 28) | m_masks | (m_t ? 0x20u : 0u) | m_mode;
}

void ArmCore::setCpsr(uint32_t v)
{
    m_n = bit(v, 31); m_z = bit(v, 30); m_c = bit(v, 29); m_v = bit(v, 28);
    m_masks = v & 0xC0u;
    m_t = bit(v, 5) != 0;
    m_mode = v & 0x1Fu;
    switchBank(bankOf(m_mode));
}

bool ArmCore::passes(uint32_t cond) const
{
    switch (cond)
    {
        case 0x0: return m_z != 0;
        case 0x1: return m_z == 0;
        case 0x2: return m_c != 0;
        case 0x3: return m_c == 0;
        case 0x4: return m_n != 0;
        case 0x5: return m_n == 0;
        case 0x6: return m_v != 0;
        case 0x7: return m_v == 0;
        case 0x8: return m_c != 0 && m_z == 0;
        case 0x9: return m_c == 0 || m_z != 0;
        case 0xA: return m_n == m_v;
        case 0xB: return m_n != m_v;
        case 0xC: return m_z == 0 && m_n == m_v;
        case 0xD: return m_z != 0 || m_n != m_v;
        default: return true;
    }
}

// A shift by a register's low byte. By 0: value and carry stay.
uint32_t ArmCore::shift(uint32_t kind, uint32_t v, uint32_t by, uint32_t& carry) const
{
    if (by == 0) return v;
    switch (kind)
    {
        case 0:
            if (by < 32) { carry = bit(v, int(32 - by)); return v << by; }
            carry = by == 32 ? v & 1u : 0u;
            return 0;
        case 1:
            if (by < 32) { carry = bit(v, int(by - 1)); return v >> by; }
            carry = by == 32 ? v >> 31 : 0u;
            return 0;
        case 2:
            if (by < 32) { carry = bit(v, int(by - 1)); return uint32_t(int32_t(v) >> by); }
            carry = v >> 31;
            return uint32_t(int32_t(v) >> 31);
        default:
            v = ror(v, by);
            carry = v >> 31;
            return v;
    }
}

// ---------------------------------------------------------------- ARM instructions
void ArmCore::arm(uint32_t op)
{
    const uint32_t cond = op >> 28;
    if (cond != 0xE)
    {
        if (cond == 0xF) { fail(badInstruction); return; }
        if (!passes(cond)) return;
    }
    switch ((op >> 25) & 7)
    {
        case 0:
            if ((op & 0x90u) == 0x90u)
            {
                if ((op & 0x60u) != 0) armHalf(op);
                else armMultiply(op);
                return;
            }
            if ((op & 0x0FFFFFF0u) == 0x012FFF10u) { jumpExchange(get(op & 15)); return; }
            armData(op);
            return;
        case 1: armData(op); return;
        case 3: if ((op & 0x10u) != 0) { fail(badInstruction); return; }
        // fall through
        case 2: armSingle(op); return;
        case 4: armBlock(op); return;
        case 5:
        {
            const uint32_t to = m_pc + 8 + uint32_t(int32_t(op << 8) >> 6);
            if ((op & 0x01000000u) != 0) m_r[14] = m_pc + 4;
            m_next = to & ~3u;
            return;
        }
        default:
            fail((op & 0x0F000000u) == 0x0F000000u ? softwareInterrupt : badInstruction);
            return;
    }
}

void ArmCore::armData(uint32_t op)
{
    const uint32_t what = (op >> 21) & 15;
    const bool s = (op & 0x00100000u) != 0;
    const uint32_t rd = (op >> 12) & 15;
    if (!s && what >= 8 && what <= 11)                               // MRS, MSR
    {
        const bool saved = (op & 0x00400000u) != 0;
        if ((op & 0x0FBF0FFFu) == 0x010F0000u)
        {
            if (rd == 15) { fail(badInstruction); return; }
            m_r[rd] = saved ? spsr() : cpsr();
            return;
        }
        uint32_t v;
        if ((op & 0x0FB0F000u) == 0x0320F000u) v = ror(op & 0xFF, ((op >> 8) & 15) * 2);
        else if ((op & 0x0FB0FFF0u) == 0x0120F000u) v = get(op & 15);
        else { fail(badInstruction); return; }
        uint32_t mask = 0;
        if ((op & 0x00010000u) != 0) mask |= 0x000000FFu;
        if ((op & 0x00020000u) != 0) mask |= 0x0000FF00u;
        if ((op & 0x00040000u) != 0) mask |= 0x00FF0000u;
        if ((op & 0x00080000u) != 0) mask |= 0xFF000000u;
        if (saved) { m_spsr[m_bank] = (m_spsr[m_bank] & ~mask) | (v & mask); return; }
        if (m_mode == 0x10) mask &= 0xFF000000u;                     // user mode: the flags only
        mask &= ~0x20u;                                              // T changes by BX only
        setCpsr((cpsr() & ~mask) | (v & mask));
        return;
    }
    uint32_t b, carry = m_c;
    if ((op & 0x02000000u) != 0)
    {
        const uint32_t by = ((op >> 8) & 15) * 2;
        b = ror(op & 0xFF, by);
        if (by != 0) carry = b >> 31;
    }
    else
    {
        b = get(op & 15);
        const uint32_t kind = (op >> 5) & 3;
        if ((op & 0x10u) != 0) b = shift(kind, b, get((op >> 8) & 15) & 0xFF, carry);
        else
        {
            const uint32_t by = (op >> 7) & 31;
            if (by != 0) b = shift(kind, b, by, carry);
            else if (kind == 3) { const uint32_t out = b & 1; b = (b >> 1) | (m_c << 31); carry = out; }    // RRX
            else if (kind != 0) b = shift(kind, b, 32, carry);
        }
    }
    const uint32_t a = get((op >> 16) & 15);
    const bool back = s && rd == 15;                                  // the flags come from the saved status
    const bool f = s && !back;
    uint32_t v = 0;
    bool logic = false, write = true;
    switch (what)
    {
        case 0x0: v = a & b; logic = true; break;
        case 0x1: v = a ^ b; logic = true; break;
        case 0x2: v = add(a, ~b, 1, f); break;
        case 0x3: v = add(b, ~a, 1, f); break;
        case 0x4: v = add(a, b, 0, f); break;
        case 0x5: v = add(a, b, m_c, f); break;
        case 0x6: v = add(a, ~b, m_c, f); break;
        case 0x7: v = add(b, ~a, m_c, f); break;
        case 0x8: v = a & b; logic = true; write = false; break;
        case 0x9: v = a ^ b; logic = true; write = false; break;
        case 0xA: add(a, ~b, 1, true); return;
        case 0xB: add(a, b, 0, true); return;
        case 0xC: v = a | b; logic = true; break;
        case 0xD: v = b; logic = true; break;
        case 0xE: v = a & ~b; logic = true; break;
        default: v = ~b; logic = true; break;
    }
    if (logic && (f || !write)) { nz(v); m_c = carry; }
    if (!write) return;
    if (rd != 15) m_r[rd] = v;
    else if (back) exceptionReturn(v);
    else jumpExchange(v);                                             // choice: bit 0 selects Thumb, as on later ARMs
}

void ArmCore::armMultiply(uint32_t op)
{
    const uint32_t rm = get(op & 15), rs = get((op >> 8) & 15);
    const uint32_t hi = (op >> 16) & 15, lo = (op >> 12) & 15;
    const bool s = (op & 0x00100000u) != 0;
    if ((op & 15) == 15 || hi == 15) { fail(badInstruction); return; }
    if ((op & 0x0FC00000u) == 0)                                     // MUL, MLA
    {
        uint32_t v = rm * rs;
        if ((op & 0x00200000u) != 0) v += get(lo);
        m_r[hi] = v;
        if (s) nz(v);
    }
    else if ((op & 0x0F800000u) == 0x00800000u && lo != 15)          // UMULL, UMLAL, SMULL, SMLAL
    {
        uint64_t v = (op & 0x00400000u) != 0 ? uint64_t(int64_t(int32_t(rm)) * int32_t(rs)) : uint64_t(rm) * rs;
        if ((op & 0x00200000u) != 0) v += (uint64_t(m_r[hi]) << 32) | m_r[lo];
        m_r[lo] = uint32_t(v);
        m_r[hi] = uint32_t(v >> 32);
        if (s) { m_n = uint32_t(v >> 63); m_z = v == 0; }
    }
    else if ((op & 0x0FB00F00u) == 0x01000000u && lo != 15)          // SWP, SWPB
    {
        const unsigned size = (op & 0x00400000u) != 0 ? 1 : 4;
        const uint32_t a = m_r[hi], old = load(a, size);
        if (m_err != ok) return;
        store(a, size, rm);
        if (m_err == ok) m_r[lo] = old;
    }
    else
        fail(badInstruction);
}

void ArmCore::armHalf(uint32_t op)
{
    const uint32_t rn = (op >> 16) & 15, rd = (op >> 12) & 15, kind = (op >> 5) & 3;
    const bool pre = (op & 0x01000000u) != 0, up = (op & 0x00800000u) != 0, isLoad = (op & 0x00100000u) != 0;
    if (!isLoad && kind != 1) { fail(badInstruction); return; }
    const uint32_t off = (op & 0x00400000u) != 0 ? ((op >> 4) & 0xF0u) | (op & 15) : get(op & 15);
    const uint32_t base = get(rn), moved = up ? base + off : base - off, a = pre ? moved : base;
    const bool wb = !pre || (op & 0x00200000u) != 0;
    if (isLoad)
    {
        uint32_t v = load(a, kind == 2 ? 1 : 2);
        if (m_err != ok) return;
        if (kind == 2) v = uint32_t(int32_t(int8_t(v)));
        else if (kind == 3) v = uint32_t(int32_t(int16_t(v)));
        if (wb && rn != 15) m_r[rn] = moved;
        if (rd == 15) jump(v); else m_r[rd] = v;
    }
    else
    {
        store(a, 2, get(rd));
        if (m_err == ok && wb && rn != 15) m_r[rn] = moved;
    }
}

void ArmCore::armSingle(uint32_t op)
{
    const uint32_t rn = (op >> 16) & 15, rd = (op >> 12) & 15;
    const bool pre = (op & 0x01000000u) != 0, up = (op & 0x00800000u) != 0;
    const unsigned size = (op & 0x00400000u) != 0 ? 1 : 4;
    uint32_t off;
    if ((op & 0x02000000u) == 0) off = op & 0xFFF;
    else
    {
        uint32_t carry = 0;
        const uint32_t kind = (op >> 5) & 3, by = (op >> 7) & 31;
        off = get(op & 15);
        if (by != 0) off = shift(kind, off, by, carry);
        else if (kind == 3) off = (off >> 1) | (m_c << 31);
        else if (kind != 0) off = shift(kind, off, 32, carry);
    }
    const uint32_t base = get(rn), moved = up ? base + off : base - off, a = pre ? moved : base;
    const bool wb = !pre || (op & 0x00200000u) != 0;
    if ((op & 0x00100000u) != 0)
    {
        const uint32_t v = load(a, size);
        if (m_err != ok) return;
        if (wb && rn != 15) m_r[rn] = moved;
        if (rd == 15) jumpExchange(v);                                // choice: as on later ARMs
        else m_r[rd] = v;
    }
    else
    {
        store(a, size, get(rd));                                      // choice: a stored PC is its address + 8
        if (m_err == ok && wb && rn != 15) m_r[rn] = moved;
    }
}

void ArmCore::armBlock(uint32_t op)
{
    const uint32_t rn = (op >> 16) & 15, list = op & 0xFFFF;
    const bool pre = (op & 0x01000000u) != 0, up = (op & 0x00800000u) != 0, sBit = (op & 0x00400000u) != 0,
               wb = (op & 0x00200000u) != 0, isLoad = (op & 0x00100000u) != 0;
    if (list == 0 || rn == 15) { fail(badInstruction); return; }
    const uint32_t base = m_r[rn], bytes = uint32_t(count(list)) * 4;
    const uint32_t moved = up ? base + bytes : base - bytes;
    uint32_t a = up ? (pre ? base + 4 : base) : (pre ? moved : moved + 4);
    const bool returns = sBit && isLoad && (list & 0x8000u) != 0;
    const bool userRegs = sBit && !returns;                           // the user bank's registers
    const int bankNow = m_bank;
    if (isLoad)
    {
        uint32_t got[16];
        for (int i = 0; i < 16; ++i) if (bit(list, i)) { got[i] = load(a, 4); a += 4; if (m_err != ok) return; }
        if (wb) m_r[rn] = moved;                                      // a loaded base wins
        if (userRegs) switchBank(0);
        for (int i = 0; i < 15; ++i) if (bit(list, i)) m_r[i] = got[i];
        if (userRegs) switchBank(bankNow);
        if (returns) exceptionReturn(got[15]);
        else if ((list & 0x8000u) != 0) jumpExchange(got[15]);
    }
    else
    {
        if (userRegs) switchBank(0);
        uint32_t v[16];
        for (int i = 0; i < 16; ++i) v[i] = get(uint32_t(i));         // choice: a stored base is the old one
        if (userRegs) switchBank(bankNow);
        for (int i = 0; i < 16; ++i) if (bit(list, i)) { store(a, 4, v[i]); a += 4; if (m_err != ok) return; }
        if (wb) m_r[rn] = moved;
    }
}

// ---------------------------------------------------------------- Thumb instructions
void ArmCore::thumbOp(uint32_t op)
{
    const uint32_t d = op & 7, s = (op >> 3) & 7, n = (op >> 6) & 7, imm5 = (op >> 6) & 31, r8 = (op >> 8) & 7, imm8 = op & 0xFF;
    switch (op >> 11)
    {
        case 0x00:                                                    // LSL #; by 0 = MOV, the carry stays
        case 0x01:
        case 0x02:
        {
            const uint32_t kind = op >> 11;
            m_r[d] = shift(kind, m_r[s], imm5 == 0 && kind != 0 ? 32 : imm5, m_c);
            nz(m_r[d]);
            return;
        }
        case 0x03:
        {
            const uint32_t b = (op & 0x0400u) != 0 ? n : m_r[n];
            m_r[d] = (op & 0x0200u) != 0 ? add(m_r[s], ~b, 1, true) : add(m_r[s], b, 0, true);
            return;
        }
        case 0x04: m_r[r8] = imm8; nz(imm8); return;
        case 0x05: add(m_r[r8], ~imm8, 1, true); return;
        case 0x06: m_r[r8] = add(m_r[r8], imm8, 0, true); return;
        case 0x07: m_r[r8] = add(m_r[r8], ~imm8, 1, true); return;
        case 0x08:
            if ((op & 0x0400u) == 0)
            {
                uint32_t& x = m_r[d];
                const uint32_t y = m_r[s];
                switch ((op >> 6) & 15)
                {
                    case 0x0: nz(x &= y); return;
                    case 0x1: nz(x ^= y); return;
                    case 0x2: x = shift(0, x, y & 0xFF, m_c); nz(x); return;
                    case 0x3: x = shift(1, x, y & 0xFF, m_c); nz(x); return;
                    case 0x4: x = shift(2, x, y & 0xFF, m_c); nz(x); return;
                    case 0x5: x = add(x, y, m_c, true); return;
                    case 0x6: x = add(x, ~y, m_c, true); return;
                    case 0x7: x = shift(3, x, y & 0xFF, m_c); nz(x); return;
                    case 0x8: nz(x & y); return;
                    case 0x9: x = add(0, ~y, 1, true); return;
                    case 0xA: add(x, ~y, 1, true); return;
                    case 0xB: add(x, y, 0, true); return;
                    case 0xC: nz(x |= y); return;
                    case 0xD: nz(x *= y); return;
                    case 0xE: nz(x &= ~y); return;
                    default: nz(x = ~y); return;
                }
            }
            else
            {
                const uint32_t rd = (op & 7) | ((op >> 4) & 8), y = get((op >> 3) & 15);
                switch ((op >> 8) & 3)
                {
                    case 0:
                    {
                        const uint32_t v = get(rd) + y;
                        if (rd == 15) jump(v); else m_r[rd] = v;
                        return;
                    }
                    case 1: add(get(rd), ~y, 1, true); return;
                    case 2: if (rd == 15) jump(y); else m_r[rd] = y; return;
                    default:
                        if ((op & 0x87u) != 0) { fail(badInstruction); return; }
                        jumpExchange(y);
                        return;
                }
            }
        case 0x09:
        {
            const uint32_t v = load(((m_pc + 4) & ~3u) + imm8 * 4, 4);
            if (m_err == ok) m_r[r8] = v;
            return;
        }
        case 0x0A:
        case 0x0B:
        {
            const uint32_t a = m_r[s] + m_r[n];
            uint32_t v = 0;
            switch ((op >> 9) & 7)
            {
                case 0: store(a, 4, m_r[d]); return;
                case 1: store(a, 2, m_r[d]); return;
                case 2: store(a, 1, m_r[d]); return;
                case 3: v = uint32_t(int32_t(int8_t(load(a, 1)))); break;
                case 4: v = load(a, 4); break;
                case 5: v = load(a, 2); break;
                case 6: v = load(a, 1); break;
                default: v = uint32_t(int32_t(int16_t(load(a, 2)))); break;
            }
            if (m_err == ok) m_r[d] = v;
            return;
        }
        case 0x0C: store(m_r[s] + imm5 * 4, 4, m_r[d]); return;
        case 0x0D: { const uint32_t v = load(m_r[s] + imm5 * 4, 4); if (m_err == ok) m_r[d] = v; return; }
        case 0x0E: store(m_r[s] + imm5, 1, m_r[d]); return;
        case 0x0F: { const uint32_t v = load(m_r[s] + imm5, 1); if (m_err == ok) m_r[d] = v; return; }
        case 0x10: store(m_r[s] + imm5 * 2, 2, m_r[d]); return;
        case 0x11: { const uint32_t v = load(m_r[s] + imm5 * 2, 2); if (m_err == ok) m_r[d] = v; return; }
        case 0x12: store(m_r[13] + imm8 * 4, 4, m_r[r8]); return;
        case 0x13: { const uint32_t v = load(m_r[13] + imm8 * 4, 4); if (m_err == ok) m_r[r8] = v; return; }
        case 0x14: m_r[r8] = ((m_pc + 4) & ~3u) + imm8 * 4; return;
        case 0x15: m_r[r8] = m_r[13] + imm8 * 4; return;
        case 0x16:
        case 0x17:
        {
            if ((op & 0xFF00u) == 0xB000u)
            {
                const uint32_t by = (op & 0x7F) * 4;
                m_r[13] = (op & 0x80u) != 0 ? m_r[13] - by : m_r[13] + by;
                return;
            }
            const uint32_t list = (op & 0xFF) | ((op & 0x0100u) != 0 ? ((op & 0x0800u) != 0 ? 0x8000u : 0x4000u) : 0u);
            if ((op & 0x0600u) != 0x0400u || list == 0) { fail(badInstruction); return; }
            const uint32_t bytes = uint32_t(count(list)) * 4;
            if ((op & 0x0800u) == 0)                                  // PUSH
            {
                uint32_t a = m_r[13] - bytes;
                for (int i = 0; i < 15; ++i) if (bit(list, i)) { store(a, 4, m_r[i]); a += 4; if (m_err != ok) return; }
                m_r[13] -= bytes;
                return;
            }
            uint32_t a = m_r[13], got[16];
            for (int i = 0; i < 16; ++i) if (bit(list, i)) { got[i] = load(a, 4); a += 4; if (m_err != ok) return; }
            for (int i = 0; i < 8; ++i) if (bit(list, i)) m_r[i] = got[i];
            m_r[13] += bytes;
            if ((list & 0x8000u) != 0) jumpExchange(got[15]);         // choice: as on later ARMs
            return;
        }
        case 0x18:
        {
            uint32_t a = m_r[r8];
            if (imm8 == 0) { fail(badInstruction); return; }
            for (int i = 0; i < 8; ++i) if (bit(imm8, i)) { store(a, 4, m_r[i]); a += 4; if (m_err != ok) return; }
            m_r[r8] = a;
            return;
        }
        case 0x19:
        {
            uint32_t a = m_r[r8], got[8];
            if (imm8 == 0) { fail(badInstruction); return; }
            for (int i = 0; i < 8; ++i) if (bit(imm8, i)) { got[i] = load(a, 4); a += 4; if (m_err != ok) return; }
            m_r[r8] = a;                                              // a loaded base wins
            for (int i = 0; i < 8; ++i) if (bit(imm8, i)) m_r[i] = got[i];
            return;
        }
        case 0x1A:
        case 0x1B:
        {
            const uint32_t cond = (op >> 8) & 15;
            if (cond >= 14) { fail(cond == 15 ? softwareInterrupt : badInstruction); return; }
            if (passes(cond)) m_next = m_pc + 4 + uint32_t(int32_t(int8_t(imm8)) * 2);
            return;
        }
        case 0x1C: m_next = m_pc + 4 + uint32_t(int32_t(op << 21) >> 20); return;
        case 0x1E:                                                    // BL: both halves as one instruction
        {
            const uint32_t second = load(m_pc + 2, 2);
            if (m_err != ok) return;
            if ((second >> 11) != 0x1F) { fail(badInstruction); return; }
            m_r[14] = (m_pc + 4) | 1u;
            m_next = (m_pc + 4 + uint32_t(int32_t(op << 21) >> 9) + ((second & 0x7FF) << 1)) & ~1u;
            return;
        }
        default: fail(badInstruction); return;                        // 0x1D, and a second half on its own
    }
}

// ---------------------------------------------------------------- blocks
bool ArmCore::endsBlock(uint32_t op, bool t)
{
    if (t)
    {
        const uint32_t top = op >> 11;
        if (top >= 0x1A && top != 0x1F) return true;                 // branches, BL, SWI, undefined
        if ((op & 0xFF00u) == 0x4700u) return true;                  // BX
        if ((op & 0xFD87u) == 0x4487u) return true;                  // ADD, MOV to the PC
        return (op & 0xFF00u) == 0xBD00u;                            // POP with the PC
    }
    const uint32_t rd = (op >> 12) & 15;
    switch ((op >> 25) & 7)
    {
        case 0:
            if ((op & 0x90u) == 0x90u) return false;
            if ((op & 0x0FFFFFF0u) == 0x012FFF10u) return true;      // BX
            // fall through
        case 1:
            if ((op & 0x01900000u) == 0x01000000u)                   // MRS, MSR
                return (op & 0x00600000u) == 0x00200000u;            // MSR to the CPSR
            return (op & 0x01800000u) != 0x01000000u && rd == 15;
        case 2:
        case 3: return (op & 0x00100000u) != 0 && rd == 15;
        case 4: return (op & 0x00108000u) == 0x00108000u;
        default: return true;
    }
}

uint32_t ArmCore::blockLength(Region* r, uint32_t a)
{
    const uint32_t off = a - r->base, step = m_t ? 2u : 4u;
    const bool keep = (r->prot & protWrite) == 0;
    uint16_t* const known = r->lengths[m_t].get();
    if (keep && known[off >> 1] != 0) return known[off >> 1];
    uint32_t at = off;
    const uint32_t end = (off | 1023u) + 1;
    while (at < end && at + step <= r->size)
    {
        const uint32_t op = peek(r->mem.get() + at, step);
        at += m_t && (op >> 11) == 0x1E ? 4 : step;
        if (endsBlock(op, m_t)) break;
    }
    if (keep) { known[off >> 1] = uint16_t(at - off); r->measured = true; }
    return at - off;
}

// ---------------------------------------------------------------- the loop
ArmCore::Err ArmCore::run(uint64_t count)
{
    m_err = ok;
    m_stop = false;
    uint64_t done = 0;
    uint32_t blockEnd = m_pc;                                         // where the next block begins
    bool fresh = true;
    while (done < count && !m_stop)
    {
        Region* r = find(m_pc);
        if (r == nullptr || !r->mem || (r->prot & protExec) == 0) { fail(fetchUnmapped); break; }
        const uint8_t* mem = r->mem.get();
        const uint8_t* hooked = r->hooked.get();
        const uint32_t base = r->base, size = r->size;
        while (done < count && !m_stop)                               // as long as it stays in this region
        {
            const uint32_t off = m_pc - base, step = m_t ? 2u : 4u;
            if (off >= size || size - off < step) break;
            if (m_block != nullptr && (fresh || m_pc == blockEnd))
            {
                const uint32_t n = blockLength(r, m_pc);
                blockEnd = m_pc + n;
                fresh = false;
                m_block(m_blockUser, m_pc, n);
            }
            if (hooked != nullptr && hooked[off >> 1] != 0) callCode(m_pc);
            uint32_t follow = m_pc + step;
            m_next = follow;
            if (m_t)
            {
                uint16_t op;
                std::memcpy(&op, mem + off, 2);
                if ((op >> 11) == 0x1E) follow += 2;
                thumbOp(op);
            }
            else
            {
                uint32_t op;
                std::memcpy(&op, mem + off, 4);
                arm(op);
            }
            if (m_err != ok) break;
            ++done;
            if (m_next != follow) fresh = true;
            m_pc = m_next;
        }
        if (m_err != ok) break;
    }
    if (m_err == ok && m_block != nullptr && (fresh || m_pc == blockEnd))
        if (Region* r = find(m_pc)) m_block(m_blockUser, m_pc, blockLength(r, m_pc));
    m_executed = done;
    return m_err;
}
