// See unicorn/unicorn.h.
#include "unicorn/unicorn.h"

namespace
{
// A callback with the engine's handle in front: kept for the life of the engine.
struct Call { uc_engine* uc; void* fn; void* user; void* fn2; void* user2; };
struct Engine : uc_engine { std::vector<std::unique_ptr<Call>> calls; };

Call* keep(uc_engine* uc, void* fn, void* user, void* fn2 = nullptr, void* user2 = nullptr)
{
    auto& c = static_cast<Engine*>(uc)->calls;
    c.push_back(std::make_unique<Call>(Call { uc, fn, user, fn2, user2 }));
    return c.back().get();
}
uc_err as(bool good) { return good ? UC_ERR_OK : UC_ERR_ARG; }
using CodeCb = void (*)(uc_engine*, uint64_t, unsigned, void*);
using MemCb = void (*)(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
using ProtCb = bool (*)(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
}

uc_err uc_open(int arch, int mode, uc_engine** uc)
{
    if (arch != UC_ARCH_ARM || mode != UC_MODE_ARM) return UC_ERR_ARG;
    *uc = new Engine;
    return UC_ERR_OK;
}

uc_err uc_close(uc_engine* uc) { delete static_cast<Engine*>(uc); return UC_ERR_OK; }
uc_err uc_mem_map(uc_engine* uc, uint64_t a, uint64_t n, uint32_t prot) { return as(uc->cpu.map(uint32_t(a), uint32_t(n), int(prot))); }
uc_err uc_mem_protect(uc_engine* uc, uint64_t a, uint64_t n, uint32_t prot) { return as(uc->cpu.protect(uint32_t(a), uint32_t(n), int(prot))); }
uc_err uc_mem_read(uc_engine* uc, uint64_t a, void* b, uint64_t n) { return as(uc->cpu.read(uint32_t(a), b, uint32_t(n))); }
uc_err uc_mem_write(uc_engine* uc, uint64_t a, const void* b, uint64_t n) { return as(uc->cpu.write(uint32_t(a), b, uint32_t(n))); }

uc_err uc_mmio_map(uc_engine* uc, uint64_t a, uint64_t n, uc_cb_mmio_read_t rd, void* rdUser, uc_cb_mmio_write_t wr, void* wrUser)
{
    Call* c = keep(uc, reinterpret_cast<void*>(rd), rdUser, reinterpret_cast<void*>(wr), wrUser);
    return as(uc->cpu.mapIo(uint32_t(a), uint32_t(n),
        [](void* p, uint32_t off, unsigned size) { auto* k = static_cast<Call*>(p); return uint32_t(reinterpret_cast<uc_cb_mmio_read_t>(k->fn)(k->uc, off, size, k->user)); }, c,
        [](void* p, uint32_t off, unsigned size, uint32_t v) { auto* k = static_cast<Call*>(p); reinterpret_cast<uc_cb_mmio_write_t>(k->fn2)(k->uc, off, size, v, k->user2); }, c));
}

uc_err uc_reg_read(uc_engine* uc, int id, void* value)
{
    uint32_t v;
    if (id >= 0 && id <= 15) v = uc->cpu.reg(id);
    else if (id == UC_ARM_REG_CPSR) v = uc->cpu.cpsr();
    else if (id == UC_ARM_REG_SPSR) v = uc->cpu.spsr();
    else return UC_ERR_ARG;
    std::memcpy(value, &v, 4);
    return UC_ERR_OK;
}

uc_err uc_reg_write(uc_engine* uc, int id, const void* value)
{
    uint32_t v;
    std::memcpy(&v, value, 4);
    if (id >= 0 && id <= 15) uc->cpu.setReg(id, v);
    else if (id == UC_ARM_REG_CPSR) uc->cpu.setCpsr(v);
    else if (id == UC_ARM_REG_SPSR) uc->cpu.setSpsr(v);
    else return UC_ERR_ARG;
    return UC_ERR_OK;
}

uc_err uc_hook_add(uc_engine* uc, uc_hook* hook, int type, void* cb, void* user, uint64_t begin, uint64_t end)
{
    static const auto mem = [](void* p, uc_mem_type t, uint32_t a, unsigned size, uint32_t v)
    { auto* k = static_cast<Call*>(p); reinterpret_cast<MemCb>(k->fn)(k->uc, t, a, int(size), int64_t(v), k->user); };
    Call* c = keep(uc, cb, user);
    if (hook != nullptr) *hook = 1;
    switch (type)
    {
        case UC_HOOK_CODE:
            if (begin != end) return UC_ERR_ARG;
            return as(uc->cpu.onCode(uint32_t(begin), [](void* p, uint32_t a) { auto* k = static_cast<Call*>(p); reinterpret_cast<CodeCb>(k->fn)(k->uc, a, 0, k->user); }, c));
        case UC_HOOK_BLOCK:
            uc->cpu.onBlock([](void* p, uint32_t a, uint32_t n) { auto* k = static_cast<Call*>(p); reinterpret_cast<CodeCb>(k->fn)(k->uc, a, n, k->user); }, c);
            return UC_ERR_OK;
        case UC_HOOK_MEM_READ:
            uc->cpu.onRead(uint32_t(begin), uint32_t(end), [](void* p, uint32_t a, unsigned n, uint32_t v) { mem(p, UC_MEM_READ, a, n, v); }, c);
            return UC_ERR_OK;
        case UC_HOOK_MEM_WRITE:
            uc->cpu.onWrite(uint32_t(begin), uint32_t(end), [](void* p, uint32_t a, unsigned n, uint32_t v) { mem(p, UC_MEM_WRITE, a, n, v); }, c);
            return UC_ERR_OK;
        case UC_HOOK_MEM_WRITE_PROT:
            uc->cpu.onProtected([](void* p, uint32_t a, unsigned n, uint32_t v) { auto* k = static_cast<Call*>(p); return reinterpret_cast<ProtCb>(k->fn)(k->uc, UC_MEM_WRITE_PROT, a, int(n), int64_t(v), k->user); }, c);
            return UC_ERR_OK;
        default: return UC_ERR_ARG;
    }
}

uc_err uc_emu_start(uc_engine* uc, uint64_t begin, uint64_t, uint64_t, size_t count)
{
    uc->cpu.setThumb((begin & 1) != 0);
    uc->cpu.setReg(15, uint32_t(begin));
    return uc_err(uc->cpu.run(count));
}
