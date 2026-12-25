// The few calls the co-simulator makes on its ARM emulator, on top of La BEAN's own ArmCore. The names are
// the ones the co-simulator already uses, so its source is the same with either; everything behind them is ours.
#pragma once
#include "../armcore.h"

struct uc_engine { ArmCore cpu; };
using uc_hook = size_t;
enum uc_err { UC_ERR_OK = 0, UC_ERR_ARG = 100 };
enum { UC_ARCH_ARM = 1, UC_MODE_ARM = 0 };
enum { UC_PROT_NONE = 0, UC_PROT_READ = 1, UC_PROT_WRITE = 2, UC_PROT_EXEC = 4, UC_PROT_ALL = 7 };
enum uc_mem_type { UC_MEM_READ = 1, UC_MEM_WRITE, UC_MEM_WRITE_PROT };
enum { UC_HOOK_CODE = 1, UC_HOOK_BLOCK, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_HOOK_MEM_WRITE_PROT };
enum { UC_ARM_REG_R0 = 0, UC_ARM_REG_SP = 13, UC_ARM_REG_LR = 14, UC_ARM_REG_PC = 15, UC_ARM_REG_CPSR = 16, UC_ARM_REG_SPSR = 17 };
using uc_cb_mmio_read_t = uint64_t (*)(uc_engine*, uint64_t, unsigned, void*);
using uc_cb_mmio_write_t = void (*)(uc_engine*, uint64_t, unsigned, uint64_t, void*);

uc_err uc_open(int arch, int mode, uc_engine** uc);
uc_err uc_close(uc_engine* uc);
uc_err uc_mem_map(uc_engine* uc, uint64_t address, uint64_t size, uint32_t prot);
uc_err uc_mem_protect(uc_engine* uc, uint64_t address, uint64_t size, uint32_t prot);
uc_err uc_mmio_map(uc_engine* uc, uint64_t address, uint64_t size, uc_cb_mmio_read_t rd, void* rdUser, uc_cb_mmio_write_t wr, void* wrUser);
uc_err uc_mem_read(uc_engine* uc, uint64_t address, void* bytes, uint64_t size);
uc_err uc_mem_write(uc_engine* uc, uint64_t address, const void* bytes, uint64_t size);
uc_err uc_reg_read(uc_engine* uc, int id, void* value);
uc_err uc_reg_write(uc_engine* uc, int id, const void* value);
uc_err uc_hook_add(uc_engine* uc, uc_hook* hook, int type, void* callback, void* user, uint64_t begin, uint64_t end);
uc_err uc_emu_start(uc_engine* uc, uint64_t begin, uint64_t until, uint64_t timeout, size_t count);
