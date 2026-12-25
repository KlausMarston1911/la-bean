// DSP 56300 family 24-bit DSP emulator

#include "dsp.h"

#include <iomanip>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>

#include "registers.h"
#include "types.h"
#include "memory.h"
#include "disasm.h"
#include "aar.h"
#include "debuggerinterface.h"
#include "dspconfig.h"
#include "interrupts.h"
#include "opcodecycles.h"

#include "dsp_decode.inl"

#include "dsp_ops.inl"
#include "dsp_ops_alu.inl"
#include "dsp_ops_bra.inl"
#include "dsp_ops_jmp.inl"
#include "dsp_ops_move.inl"

#include "dsp_jumptable.inl"

#include "jit.h"

#if 0
#	define LOGSC(F)	logSC(F)
#else
#	define LOGSC(F)	{}
#endif

//

namespace dsp56k
{
	constexpr bool g_traceSupported = false;

	// ---- PODSCHENE HARNESS TRACE HOOK (patch: periph-trace.diff) ----------------
	bool								g_periphTraceEnabled = false;
	std::map<TWord, PeriphTraceStat>	g_periphTraceStats;
	PeriphTraceEntry					g_periphTraceRing[256] = {};
	uint32_t							g_periphTraceRingPos = 0;
	void								(*g_hostService)() = nullptr;
	bool								g_memTraceEnabled = false;
	std::vector<MemTraceEntry>			g_memTrace;

	static void tracePeriphAccess(const TWord _addr, const TWord _value, const EMemArea _area, const bool _write, const TWord _pc, const uint64_t _ictr)
	{
		auto& s = g_periphTraceStats[_addr];
		if (!s.reads && !s.writes)
			s.firstIctr = _ictr;
		s.lastIctr = _ictr;
		if (_write)
		{
			if (!s.writes)
				s.firstWrite = _value;
			s.writes++;
			s.lastWrite = _value;
		}
		else
		{
			s.reads++;
			s.lastRead = _value;
		}

		auto& e = g_periphTraceRing[g_periphTraceRingPos++ & 255];
		e.ictr = _ictr;
		e.pc = _pc;
		e.addr = _addr;
		e.value = _value;
		e.area = static_cast<uint8_t>(_area);
		e.write = _write ? 1 : 0;
	}
	// ---------------------------------------------------------------------------

	// PODSCHEME: see g_paceLongInterrupts in dsp.h
	bool g_paceLongInterrupts = false;

	// PODSCHEME (Option C4 step 2): see g_interruptPriorities in dsp.h
	bool g_interruptPriorities = false;

	/*	PODSCHEME (Option C5 step 3): stress statistics, additive and cheap. The nesting depth is
		the number of long-interrupt frames on the stack (one per `jsr` in a vector, one per
		`rti`); the SHI handler's duration is the DSP cycles between the entry of the SHI receive
		interrupt and the `rti` that ends it, which on the POD is the frame whose SR mask is 1
		(the SHI is IPL 0, so its long entry leaves mask 1; anything that runs inside it is at a
		higher level and restores mask 1 when it returns).
	*/
	uint64_t	g_interruptEntryCount[256] = {};

	// PODSCHEME (Option C20): see the declaration; JitBlockChain::emit() accumulates here
	uint64_t	g_jitCompileUs = 0;
	uint64_t	g_jitCompileCount = 0;

	uint32_t	g_interruptNesting = 0;
	uint32_t	g_interruptNestingMax = 0;
	uint64_t	g_shiHandlerCyclesMax = 0;
	uint64_t	g_shiEntryCycles = 0;
	uint64_t	g_shiHandlerCount = 0;

	void dspRtiStats(DSP* _dsp, const TWord) noexcept
	{
		if(!g_interruptPriorities || !g_interruptNesting)
			return;

		if(_dsp->interruptMask() == 1 && g_shiEntryCycles)
		{
			const auto duration = _dsp->getCycles() - g_shiEntryCycles;
			if(duration > g_shiHandlerCyclesMax)
				g_shiHandlerCyclesMax = duration;
			++g_shiHandlerCount;
			g_shiEntryCycles = 0;
		}
		--g_interruptNesting;
	}

	Jumptable g_jumptable;

	/*	PODSCHEME (Option C23): the saturation census. POD_LIMIT_CENSUS=<path> counts, per PC and
		per kind, the places where the core can clamp or rescale a transfer, so an "extra
		saturation" in the emulator shows up as a hot PC:
			kMoveLimit - limit_transfer() clamped a data move (CCR_L set)
			kSmSat     - limit_arithmeticSaturation() clamped (SM mode; not reached by this program)
			kScale     - getA/getB applied the S1:S0 scaling (a shift, recorded for the context)
			kRound     - alu_rnd() executed (rnd/macr/mpyr, the RM mode is recorded too)
			kExec      - the instruction ran (the denominator for "how often does it clamp")
		Plus the S1:S0 state at each clamp and the SR's SM/SA at each clamp. Interpreter only: the
		JIT has its own inlined copies of these paths. Written at process exit; off by default.
	*/
	namespace
	{
		struct Census
		{
			static constexpr int kPcs = 0x800;			// the engine program is P:0..0x4F6
			uint64_t	cnt[kCensusKinds][kPcs] = {};
			uint64_t	s1s0[4][kPcs] = {};				// scaling mode at a move-limit clamp
			uint64_t	smSa[4] = {};					// SM/SA at a move-limit clamp
			uint64_t	roundRm[2] = {};
			/*	Option C24: the per-frame clamp histogram. The session's question is *when*
				P:0245 clamps (which staircase step), not how often overall, so the clamps there
				are bucketed by engine frame. The frame counter counts executions of P:009A, the
				ESAI receive handler that starts the program's frame; a bucket is 64 frames
				(2.05 ms) and there are 8192 of them (16.8 s).
			*/
			static constexpr int kHistBuckets = 8192;
			static constexpr int kHistShift = 6;
			uint64_t	frameNo = 0;
			uint64_t	histP245[kHistBuckets] = {};
			bool		on = false;
			std::string	path;

			Census()
			{
				const char* v = std::getenv("POD_LIMIT_CENSUS");
				if (v && *v)
				{
					on = true;
					path = v;
					std::fprintf(stderr, "[census] POD_LIMIT_CENSUS=%s: per-PC saturation census "
					                     "on (interpreter only)\n", v);
				}
			}
			~Census() { dump(); }
			void dump();
		};

		Census& census()
		{
			static Census c;
			return c;
		}

		void Census::dump()
		{
			if (!on) return;
			std::FILE* f = std::fopen(path.c_str(), "wb");
			if (!f) return;
			std::fprintf(f, "# Option C23 saturation census, per PC (interpreter only)\n");
			std::fprintf(f, "# kinds: exec moveLimit smSat scale round s1s0-at-limit-quadrants\n");
			std::fprintf(f, "# pc exec moveLimit smSat scale round s1s0_00 s1s0_01 s1s0_10 s1s0_11\n");
			uint64_t tot[kCensusKinds] = {};
			for (int k = 0; k < kCensusKinds; ++k)
				for (int pc = 0; pc < kPcs; ++pc) tot[k] += cnt[k][pc];
			for (int pc = 0; pc < kPcs; ++pc)
			{
				if (!cnt[kCensusExec][pc] && !cnt[kCensusMoveLimit][pc] && !cnt[kCensusScale][pc] &&
				    !cnt[kCensusRound][pc] && !cnt[kCensusSmSat][pc])
					continue;
				std::fprintf(f, "%06X %llu %llu %llu %llu %llu %llu %llu %llu %llu\n", pc,
				             (unsigned long long)cnt[kCensusExec][pc],
				             (unsigned long long)cnt[kCensusMoveLimit][pc],
				             (unsigned long long)cnt[kCensusSmSat][pc],
				             (unsigned long long)cnt[kCensusScale][pc],
				             (unsigned long long)cnt[kCensusRound][pc],
				             (unsigned long long)s1s0[0][pc], (unsigned long long)s1s0[1][pc],
				             (unsigned long long)s1s0[2][pc], (unsigned long long)s1s0[3][pc]);
			}
			std::fprintf(f, "# totals: exec %llu moveLimit %llu smSat %llu scale %llu round %llu\n",
			             (unsigned long long)tot[kCensusExec],
			             (unsigned long long)tot[kCensusMoveLimit],
			             (unsigned long long)tot[kCensusSmSat],
			             (unsigned long long)tot[kCensusScale],
			             (unsigned long long)tot[kCensusRound]);
			std::fprintf(f, "# at moveLimit: SM/SA = 00 %llu, 01 %llu, 10 %llu, 11 %llu | round RM 0 %llu 1 %llu\n",
			             (unsigned long long)smSa[0], (unsigned long long)smSa[1],
			             (unsigned long long)smSa[2], (unsigned long long)smSa[3],
			             (unsigned long long)roundRm[0], (unsigned long long)roundRm[1]);
			// Option C24: when P:0245 clamped, 64 frames per bucket (the staircase timeline)
			std::fprintf(f, "# clamp histogram at P:0245, per 64-frame bucket (bucket 0 = DSP start),"
			                " frames: clamps\n");
			bool any = false;
			for (int b = 0; b < kHistBuckets; ++b)
			{
				if (!histP245[b]) continue;
				if (!any) { any = true; std::fprintf(f, "# hist\n"); }
				std::fprintf(f, "%d %llu\n", b * (1 << kHistShift), (unsigned long long)histP245[b]);
			}
			std::fclose(f);
			std::fprintf(stderr, "[census] wrote %s: %llu exec, %llu moveLimit, %llu smSat, "
			                     "%llu scale, %llu round\n", path.c_str(),
			             (unsigned long long)tot[kCensusExec],
			             (unsigned long long)tot[kCensusMoveLimit],
			             (unsigned long long)tot[kCensusSmSat],
			             (unsigned long long)tot[kCensusScale],
			             (unsigned long long)tot[kCensusRound]);
		}

	}

	bool censusEnabled()
	{
		return census().on;
	}

	/*	Option C23 Step 2: POD_LIMIT_OFF_PC=0x10d,0x10e,... - the limiter is bypassed at those PCs
		(limit_transfer transfers bits 47..24 instead of saturating). Diagnostic only: it is the
		on/off demonstration for the census, not a claim about the chip. Off by default. */
	bool limitOffAt( const TWord _pc )
	{
		static const auto table = []()
		{
			std::array<bool, 0x800> t{};
			const char* v = std::getenv( "POD_LIMIT_OFF_PC" );
			if( v && *v )
			{
				std::fprintf( stderr, "[census] POD_LIMIT_OFF_PC=%s: the limiter is bypassed there\n", v );
				std::string s( v );
				size_t p = 0;
				while( p < s.size() )
				{
					const size_t q = s.find( ',', p );
					const std::string item = s.substr( p, q == std::string::npos ? std::string::npos : q - p );
					const unsigned long a = std::strtoul( item.c_str(), nullptr, 16 );
					if( a < t.size() ) t[a] = true;
					if( q == std::string::npos ) break;
					p = q + 1;
				}
			}
			return t;
		}();
		return table[ _pc & 0x7ff ];
	}

	void censusRecord(const int _kind, const TWord _pc, const bool _s1, const bool _s0,
	                  const bool _sm, const bool _sa, const bool _rm)
	{
		{
			Census& c = census();
			if (!c.on) return;
			const int pc = static_cast<int>(_pc & (Census::kPcs - 1));
			++c.cnt[_kind][pc];
			if (_kind == kCensusExec)
			{
				// Option C24: P:009A is the program's frame start (the ESAI receive handler)
				if (pc == 0x009A) ++c.frameNo;
			}
			else if (_kind == kCensusMoveLimit)
			{
				++c.s1s0[(_s1 ? 2 : 0) | (_s0 ? 1 : 0)][pc];
				++c.smSa[(_sm ? 1 : 0) | (_sa ? 2 : 0)];
				if (pc == 0x0245 && (c.frameNo >> Census::kHistShift) < (uint64_t)Census::kHistBuckets)
					++c.histP245[c.frameNo >> Census::kHistShift];
			}
			else if (_kind == kCensusRound)
				++c.roundRm[_rm ? 1 : 0];
		}
	}

	/*	PODSCHEME (Option C24): the post-shaper gain probe. POD_K2_DB=<dB> with POD_K2_AT=gate|shaper
		scales one gain cell of the engine program by 10^(dB/20), in place, just before the
		instruction that consumes it:
			gate   - P:0244 "asl #3,b,b": B holds Y:1A3, the gain cell that feeds P:0245 (the
			         post-shaper "limiter" site C23 localised); scaling B scales that cell.
			shaper - P:01BF "move a,y:(r1)": the waveshaper's output, the positive control (the
			         hook must move the audio when it targets a cell that is on the signal path).
		Interpreter only (run with POD_INTERP_FROM): the JIT compiles the program and never calls
		execOp, so the hook cannot reach it. Off by default: c24ProbeOn() is one bool load.
	*/
	namespace
	{
		struct Probe24
		{
			bool		on = false;
			int			pc = -1;
			int			reg = 0;			// 1 = A, 2 = B
			double		gain = 1.0;
			const char*	which = "off";

			Probe24()
			{
				const char* db = std::getenv("POD_K2_DB");
				if (!db || !*db)
					return;
				const char* at = std::getenv("POD_K2_AT");
				const std::string t = at && *at ? at : "gate";
				gain = std::pow(10.0, std::atof(db) / 20.0);
				if (t == "gate")		{ pc = 0x0244; reg = 2; which = "Y:1A3 (gate cell)"; }
				else if (t == "shaper")	{ pc = 0x01BF; reg = 1; which = "shaper output"; }
				else
				{
					std::fprintf(stderr, "[c24] unknown POD_K2_AT=%s (gate|shaper)\n", t.c_str());
					return;
				}
				on = gain != 1.0;
				std::fprintf(stderr, "[c24] probe: scaling %s by %s dB (%.6f) at P:%06X, interpreter%s\n",
				             which, db, gain, pc, on ? "" : " [0 dB: inert]");
			}
		};

		Probe24& probe24()
		{
			static Probe24 p;
			return p;
		}
	}

	bool c24ProbeOn()
	{
		return probe24().on;
	}

	void c24ProbeApply(const TWord _pc, int64_t& _a, int64_t& _b)
	{
		const Probe24& p = probe24();
		if (static_cast<int>(_pc) != p.pc)
			return;
		int64_t& v = p.reg == 1 ? _a : _b;
		// the accumulator is left-aligned; a double round-off here is ~4 LSB of 2^55, i.e. 1e-9 of
		// full scale - far below the model's 24-bit audio, and the 0 dB case is skipped outright
		v = static_cast<int64_t>(std::llround(static_cast<double>(v) * p.gain));
	}

	/*	PODSCHEME (Option C19): the interrupt-delivery probe. Read the env once; every event site
		guards with intTraceActive(), which is a bool test plus a program-word compare while the
		tag is set.
	*/
	namespace
	{
		struct IntTraceState
		{
			bool	on		= false;
			TWord	vec		= 0x44;
			TWord	tag		= 0;
			long	maxLines= 6000;
			long	lines	= 0;
			IntTraceState()
			{
				const char* v = std::getenv("POD_INT_TRACE");
				if (v && *v)
				{
					on = true;
					vec = static_cast<TWord>(std::strtoul(v, nullptr, 16));
				}
				if ((v = std::getenv("POD_INT_TRACE_TAG")) != nullptr)
					tag = static_cast<TWord>(std::strtoul(v, nullptr, 16));
				if ((v = std::getenv("POD_INT_TRACE_MAX")) != nullptr)
				{
					const long m = std::strtol(v, nullptr, 10);
					if (m > 0)
						maxLines = m;
				}
			}
		};
		IntTraceState g_intTrace;

		const char* intFuncName(const DSP& _dsp)
		{
			const auto f = _dsp.getInterruptFunc();
			if (f == &dspExecInterrupts)				return "interrupts";
			if (f == &dspExecNop)						return "nop";
			if (f == &dspExecDefaultPreventInterrupt)	return "defaultPrevent";
			if (f == _dsp.getExecPeripheralsFunc())		return "peripherals";
			return "other";
		}
	}

	bool intTraceIsVector(const TWord _vba)
	{
		return g_intTrace.on && _vba == g_intTrace.vec;
	}

	bool intTraceEnabled()
	{
		return g_intTrace.on;
	}

	void dspRtiTrace(DSP* _dsp, const TWord) noexcept
	{
		if(intTraceVecPending(*_dsp))
			intTraceLog(*_dsp, "rti-jit", Vba_SHI_Receive_FIFO_Not_Empty, 0, 0);
	}

	bool intTraceVecPending(const DSP& _dsp)
	{
		return intTraceActive(_dsp) && _dsp.hasPendingInterrupt(g_intTrace.vec);
	}

	bool intTraceActive(const DSP& _dsp)
	{
		if (!g_intTrace.on || g_intTrace.lines >= g_intTrace.maxLines)
			return false;
		if (g_intTrace.tag && _dsp.memory().get(MemArea_P, 1) != g_intTrace.tag)
			return false;
		return true;
	}

	void intTraceLog(DSP& _dsp, const char* _what, const TWord _vba, int _a, int _b)
	{
		// the wait lines repeat once per audio frame once the bug is there; keep a handful for
		// the record and leave the line budget to the events that change state
		static long waitLines = 0;
		if (_what[0] == 'w' && ++waitLines > 40)
			return;
		++g_intTrace.lines;
		std::fprintf(stderr, "[it] %llu pc=%06X sr=%06X mode=%d func=%-14s %s vba=%02X a=%d b=%d ring=%u def=%u\n",
			static_cast<unsigned long long>(_dsp.getCycles()),
			static_cast<unsigned>(_dsp.getPC().toWord()),
			static_cast<unsigned>(_dsp.getSR().toWord()),
			static_cast<int>(_dsp.getProcessingMode()),
			intFuncName(_dsp), _what, static_cast<unsigned>(_vba), _a, _b,
			static_cast<unsigned>(_dsp.pendingInterruptCount()),
			static_cast<unsigned>(_dsp.deferredInterruptCount()));
	}

	void dspExecDefaultPreventInterrupt(DSP* _dsp) noexcept
	{
		_dsp->execDefaultPreventInterrupt();
	}
	void dspExecNop(DSP*) noexcept
	{
	}
	void dspExecInterrupts(DSP* _dsp) noexcept
	{
		_dsp->execInterrupts();
	}
	template <typename Ta, typename Tb> void dspExecPeripherals(DSP* _dsp) noexcept
	{
		_dsp->execPeriph<Ta, Tb>();
	}

	template <typename Ta, typename Tb> DSP::TInterruptFunc findExecPeripheralsFuncT(IPeripherals* _pX, IPeripherals* _pY) noexcept
	{
		if(dynamic_cast<Ta*>(_pX) && dynamic_cast<Tb*>(_pY))
			return &dspExecPeripherals<Ta, Tb>;
		return nullptr;
	}

	DSP::TInterruptFunc findExecPeripheralsFunc(IPeripherals* _pX, IPeripherals* _pY) noexcept
	{
		if(const auto func = findExecPeripheralsFuncT<Peripherals56362, PeripheralsNop>(_pX, _pY))		return func;
		if(const auto func = findExecPeripheralsFuncT<Peripherals56362, Peripherals56367>(_pX, _pY))	return func;
		if(const auto func = findExecPeripheralsFuncT<Peripherals56303, PeripheralsNop>(_pX, _pY))		return func;
		if(const auto func = findExecPeripheralsFuncT<PeripheralsNop, PeripheralsNop>(_pX, _pY))		return func;
		assert(false && "Peripherals configuration is not supported");
		return nullptr;
	}

	// _____________________________________________________________________________
	// DSP
	//
	DSP::DSP(Memory& _memory, IPeripherals* _pX, IPeripherals* _pY)
		: mem(_memory)
		, perif({_pX, _pY})
		, pcCurrentInstruction(0xffffff)
		, m_execPeripheralsFunc(findExecPeripheralsFunc(_pX, _pY))
		, m_jit(*this)
		, m_interruptFunc(m_execPeripheralsFunc)
		, m_disasm(m_opcodes)
	{
		assert(_pX != _pY && "cannot use the same peripherals twice");

		mem.setDSP(this);

		m_disasm.addSymbols(mem);
		
		perif[0]->setDSP(this);
		perif[1]->setDSP(this);

		perif[0]->setSymbols(m_disasm);
		perif[1]->setSymbols(m_disasm);

		clearOpcodeCache();

		resetHW();
	}

	// _____________________________________________________________________________
	// resetHW
	//
	void DSP::resetHW()
	{
		// 100162AEd01.pdf - page 2-16

		// TODO: internal peripheral devices are reset
		perif[0]->reset();
		if(perif[1] != perif[0])
			perif[1]->reset();

		for (int i=0;i<8;i++) set_m(i, 0xFFFFFF);
		reg.r[0] = reg.r[1] = reg.r[2] = reg.r[3] = reg.r[4] = reg.r[5] = reg.r[6] = reg.r[7] = TReg24(int(0));
		reg.n[0] = reg.n[1] = reg.n[2] = reg.n[3] = reg.n[4] = reg.n[5] = reg.n[6] = reg.n[7] = TReg24(int(0));

		iprc(0);
		iprp(0);

		// TODO: The Bus Control Register (BCR), the Address Attribute Registers (AAR3ï¿½AAR0) and the DRAM Control Register (DCR) are set to their initial values as described in Chapter 9, External Memory Interface (Port A). The initial value causes a maximum number of wait states to be added to every external memory access.

		reg.sp = TReg24(int(0));
		reg.sc = TReg5(char(0));

		reg.sz.var = 0xbadbad; // The SZ register is not initialized during hardware reset, and must be set, using a MOVEC instruction, prior to enabling the stack extension.

		const CCRMask srClear	= static_cast<CCRMask>(SR_RM | SR_SM | SR_CE | SR_SA | SR_FV | SR_LF | SR_DM | SR_SC | SR_S0 | SR_S1 | 0xf);
		const CCRMask srSet		= static_cast<CCRMask>(SR_CP0 | SR_CP1 | SR_I0 | SR_I1);

		sr_clear( srClear );
		sr_set	( srSet );

		resetCCRCache();

		// The Instruction Cache Controller is initialized as described in Chapter 8,	Instruction Cache.
		cache.reset();
		sr_clear( SR_CE );

		// TODO: The PLL Control register is initialized as described in Chapter 6, PLL and Clock Generator.

		reg.vba = TReg24(int(0));

		// TODO: The DSP56300 core remains in the Reset state until RESET is deasserted. Upon leaving the Reset state, the Chip Operating mode bits of the OMR are loaded from the external mode select pins (MODA, MODB, MODC, MODD), and program execution begins at the program memory address as described in Chapter 11, Operating Modes and Memory Spaces.

		reg.pc = TReg24(int(0));
		reg.omr = TReg24(int(0));
		
		m_instructions = 0;
		m_cycles = 0;
		m_jit.resetHW();
	}

	// PODSCHEME (Option C4, step 2): the priority level of an interrupt source.
	//  - 3: the non-maskable core sources (vectors below IRQA) and the registered custom
	//       interrupt callbacks (vectors at or above Vba_End)
	//  - 0..2: from IPRP / IPRC, encoding of UM DSP56364 Table 4-2 (p. 4-6):
	//       00 = interrupt disabled, 01 = IPL 0, 10 = IPL 1, 11 = IPL 2
	//    IPRP (X:$FFFFFE, Fig. 4-2 p. 4-7): bits 1:0 = ESL (ESAI), bits 3:2 = SHL (SHI)
	//    IPRC (X:$FFFFFF, Fig. 4-3 p. 4-7): IRQA bits 1:0, IRQB 4:3, IRQC 7:6, IRQD 10:9
	//       (the third bit of each group is the interrupt mode, DMAn bits 12+2n .. 13+2n)
	//  - -1: disabled (field 00)
	//  A vector that no IPR field covers cannot occur on the DSP56364 (UM Table C-2 p. C-6
	//  lists everything from $24 to $2F and from $50 upwards as reserved), but the core also
	//  models the DAX, the timers and the HDI08 of other members of the family. Those keep
	//  the priority the old hard-coded rule gave them, IPL 2 - ASSUMPTION, see the report.
	int DSP::interruptPriority(const TWord _vba) const
	{
		if(_vba < Vba_IRQA || _vba >= Vba_End)
			return 3;

		const auto field = [](const TWord _reg, const int _shift)
		{
			const auto raw = (_reg >> _shift) & 3;
			return raw ? static_cast<int>(raw) - 1 : -1;
		};

		if(_vba <= Vba_DMAchannel5)
		{
			// the 24-bit IPRC is one 2-bit priority field per core source
			const TWord ipr = iprc();

			switch(_vba)
			{
			case Vba_IRQA:			return field(ipr, 0);
			case Vba_IRQB:			return field(ipr, 3);
			case Vba_IRQC:			return field(ipr, 6);
			case Vba_IRQD:			return field(ipr, 9);
			default:
				{
					const auto dma = (static_cast<int>(_vba) - static_cast<int>(Vba_DMAchannel0)) >> 1;
					return field(ipr, 12 + 2 * dma);
				}
			}
		}

		const TWord ipr = iprp();

		if(_vba >= Vba_ESAI_Receive_Data && _vba <= Vba_ESAI_Transmit_Last_Slot)
			return field(ipr, 0);		// ESL
		if(_vba >= Vba_SHI_Transmit_Data && _vba <= Vba_SHI_Bus_Error)
			return field(ipr, 2);		// SHL

		return 2;						// not on the DSP56364, see above
	}

	// PODSCHEME (Option C4, step 2): the order in which interrupts of the same level are
	// taken, UM DSP56364 Table C-3 "Interrupt Sources Priorities Within an IP" (p. C-7),
	// highest first. IRQC is not in that table (the DSP56364 has no IRQC pin) and is placed
	// after the documented sources; the sources the 56364 does not have keep the old
	// behaviour in that they are all tied with the lowest documented one.
	int DSP::interruptPriorityOrder(const TWord _vba) const
	{
		switch(_vba)
		{
		case Vba_IRQA:										return 0;
		case Vba_IRQB:										return 1;
		case Vba_IRQD:										return 2;
		case Vba_DMAchannel0:								return 3;
		case Vba_DMAchannel1:								return 4;
		case Vba_DMAchannel2:								return 5;
		case Vba_DMAchannel3:								return 6;
		case Vba_DMAchannel4:								return 7;
		case Vba_DMAchannel5:								return 8;
		case Vba_ESAI_Receive_Data_With_Exception_Status:	return 9;
		case Vba_ESAI_Receive_Even_Data:					return 10;
		case Vba_ESAI_Receive_Data:							return 11;
		case Vba_ESAI_Receive_Last_Slot:					return 12;
		case Vba_ESAI_Transmit_Data_with_Exception_Status:	return 13;
		case Vba_ESAI_Transmit_Last_Slot:					return 14;
		case Vba_ESAI_Transmit_Even_Data:					return 15;
		case Vba_ESAI_Transmit_Data:						return 16;
		case Vba_SHI_Bus_Error:								return 17;
		case Vba_SHI_Receive_Overrun_Error:					return 18;
		case Vba_SHI_Transmit_Underrun_Error:				return 19;
		case Vba_SHI_Receive_FIFO_Full:						return 20;
		case Vba_SHI_Transmit_Data:							return 21;
		case Vba_SHI_Receive_FIFO_Not_Empty:				return 22;
		default:
			// registered custom interrupts: after everything the manual documents, in
			// vector order among themselves
			return _vba >= Vba_End ? static_cast<int>(_vba) : 23;
		}
	}

	// PODSCHEME (Option C4, step 2): move everything a producer queued into the deferred
	// array the arbitration works on. Only the DSP thread calls this.
	void DSP::drainPendingInterrupts()
	{
		TWord vba;
		while(m_deferredCount.load(std::memory_order_relaxed) < MaxDeferredInterrupts
			&& !m_pendingInterrupts.empty() && m_pendingInterrupts.try_pop_front(vba))
		{
			m_deferredInterrupts[m_deferredCount.load(std::memory_order_relaxed)] = vba;
			m_deferredCount.fetch_add(1, std::memory_order_release);
			if (intTraceActive(*this) && intTraceIsVector(vba))
				intTraceLog(*this, "drain->deferred", vba, 0, 0);
		}
	}

	void DSP::dropDeferredInterrupt(const size_t _index)
	{
		const auto count = m_deferredCount.load(std::memory_order_relaxed);
		if(_index >= count)
			return;
		if (intTraceActive(*this) && intTraceIsVector(m_deferredInterrupts[_index]))
			intTraceLog(*this, "drop", m_deferredInterrupts[_index], 0, 0);
		m_deferredInterrupts[_index] = m_deferredInterrupts[count - 1];
		m_deferredCount.store(static_cast<uint32_t>(count - 1), std::memory_order_release);
	}

	// PODSCHEME (Option C4, step 2): the interrupt handler with the priority model switched
	// off - the core's behaviour before this round, kept verbatim so that g_interruptPriorities
	// = false (the default) changes nothing for anything else that uses the library. It looks
	// at the front of the queue only and uses the hard-coded levels of isInterruptMasked().
	void DSP::execInterruptsLegacy()
	{
		const auto interrupt = m_pendingInterrupts.front();

		if(interrupt >= Vba_End)
		{
			m_customInterrupts[interrupt - Vba_End]();

			{
				m_processingMode = Default;
				m_pendingInterrupts.pop_front();

				if (m_pendingInterrupts.empty())
					m_interruptFunc = m_execPeripheralsFunc;
				else
					m_interruptFunc = &dspExecInterrupts;
			}

			return;
		}

		const auto vba = interrupt;

		// PODSCHEME: the SHI receive request is level triggered. The command handler
		// polls HRNE for the remaining words of a transaction, so several host words
		// can leave more than one queued request behind. Drop a request whose FIFO has
		// already been drained instead of entering the handler with no word to read.
		if(vba == Vba_SHI_Receive_FIFO_Not_Empty)
		{
			if(auto* p = dynamic_cast<Peripherals56362*>(perif[0]))
			{
				if(!p->getSHI().hasRxData())
				{
					m_pendingInterrupts.pop_front();
					m_processingMode = Default;
					m_interruptFunc = m_pendingInterrupts.empty() ? m_execPeripheralsFunc : &dspExecInterrupts;
					return;
				}
			}
		}

		// A masked request stays pending until the mask allows it. The peripherals keep running meanwhile, as they do on
		// the chip: firmware that masks interrupts and then waits for a peripheral flag waited forever otherwise
		if(isInterruptMasked(vba))
		{
			m_execPeripheralsFunc(this);
			return;
		}

		// it is important that the processing mode is switched first before popping the vector to prevent a possible race condition in hasPendingInterrupt()
		{
			m_processingMode = FastInterrupt;
			m_pendingInterrupts.pop_front();
		}

		execInterrupt(vba);
	}

	void DSP::execInterrupts()
	{
		if(!g_interruptPriorities)
		{
			execInterruptsLegacy();
			return;
		}

		/*	PODSCHEME (Option C4, step 2): arbitration. The old code looked at the front of the
			queue only, so a request whose level the SR mask forbids blocked every request
			behind it - with a level-0 SHI request waiting, the level-2 ESAI request that
			raised an audio-frame overrun was never taken. Now every pending request is looked
			at: the highest unmasked level wins (UM Table 4-2: an interrupt is enabled by its
			IPR field and taken when its level is >= the mask I1:I0, so mask 00 masks nothing
			and mask 11 masks IPL 0..2), and among requests of the same level the order of
			UM Table C-3 decides. Requests that may not be taken stay pending.
		*/
		drainPendingInterrupts();

		size_t best = 0;
		int bestPrio = -1, bestOrder = 0;

		// PODSCHEME (Option C19): the probe logs a decision for the traced vector only when its masked
		// state changes or when it is about to be taken, so a request that stays pending for the rest
		// of the run does not flood the log.
		static int traceVecMasked = -1;

		for(size_t i = 0; i < m_deferredCount.load(std::memory_order_relaxed); )
		{
			const TWord vba = m_deferredInterrupts[i];

			// PODSCHEME: the SHI receive request is level triggered. The command handler
			// polls HRNE for the remaining words of a transaction, so several host words
			// can leave more than one queued request behind. Drop a request whose FIFO has
			// already been drained instead of entering the handler with no word to read.
			if(vba == Vba_SHI_Receive_FIFO_Not_Empty)
			{
				if(auto* p = dynamic_cast<Peripherals56362*>(perif[0]))
				{
					if(!p->getSHI().hasRxData())
					{
						dropDeferredInterrupt(i);
						continue;
					}
				}
			}

			if(!isInterruptMasked(vba))
			{
				const auto prio = interruptPriority(vba);
				const auto order = interruptPriorityOrder(vba);

				if(prio > bestPrio || (prio == bestPrio && order < bestOrder))
				{
					best = i;
					bestPrio = static_cast<int>(prio);
					bestOrder = order;
				}
				if(intTraceIsVector(vba) && traceVecMasked != 0)
				{
					traceVecMasked = 0;
					if(intTraceActive(*this))
						intTraceLog(*this, "scan-unmasked", vba, static_cast<int>(prio), static_cast<int>(order));
				}
			}
			else if(intTraceIsVector(vba) && traceVecMasked != 1)
			{
				traceVecMasked = 1;
				if(intTraceActive(*this))
					intTraceLog(*this, "scan-masked", vba, 1, 0);
			}
			++i;
		}

		if(bestPrio < 0)
		{
			// A masked request stays pending until the mask allows it. The peripherals keep running meanwhile, as
			// they do on the chip: firmware that masks interrupts and then waits for a peripheral flag waited
			// forever otherwise
			m_execPeripheralsFunc(this);
			return;
		}

		const auto vba = m_deferredInterrupts[best];

		if(vba >= Vba_End)
		{
			dropDeferredInterrupt(best);

			m_customInterrupts[vba - Vba_End]();

			m_processingMode = Default;
			m_interruptFunc = hasQueuedInterrupts() ? &dspExecInterrupts : m_execPeripheralsFunc;
			return;
		}

		// it is important that the processing mode is switched first before popping the vector to prevent a possible race condition in hasPendingInterrupt()
		m_processingMode = FastInterrupt;
		dropDeferredInterrupt(best);

		if(intTraceIsVector(vba) && intTraceActive(*this))
			intTraceLog(*this, "chosen", vba, static_cast<int>(interruptMask()), static_cast<int>(bestPrio));

		execInterrupt(vba);
	}

	void DSP::execInterrupt(const TWord vba)
	{
		pcCurrentInstruction = vba;
		m_processingMode = FastInterrupt;
		m_lastInterruptVector = vba;	// PODSCHEME diagnostic (cosim --roe trace)
		if(vba < 256)					// PODSCHEME (Option C6): ISR entries per vector
			++g_interruptEntryCount[vba];

		if(intTraceIsVector(vba) && intTraceActive(*this))
			intTraceLog(*this, "take", vba, static_cast<int>(interruptMask()), static_cast<int>(interruptPriority(vba)));

#if DSP56300_DEBUGGER
		if(m_debugger)
			m_debugger->onExec(vba);
#endif

		if(g_useJIT && !m_forceInterpreter)
		{
			LOGJITPC(vba);
			const auto pc = getPC();
			m_jit.getTrampoline().execOne(&reg, vba, m_jitEntries[vba]);
			if(m_processingMode != LongInterrupt)
			{
				m_processingMode = DefaultPreventInterrupt;
				m_interruptFunc = &dspExecDefaultPreventInterrupt;
				setPC(pc);
			}
			else
			{
				/*	PODSCHEME (Option C5, step 1): the generated code of the vector (JitOps::jsr)
					sets LongInterrupt and points m_interruptFunc at dspExecNop, so on this path the
					mask was never raised and nothing could preempt the handler or step the
					peripherals while it ran (the C3 overruns, and the reason --rt produced no
					audio: the ESAI clock is starved for the whole handler). Do the two things the
					interpreter path does, here at the block boundary that took the interrupt:
					m_i1_i0 = min(IPL+1, 3) and m_interruptFunc = dspExecInterrupts.
					The mask is only read by the C++ dispatch (isInterruptMasked), so no generated
					code has to change; a compiled DO loop leaves at its next iteration boundary
					while the interrupt function is dspExecInterrupts (JitBlock,
					doLoopExitOnPendingInterrupt), which is what lets a nested request in.
				*/
				if(g_interruptPriorities)
				{
					const auto prio = interruptPriority(vba);
					if(prio >= 0)
						setInterruptMask(std::min(prio + 1, 3));
					m_interruptFunc = &dspExecInterrupts;

					// PODSCHEME (Option C6): the interpreter branch below counts the frame here;
					// the JIT branch did not, so g_interruptNesting stayed 0 and dspRtiStats()
					// returned early - the C5 stress statistics (nesting depth, SHI handler
					// duration) were silently empty in --rt. Same bookkeeping, same condition.
					++g_interruptNesting;
					if(g_interruptNesting > g_interruptNestingMax)
						g_interruptNestingMax = g_interruptNesting;
					if(vba == Vba_SHI_Receive_FIFO_Not_Empty)
						g_shiEntryCycles = getCycles();
				}
				m_jit.checkModeChange();
			}
		}
		else
		{
			TWord op0, op1;
			memReadOpcode(vba, op0, op1);

			const auto oldSP = reg.sp.var;

			m_opWordB = op1;

			execOp(op0);

			const auto jumped = reg.sp.var - oldSP;

			// only exec the second op if the first one was a one-word op and we did not jump into a long interrupt
			if(m_currentOpLen == 1 && !jumped)
			{
				pcCurrentInstruction = vba+1;
				m_opWordB = 0;
				execOp(op1);

				// fast interrupt done
				m_processingMode = DefaultPreventInterrupt;
				m_interruptFunc = &dspExecDefaultPreventInterrupt;
			}
			else if(jumped)
			{
				// Long Interrupt

				// If one of the instructions in the fast routine is a JSR, then a long interrupt routine is formed.
				// The following actions occur during execution of the JSR instruction when it occurs in the interrupt
				// starting address or in the next address:

				// 1.The PC (containing the return address) and the SR are stacked.
				// 2.The Loop Flag is cleared.
				// 3.The Scaling mode bits (S[1ï¿½0]) in the Status Register (SR) are cleared.
				// 4.The Sixteen-bit Arithmetic (SA) mode bit is cleared.
				// 5.The IPL is raised to disallow further interrupts of the same or lower levels.

				// the interrupt control cycle clears the loop flags too, FV as well as LF
				sr_clear(static_cast<CCRMask>(SR_S1 | SR_S0 | SR_SA | SR_LF | SR_FV));

				if(g_interruptPriorities)
				{
					// PODSCHEME (Option C4, step 2): action 5 was missing. I1:I0 = min(IPL + 1, 3)
					// masks this interrupt and every lower level (DSP56300 Family Manual 2.3.2.5
					// and 2.3.2.8); `rti` restores the SR that the jsr stacked, so the mask of the
					// preempted code comes back. The stacking happened inside that jsr, before
					// this point, so the raised mask is not part of the stacked frame.
					const auto prio = interruptPriority(vba);
					if(prio >= 0)
						setInterruptMask(std::min(prio + 1, 3));
				}

				m_processingMode = LongInterrupt;
				// PODSCHEME (Option C5, step 3): stress statistics
				if(g_interruptPriorities)
				{
					++g_interruptNesting;
					if(g_interruptNesting > g_interruptNestingMax)
						g_interruptNestingMax = g_interruptNesting;
					if(vba == Vba_SHI_Receive_FIFO_Not_Empty)
						g_shiEntryCycles = getCycles();
				}
				// PODSCHEME (Option C4, step 2): a nop here meant that nothing could preempt a
				// long interrupt, so a level-2 ESAI request waited behind a level-0 SHI handler
				// that sits in a DO loop and the next audio frame overran. With the priority
				// model on, the interrupt function keeps looking at the pending requests; one
				// the raised mask forbids is not taken, and the peripherals are stepped from
				// there instead, so the audio clock keeps running inside a long handler.
				m_interruptFunc = g_interruptPriorities ? &dspExecInterrupts : &dspExecNop;
			}
			else
			{
				// Default Processing, no interrupt
				m_processingMode = DefaultPreventInterrupt;
				m_interruptFunc = &dspExecDefaultPreventInterrupt;
			}
		}
	}

	void DSP::execDefaultPreventInterrupt()
	{
		m_processingMode = Default;

		// the queue only: a full external ring is not a reason to enter the handler, the
		// peripherals move those over (see hasQueuedInterrupts)
		const bool queued = hasQueuedInterrupts();
		if(intTraceVecPending(*this))
			intTraceLog(*this, "execDefaultPrevent", static_cast<TWord>(g_intTrace.vec), queued ? 1 : 0,
				static_cast<int>(m_deferredCount.load(std::memory_order_relaxed)));
		if(queued)
			m_interruptFunc = &dspExecInterrupts;
		else
			m_interruptFunc = m_execPeripheralsFunc;
	}

	void DSP::terminate()
	{
		m_terminate.store(true, std::memory_order_relaxed);

		for(size_t i=0; i<perif.size(); ++i)
			perif[i]->terminate();
	}

	void DSP::setDebugger(DebuggerInterface* _debugger)
	{
		if(m_debugger == _debugger)
			return;

		if(m_debugger)
			m_debugger->onDetach();

		m_debugger = _debugger;

		if(m_debugger)
		{
			m_debugger->onAttach();

			if constexpr(g_useJIT)
				m_jit.onDebuggerAttached(*m_debugger);
		}
	}

	std::string DSP::getSSindent() const
	{
		std::stringstream ss;

		for(TWord i=0; i<ssIndex(); ++i)
			ss << "\t";

		return std::string(ss.str());
	}

	void DSP::execOp(const TWord op)
	{
		getASM(op, m_opWordB);

		m_currentOpLen = 1;

		const TWord currentOp = pcCurrentInstruction;
		const auto& opCache = m_opcodeCache[currentOp];

		// Option C24: the post-shaper gain probe (one cached bool while it is off)
		if(c24ProbeOn())
			c24ProbeApply(currentOp, reg.a.var, reg.b.var);

		exec_jump(opCache.op, op);

		if(pcCurrentInstruction == currentOp)
		{
			++m_instructions;

			// Option C23: the census denominator (one cached bool while the census is off)
			if(censusEnabled())
				censusRecord(kCensusExec, currentOp, false, false, false, false, false);

			// PODSCHEME: unconditional. In a JIT build the JIT accounts cycles per block and
			// never comes through here, so this is only the interpreted path and it needs its
			// cycles in a JIT build too (patches/core-patches.diff, interpreter parity).
			m_cycles += getOpcodeCycles(currentOp);

			if(g_traceSupported && pcCurrentInstruction == currentOp)
				traceOp();
		}
	}

	void DSP::exec_jump(const TInstructionFunc& _func, TWord _op)
	{
		(this->*_func)(_op);
	}

	bool DSP::exec_parallel(const TInstructionFunc& funcMove, const TInstructionFunc& funcAlu, const TWord _op)
	{
		// simulate latches registers for parallel instructions

		// ALU op can only write to either A or B
		// these are raw copies of the left-aligned values, comparing and restoring them needs no conversion
		const auto preAluA = reg.a;
		const auto preAluB = reg.b;

		exec_jump(funcAlu, _op);

		const auto postAluA = reg.a;
		const auto postAluB = reg.b;

		reg.a = preAluA;
		reg.b = preAluB;

		exec_jump(funcMove, _op);

		if (postAluA != preAluA)
			reg.a = postAluA;

		if (postAluB != preAluB)
			reg.b = postAluB;

		return true;
	}

	// _____________________________________________________________________________
	// logSC
	//
	void DSP::logSC( const char* _func ) const
	{
		if( strstr(_func, "DO" ) )
			return;

		const std::string indent = getSSindent();

		LOG( indent << " SC=" << std::hex << std::setw(6) << std::setfill('0') << (int)reg.sc.var << " pcOld=" << pcCurrentInstruction << " pcNew=" << reg.pc.var << " ictr=" << (m_instructions & 0xffffff) << " func=" << _func );
	}

	// _____________________________________________________________________________
	// resetSW
	//
	void DSP::resetSW()
	{
		/*
		Reset the interrupt priority register and all on-chip peripherals. This is a
		software reset, which is not equivalent to a hardware RESET since only on-chip peripherals
		and the interrupt structure are affected. The processor state is not affected, and execution
		continues with the next instruction. All interrupt sources are disabled except for the stack
		error, NMI, illegal instruction, Trap, Debug request, and hardware reset interrupts.
		*/

		perif[0]->reset();
		if(perif[1] != perif[0])
			perif[1]->reset();
	}

	void DSP::jsr(const TReg24& _val)
	{
		pushPCSR();
		setPC(_val);
	}

	void DSP::setCCRDirty(bool ab, const TReg56& _alu, uint32_t _dirtyBitsMask)
	{
//		if(ccrCache.dirty && ccrCache.ab != ab)
//			updateDirtyCCR();

		ccrCache.dirty |= _dirtyBitsMask;
		ccrCache.alu = _alu;
		ccrCache.ab = ab;
	}

	void DSP::updateDirtyCCR() const
	{
		if(!ccrCache.dirty)
			return;

		auto& dsp = const_cast<DSP&>(*this);

		const auto dirty = ccrCache.dirty;
		dsp.ccrCache.dirty = 0;

//		if(dirty & CCR_S)	dsp.sr_s_update();
		if(dirty & CCR_E)	dsp.sr_e_update(ccrCache.alu);
		if(dirty & CCR_U)	dsp.sr_u_update(ccrCache.alu);
		if(dirty & CCR_N)	dsp.sr_n_update(ccrCache.alu);
	}

	void DSP::sr_debug(char* _dst) const
	{
		_dst[8] = 0;
		_dst[7] = sr_test(CCR_C) ? 'C' : 'c';
		_dst[6] = sr_test(CCR_V) ? 'V' : 'v';
		_dst[5] = sr_test(CCR_Z) ? 'Z' : 'z';
		_dst[4] = sr_test(CCR_N) ? 'N' : 'n';
		_dst[3] = sr_test(CCR_U) ? 'U' : 'u';
		_dst[2] = sr_test(CCR_E) ? 'E' : 'e';
		_dst[1] = sr_test(CCR_L) ? 'L' : 'l';
		_dst[0] = sr_test(CCR_S) ? 'S' : 's';
	}

	// _____________________________________________________________________________
	// dumpCCCC
	//
	void DSP::dumpCCCC() const
	{
		LOG( "CCCC Carry Clear        " << decode_cccc(0x0) );
		LOG( "CCCC >=                 " << decode_cccc(0x1) );
		LOG( "CCCC !=                 " << decode_cccc(0x2) );
		LOG( "CCCC Plus               " << decode_cccc(0x3) );
		LOG( "CCCC Not normalized     " << decode_cccc(0x4) );
		LOG( "CCCC Extension clear    " << decode_cccc(0x5) );
		LOG( "CCCC Limit clear        " << decode_cccc(0x6) );
		LOG( "CCCC >                  " << decode_cccc(0x7) );
		LOG( "CCCC Carry Set (lower)  " << decode_cccc(0x8) );
		LOG( "CCCC <                  " << decode_cccc(0x9) );
		LOG( "CCCC ==                 " << decode_cccc(0xa) );
		LOG( "CCCC Minus              " << decode_cccc(0xb) );
		LOG( "CCCC Normalized         " << decode_cccc(0xc) );
		LOG( "CCCC Extension Set      " << decode_cccc(0xd) );
		LOG( "CCCC Limit Set          " << decode_cccc(0xe) );
		LOG( "CCCC <=                 " << decode_cccc(0xf) );
	}
	// _____________________________________________________________________________
	// exec_do
	//
	bool DSP::do_exec( TWord _loopcount, TWord _addr )
	{
	//	LOG( "DO BEGIN: " << (int)sc.var << ", loop flag = " << sr_test(SR_LF) );

		if( !_loopcount )
		{
			if( sr_test_noCache( SR_SC ) )
				_loopcount = 65536;
			else
			{
				setPC(_addr+1);
				return true;
			}
		}

		return do_start(&_loopcount, _addr);
	}

	bool DSP::do_execForever(const TWord _addr)
	{
		return do_start(nullptr, _addr);
	}

	/*	Open a loop and run it. Shared by DO and DO FOREVER, as in the JIT: FOREVER does not load the loop counter, and
		it raises SR_FV along with SR_LF so that its loop end never terminates on the counter - ENDDO or BRKcc leave it.
		SR_FV describes the loop being opened, so a counted DO nested in a DO FOREVER clears it; do_end restores the
		outer loop's flags from the stack.
	*/
	bool DSP::do_start(const TWord* _loopcount, const TWord _addr)
	{
		ssh(reg.la);
		ssl(reg.lc);

		reg.la.var = _addr;
		if(_loopcount)
			reg.lc.var = *_loopcount;

		pushPCSR();

		const auto stackCount = reg.sc.var;

		sr_toggle( SR_FV, _loopcount == nullptr );
		sr_set( SR_LF );

		// PODSCHEME: unconditional, the JIT never reaches these (see execOp, patches/core-patches.diff)
			m_cycles += getOpcodeCycles(pcCurrentInstruction);

		++m_instructions;

		traceOp();

		// __________________
		//

		/*	The loop ends where the chip decides it, at the fetch of the word at LA: when the instruction that ends at LA
			falls through, or when a call at LA returns there. A jump or call from the body that merely lands at LA+1
			does not count. It was taken for a loop end, the code at LA+1 never ran and the call's return address stayed
			on the stack. Found by helica1 (dsp56300 PR #15)
		*/
		bool fetchedLA = false;

		// note the terminate check: the interpreter executes a whole DO loop inside this function, it never returns
		// to DSPThread::threadFunc in between. Without it, a firmware loop that never ends deadlocks the join on shutdown.
		while(reg.sc.var >= stackCount && !m_terminate.load(std::memory_order_relaxed))
		{
			execInterpreter();

			if(pcCurrentInstruction + m_currentOpLen == reg.la.var + 1)
				fetchedLA = true;

			if(reg.pc.var != (reg.la.var+1) || !fetchedLA)
				continue;

			fetchedLA = false;

			if(!sr_test_noCache(SR_LF))
				break;

			if(!sr_test_noCache(SR_FV))
			{
				if( reg.lc.var <= 1 )
				{
					// restore PC to point to the next instruction after the last instruction of the loop
					setPC(reg.la.var+1);

					do_end();
					break;
				}

				--reg.lc.var;
			}

			setPC(hiword(reg.ss[ssIndex()]));
		}
		return true;
	}

	// _____________________________________________________________________________
	// exec_do_end
	//
	bool DSP::do_end()
	{
		// Restore the previous loop flags - BOTH of them. The manual's ENDDO operation line says
		// SSL(LF) only, but the hardware restores the DO FOREVER flag as well: measured on the
		// reference simulator, a stacked $018000 sets both and a stacked $000000 clears both, so it
		// copies the two bits rather than or-ing them in. The JIT's do_end() always did this.
		sr_toggle( SR_LF, (ssl().var & SR_LF) != 0 );
		sr_toggle( SR_FV, (ssl().var & SR_FV) != 0 );

		// decrement SP twice, restoring old loop settings
		decSP();

		reg.lc = ssl();
		reg.la = ssh();

	//	LOG( "DO END: loop flag = " << sr_test(SR_LF) << " sc=" << (int)sc.var << " lc:" << std::hex << lc.var << " la:" << std::hex << la.var );

		return true;
	}

	bool DSP::rep_exec(const TWord _loopCount)
	{
		const auto lcBackup = reg.lc;
		reg.lc.var = _loopCount;

		// PODSCHEME: unconditional, the JIT never reaches these (see execOp, patches/core-patches.diff)
			m_cycles += getOpcodeCycles(pcCurrentInstruction);

		++m_instructions;

		traceOp();

		pcCurrentInstruction = reg.pc.var;
		const auto repeatedOpPC = pcCurrentInstruction;
		const auto op = fetchPC();

		--reg.lc.var;
		execOp(op);

		// A two-word instruction moves PC past its extension word every time it runs, but it is fetched only
		// once. sim56300 continues behind the first pass, however often it repeats.
		const auto pcNext = reg.pc;

		const auto& opCache = m_opcodeCache[pcCurrentInstruction];

		const auto& func = opCache.op;

		while( reg.lc.var > 0 )
		{
			--reg.lc.var;
			(this->*func)(op);
			++m_instructions;
			// PODSCHEME: unconditional (see execOp, patches/core-patches.diff)
				m_cycles += getOpcodeCycles(repeatedOpPC);
//			traceOp();
		}

		reg.pc = pcNext;
		reg.lc = lcBackup;

		return true;
	}

	void DSP::traceOp()
	{
		if(!g_traceSupported || !m_trace)
			return;

		const auto op = memRead(MemArea_P, pcCurrentInstruction);

		traceOp(pcCurrentInstruction, op, m_opWordB, m_currentOpLen);
	}

	void DSP::traceOp(const TWord _pc, const TWord op, const TWord _opB, const TWord _opLen)
	{
		std::stringstream ss;
		ss << "p:$" << HEX(_pc) << ' ' << HEX(op);
		if(_opLen > 1)
			ss << ' ' << HEX(_opB);
		else
			ss << "       ";
		ss << " = ";
		if(m_trace & StackIndent)
			ss << getSSindent();

		std::string disasm;
		m_disasm.disassemble(disasm, op, _opB, reg.sr.var, reg.omr.var, _pc);
		
		ss << disasm;
		const std::string str(ss.str());
		LOGF(str);

		if(m_trace & Regs)
		{
			dumpRegisters();
			updatePreviousRegisterStates();
		}
	}

	void DSP::decSP()
	{
		LOGSC("return");

		assert(ssIndex() > 0);
		--reg.sp.var;
		--reg.sc.var;
	}

	void DSP::incSP()
	{
		assert(ssIndex() < reg.ss.size()-1);
		++reg.sp.var;
		++reg.sc.var;

	//	assert( reg.sc.var <= 9 );
	}

	// _____________________________________________________________________________
	// readReg
	//
	bool DSP::readReg( EReg _reg, TReg24& _res ) const
	{
		switch( _reg )
		{
		case Reg_N0:	_res = reg.n[0];	break;
		case Reg_N1:	_res = reg.n[1];	break;
		case Reg_N2:	_res = reg.n[2];	break;
		case Reg_N3:	_res = reg.n[3];	break;
		case Reg_N4:	_res = reg.n[4];	break;
		case Reg_N5:	_res = reg.n[5];	break;
		case Reg_N6:	_res = reg.n[6];	break;
		case Reg_N7:	_res = reg.n[7];	break;

		case Reg_R0:	_res = reg.r[0];	break;
		case Reg_R1:	_res = reg.r[1];	break;
		case Reg_R2:	_res = reg.r[2];	break;
		case Reg_R3:	_res = reg.r[3];	break;
		case Reg_R4:	_res = reg.r[4];	break;
		case Reg_R5:	_res = reg.r[5];	break;
		case Reg_R6:	_res = reg.r[6];	break;
		case Reg_R7:	_res = reg.r[7];	break;

		case Reg_M0:	_res = reg.m[0];	break;
		case Reg_M1:	_res = reg.m[1];	break;
		case Reg_M2:	_res = reg.m[2];	break;
		case Reg_M3:	_res = reg.m[3];	break;
		case Reg_M4:	_res = reg.m[4];	break;
		case Reg_M5:	_res = reg.m[5];	break;
		case Reg_M6:	_res = reg.m[6];	break;
		case Reg_M7:	_res = reg.m[7];	break;

		case Reg_A0:	_res = a0();	break;
		case Reg_A1:	_res = a1();	break;
		case Reg_B0:	_res = b0();	break;
		case Reg_B1:	_res = b1();	break;

		case Reg_X0:	_res = x0();	break;
		case Reg_X1:	_res = x1();	break;

		case Reg_Y0:	_res = y0();	break;
		case Reg_Y1:	_res = y1();	break;

		case Reg_PC:	_res = reg.pc;		break;
		case Reg_SR:	_res = getSR();		break;
		case Reg_OMR:	_res = reg.omr;		break;
		case Reg_SP:	_res = reg.sp;		break;

		case Reg_LA:	_res = reg.la;		break;
		case Reg_LC:	_res = reg.lc;		break;

		case Reg_ICTR:	_res.var = m_instructions & 0xffffff;	break;

		case Reg_SSH:	_res = hiword(reg.ss[ssIndex()]);	break;
		case Reg_SSL:	_res = loword(reg.ss[ssIndex()]);	break;

		case Reg_CNT1:	_res.var = 0; /*reg.cnt1;*/	break;
		case Reg_CNT2:	_res.var = 0; /*reg.cnt2;*/	break;
		case Reg_CNT3:	_res.var = 0; /*reg.cnt3;*/	break;
		case Reg_CNT4:	_res.var = 0; /*reg.cnt4;*/	break;

		case Reg_VBA:	_res = reg.vba;			break;
		case Reg_SZ:	_res = reg.sz;			break;
		case Reg_EP:	_res = reg.ep;			break;
		case Reg_DCR:	_res.var = memReadPeriph(MemArea_X, XIO_DCR, Nop);	break;
		case Reg_BCR:	_res.var = memReadPeriph(MemArea_X, XIO_BCR, Nop);	break;
		case Reg_IPRP:	_res.var = iprp();		break;
		case Reg_IPRC:	_res.var = iprc();		break;

		case Reg_AAR0:	_res.var = memReadPeriph(MemArea_X, M_AAR0, Nop);	break;
		case Reg_AAR1:	_res.var = memReadPeriph(MemArea_X, M_AAR1, Nop);	break;
		case Reg_AAR2:	_res.var = memReadPeriph(MemArea_X, M_AAR2, Nop);	break;
		case Reg_AAR3:	_res.var = memReadPeriph(MemArea_X, M_AAR3, Nop);	break;

		case Reg_REPLACE:	_res.var = 0;/* reg.replace; */	break;
		case Reg_HIT:		_res.var = 0;/* reg.hit;	 */	break;
		case Reg_MISS:		_res.var = 0;/* reg.miss;	 */	break;
		case Reg_CYC:		_res.var = 0;/* reg.cyc;	 */	break;
		default:
			return false;
		}

		return true;
	}
	// _____________________________________________________________________________
	// readReg
	//
	bool DSP::readReg( EReg _reg, TReg56& _res ) const
	{
		switch( _reg )
		{
		case Reg_A:		_res = aluA();	return true;
		case Reg_B:		_res = aluB();	return true;
		}
		return false;
	}
	// _____________________________________________________________________________
	// readReg
	//
	bool DSP::readReg( EReg _reg, TReg8& _res ) const
	{
		switch( _reg )
		{
		case Reg_A2:	_res = a2();	return true;
		case Reg_B2:	_res = b2();	return true;
		}
		return false;
	}
	// _____________________________________________________________________________
	// readReg
	//
	bool DSP::readReg( EReg _reg, TReg48& _res ) const
	{
		switch( _reg )
		{
		case Reg_X:		_res = reg.x;	return true;
		case Reg_Y:		_res = reg.y;	return true;
		}
		return false;
	}
	// _____________________________________________________________________________
	// readReg
	//
	bool DSP::readReg( EReg _reg, TReg5& _res ) const
	{
		if( _reg == Reg_SC )
		{
			_res = reg.sc;
			return true;
		}
		return false;
	}

	// _____________________________________________________________________________
	// readRegToInt
	//
	bool DSP::readRegToInt( EReg _reg, int64_t& _dst ) const
	{
		switch( g_regBitCount[_reg] )
		{
		case 56:
			{
				TReg56 dst;
				if( !readReg(_reg, dst) )
					return false;
				_dst = dst.var;
			};
			break;
		case 48:
			{
				TReg48 dst;
				if( !readReg(_reg, dst) )
					return false;
				_dst = dst.var;
			};
			break;
		case 24:
			{
				TReg24 dst;
				if( !readReg(_reg, dst) )
					return false;
				_dst = dst.var;
			};
			break;
		case 8:
			{
				TReg8 dst;
				if( !readReg(_reg, dst) )
					return false;
				_dst = dst.var;
			};
			break;
		case 5:
			{
				TReg5 dst;
				if( !readReg(_reg, dst) )
					return false;
				_dst = dst.var;
			};
			break;
		default:
			return false;
		}
		return true;
	}
	// _____________________________________________________________________________
	// writeReg
	//
	bool DSP::writeReg( EReg _reg, const TReg24& _res )
	{
		assert( (_res.var & 0xff000000) == 0 );

		// the JIT compiles for the addressing mode of each M register and the mode bits of the SR
		auto setM = [&](const int _index)
		{
			set_m(_index, _res.var);
			m_jit.checkModeChange();
		};

		switch( _reg )
		{
		case Reg_N0:	reg.n[0] = _res;	break;
		case Reg_N1:	reg.n[1] = _res;	break;
		case Reg_N2:	reg.n[2] = _res;	break;
		case Reg_N3:	reg.n[3] = _res;	break;
		case Reg_N4:	reg.n[4] = _res;	break;
		case Reg_N5:	reg.n[5] = _res;	break;
		case Reg_N6:	reg.n[6] = _res;	break;
		case Reg_N7:	reg.n[7] = _res;	break;
							
		case Reg_R0:	reg.r[0] = _res;	break;
		case Reg_R1:	reg.r[1] = _res;	break;
		case Reg_R2:	reg.r[2] = _res;	break;
		case Reg_R3:	reg.r[3] = _res;	break;
		case Reg_R4:	reg.r[4] = _res;	break;
		case Reg_R5:	reg.r[5] = _res;	break;
		case Reg_R6:	reg.r[6] = _res;	break;
		case Reg_R7:	reg.r[7] = _res;	break;
							
		case Reg_M0:	setM(0);		break;
		case Reg_M1:	setM(1);		break;
		case Reg_M2:	setM(2);		break;
		case Reg_M3:	setM(3);		break;
		case Reg_M4:	setM(4);		break;
		case Reg_M5:	setM(5);		break;
		case Reg_M6:	setM(6);		break;
		case Reg_M7:	setM(7);		break;
							
		case Reg_A0:	a0(_res);		break;
		case Reg_A1:	a1(_res);		break;
		case Reg_B0:	b0(_res);		break;
		case Reg_B1:	b1(_res);		break;
							
		case Reg_X0:	x0(_res);		break;
		case Reg_X1:	x1(_res);		break;
							
		case Reg_Y0:	y0(_res);		break;
		case Reg_Y1:	y1(_res);		break;

		case Reg_PC:	setPC(_res);	break;
		case Reg_SR:	setSR(_res);	m_jit.checkModeChange();	break;
		case Reg_OMR:	reg.omr = _res;		break;
		case Reg_SP:	reg.sp = _res;		break;

		// LA is where the running loop ends, the JIT keeps a registry of loop ends
		case Reg_LA:	reg.la = _res;	m_jit.checkLoopEnd();	break;
		case Reg_LC:	reg.lc = _res;		break;

		// like readReg, the top of the stack is written in place, unlike a MOVEC to SSH that pushes
		case Reg_SSH:	hiword(reg.ss[ssIndex()], _res);	break;
		case Reg_SSL:	ssl(_res);			break;

		case Reg_VBA:	reg.vba = _res;		break;
		case Reg_SZ:	reg.sz = _res;		break;
		case Reg_EP:	reg.ep = _res;		break;
		case Reg_DCR:	memWritePeriph(MemArea_X, XIO_DCR, _res.var);	break;
		case Reg_BCR:	memWritePeriph(MemArea_X, XIO_BCR, _res.var);	break;
		case Reg_IPRP:	iprp(_res.var);		break;
		case Reg_IPRC:	iprc(_res.var);		break;

		case Reg_AAR0:	memWritePeriph(MemArea_X, M_AAR0, _res.var);	break;
		case Reg_AAR1:	memWritePeriph(MemArea_X, M_AAR1, _res.var);	break;
		case Reg_AAR2:	memWritePeriph(MemArea_X, M_AAR2, _res.var);	break;
		case Reg_AAR3:	memWritePeriph(MemArea_X, M_AAR3, _res.var);	break;

		// the instruction counter and the counters that readReg reports as zero are not modelled registers
		case Reg_ICTR:
		case Reg_CNT1:
		case Reg_CNT2:
		case Reg_CNT3:
		case Reg_CNT4:
		case Reg_REPLACE:
		case Reg_HIT:
		case Reg_MISS:
		case Reg_CYC:
			return false;

		default:
			assert( 0 && "unknown register" );
			return false;
		}

		return true;
	}

	// _____________________________________________________________________________
	// writeReg
	//
	bool DSP::writeReg( EReg _reg, const TReg56& _val )
	{
		switch( _reg )
		{
		case Reg_A:		setALU(false, _val);	return true;
		case Reg_B:		setALU(true , _val);	return true;
		}
		assert( 0 && "unknown register" );
		return false;
	}
	// _____________________________________________________________________________
	// writeReg
	//
	bool DSP::writeReg( EReg _reg, const TReg8& _val )
	{
		switch( _reg )
		{
		case Reg_A2:	a2(_val);	return true;
		case Reg_B2:	b2(_val);	return true;
		}
		assert( 0 && "unknown register" );
		return false;
	}
	// _____________________________________________________________________________
	// writeReg
	//
	bool DSP::writeReg( EReg _reg, const TReg48& _val )
	{
		switch( _reg )
		{
		case Reg_X:		reg.x = _val;	return true;
		case Reg_Y:		reg.y = _val;	return true;
		}
		assert( 0 && "unknown register" );
		return false;
	}
	// _____________________________________________________________________________
	// writeReg
	//
	bool DSP::writeReg( EReg _reg, const TReg5& _val )
	{
		if( _reg == Reg_SC )
		{
			reg.sc.var = _val.var & 0x1f;
			return true;
		}
		assert( 0 && "unknown register" );
		return false;
	}

	// _____________________________________________________________________________
	// readDebugRegs
	//
	void DSP::readDebugRegs( dsp56k::SRegs& _regs ) const
	{
		readReg( Reg_X, _regs.x);
		readReg( Reg_Y, _regs.y);

		readReg( Reg_A, _regs.a);
		readReg( Reg_B, _regs.b);

		readReg( Reg_X0, _regs.x0);		
		readReg( Reg_X1, _regs.x1);		

		readReg( Reg_Y0, _regs.y0);		
		readReg( Reg_Y1, _regs.y1);		

		readReg( Reg_A0, _regs.a0);		
		readReg( Reg_A1, _regs.a1);		
		readReg( Reg_A2, _regs.a2);		

		readReg( Reg_B0, _regs.b0);		
		readReg( Reg_B1, _regs.b1);		
		readReg( Reg_B2, _regs.b2);		

		readReg( Reg_PC, _regs.pc);		
		readReg( Reg_SR, _regs.sr);		
		readReg( Reg_OMR, _regs.omr);	

		readReg( Reg_LA, _regs.la);		
		readReg( Reg_LC, _regs.lc);		

		readReg( Reg_SSH, _regs.ssh);	
		readReg( Reg_SSL, _regs.ssl);	
		readReg( Reg_SP, _regs.sp);		

		readReg( Reg_EP, _regs.ep);		
		readReg( Reg_SZ, _regs.sz);		
		readReg( Reg_SC, _regs.sc);		
		readReg( Reg_VBA, _regs.vba);	

		readReg( Reg_IPRC, _regs.iprc);	
		readReg( Reg_IPRP, _regs.iprp);	
		readReg( Reg_BCR, _regs.bcr);	
		readReg( Reg_DCR, _regs.dcr);	

		readReg( Reg_AAR0, _regs.aar0);	
		readReg( Reg_AAR1, _regs.aar1);	
		readReg( Reg_AAR2, _regs.aar2);	
		readReg( Reg_AAR3, _regs.aar3);	

		readReg( Reg_R0, _regs.r0);		
		readReg( Reg_R1, _regs.r1);		
		readReg( Reg_R2, _regs.r2);		
		readReg( Reg_R3, _regs.r3);		
		readReg( Reg_R4, _regs.r4);		
		readReg( Reg_R5, _regs.r5);		
		readReg( Reg_R6, _regs.r6);		
		readReg( Reg_R7, _regs.r7);		

		readReg( Reg_N0, _regs.n0);		
		readReg( Reg_N1, _regs.n1);		
		readReg( Reg_N2, _regs.n2);		
		readReg( Reg_N3, _regs.n3);		
		readReg( Reg_N4, _regs.n4);		
		readReg( Reg_N5, _regs.n5);		
		readReg( Reg_N6, _regs.n6);		
		readReg( Reg_N7, _regs.n7);		

		readReg( Reg_M0, _regs.m0);		
		readReg( Reg_M1, _regs.m1);		
		readReg( Reg_M2, _regs.m2);		
		readReg( Reg_M3, _regs.m3);		
		readReg( Reg_M4, _regs.m4);		
		readReg( Reg_M5, _regs.m5);		
		readReg( Reg_M6, _regs.m6);		
		readReg( Reg_M7, _regs.m7);		

		readReg( Reg_HIT, _regs.hit);		
		readReg( Reg_MISS, _regs.miss);		
		readReg( Reg_REPLACE, _regs.replace);	
		readReg( Reg_CYC, _regs.cyc);		
		readReg( Reg_ICTR, _regs.ictr);		
		readReg( Reg_CNT1, _regs.cnt1);		
		readReg( Reg_CNT2, _regs.cnt2);		
		readReg( Reg_CNT3, _regs.cnt3);		
		readReg( Reg_CNT4, _regs.cnt4);
	}

	// _____________________________________________________________________________
	// getASM
	//
	const char* DSP::getASM(const TWord _wordA, const TWord _wordB)
	{
//	#ifdef _DEBUG
		if (m_trace && g_traceSupported) m_disasm.disassemble(m_asm, _wordA, _wordB, 0, 0, pcCurrentInstruction);
//	#endif
		return m_asm.c_str();
	}

	// _____________________________________________________________________________
	// memWrite
	//
	bool DSP::memWrite( EMemArea _area, TWord _offset, TWord _value )
	{
		aarTranslate(_area, _offset);
		return mem.dspWrite( _area, _offset, _value );
	}

	bool DSP::memWriteP(TWord _offset, TWord _value)
	{
		aarTranslate(MemArea_P, _offset);

		const auto oldValue = mem.get(MemArea_P, _offset);

		const auto res = mem.set(MemArea_P, _offset, _value);

		if (_offset < m_opcodeCache.size() && oldValue != _value)
		{
			notifyProgramMemWrite(_offset);
			m_jit.notifyProgramMemWrite(_offset);
		}

		return res;
	}

	bool DSP::memWritePeriph( EMemArea _area, TWord _offset, TWord _value )
	{
		if (g_periphTraceEnabled)
			tracePeriphAccess(_offset | 0xff0000, _value, _area, true, getPC().toWord(), getInstructionCounter());
		perif[_area - MemArea_X]->write(_offset | 0xff0000, _value );
		return true;
	}
	bool DSP::memWritePeriphFFFF80( EMemArea _area, TWord _offset, TWord _value )
	{
		return memWritePeriph( _area, _offset + 0xffff80, _value );
	}
	bool DSP::memWritePeriphFFFFC0( EMemArea _area, TWord _offset, TWord _value )
	{
		return memWritePeriph( _area, _offset + 0xffffc0, _value );
	}

	void DSP::notifyProgramMemWrite(TWord _offset)
	{
		mem.forEachAlias(_offset, [this](const TWord _addr)
		{
			// the cache covers internal P only. memWriteP checks before it calls, a write the JIT reports does not
			if(_addr >= m_opcodeCache.size())
				return;

			m_opcodeCache[_addr].op = &DSP::op_ResolveCache;
			// PODSCHEME: sized for the instances that interpret only, see clearOpcodeCache()
			if(_addr < m_opcodeCycleCache.size())
				m_opcodeCycleCache[_addr] = 0;

#if DSP56300_DEBUGGER
			if(m_debugger)
				m_debugger->onProgramMemWrite(_addr);
#endif
		});
	}

	// _____________________________________________________________________________
	// memRead
	//
	dsp56k::TWord DSP::memRead( EMemArea _area, TWord _offset ) const
	{
		// app may access the instruction cache on the DSP 56362? not sure about this, not clear for me in the docs

	// 	if( _area == MemArea_P && sr_test(SR_CE) )
	// 	{
	// 		const bool ms = (reg.omr.var & OMR_MS) != 0;
	// 
	// 		if( !ms )
	// 		{
	// 			if( _offset >= 0x000800 && _offset < 0x000c00 )
	// 			{
	// 				return cache.readMemory( _offset - 0x000800 );
	// 			}
	// 		}
	// 		else
	// 		{
	// 			if( _offset >= 0x001000 && _offset < 0x001400 )
	// 				return cache.readMemory( _offset - 0x001000 );
	// 		}
	// 	}

		aarTranslate(_area, _offset);

		return mem.get(_area, _offset);
	}

	void DSP::memReadOpcode(TWord _offset, TWord& _wordA, TWord& _wordB) const
	{
		aarTranslate(MemArea_P, _offset);
		mem.getOpcode(_offset, _wordA, _wordB);
	}

	TWord DSP::memReadPeriph(EMemArea _area, TWord _offset, Instruction _inst) const
	{
		const TWord value = perif[_area - MemArea_X]->read(_offset | 0xff0000, _inst);
		if (g_periphTraceEnabled)
			tracePeriphAccess(_offset | 0xff0000, value, _area, false, getPC().toWord(), getInstructionCounter());
		return value;
	}
	TWord DSP::memReadPeriphFFFF80(EMemArea _area, TWord _offset, Instruction _inst) const
	{
		return memReadPeriph(_area, _offset + 0xffff80, _inst);
	}
	TWord DSP::memReadPeriphFFFFC0(EMemArea _area, TWord _offset, Instruction _inst) const
	{
		return memReadPeriph(_area, _offset + 0xffffc0, _inst);
	}

	void DSP::aarTranslate(EMemArea _area, TWord& _offset) const
	{
		if(!g_useAARTranslate)
			return;

		// TODO: probably not as generic as it should be
		if(_offset < 0x3800)
			return;

		constexpr AARRegisters aarRegs[4] = {M_AAR0, M_AAR1, M_AAR2, M_AAR3};
		constexpr uint32_t areaEnabled[3] = {M_BXEN, M_BYEN, M_BPEN};

		auto o = _offset;

		for(int i=3; i>=0; --i)
		{
			const auto aar = memReadPeriph(MemArea_X, aarRegs[i], Nop);

			if(!bittest(aar, areaEnabled[_area]))
				continue;

			const auto compareValue = aar & M_BAC;
			const auto compareBitCount = (aar & M_BNC) >> 8;

			const auto mask = static_cast<int32_t>(0xff000000) >> compareBitCount;

			const auto match = (_offset & mask) == (compareValue & mask);

			if(match)
			{
				o = (_offset & 0xffff) | ((i+2)<<16);
				break;
			}
		}

		if(o != _offset)
			LOG("AAR translated: " << HEX(_offset) << " => " << HEX(o));

		_offset = o;
	}

	// _____________________________________________________________________________
	// alu_abs
	//
	void DSP::alu_abs( bool ab )
	{
		TReg56& d = ab ? reg.b : reg.a;

		const TInt64 d64 = aluSignextend(d);

		// Negate unsigned: the minimum has no positive counterpart and negating it as a signed value is UB. It stays
		// the minimum, which is also ABS's only overflow: sim56300 gives sr=$00037a for a=$80000000000000.
		const auto magnitude = d64 < 0 ? static_cast<uint64_t>(0) - static_cast<uint64_t>(d64) : static_cast<uint64_t>(d64);

		d.var = static_cast<TReg56::MyType>(magnitude);
		aluMask(d);

		constexpr auto minimum = static_cast<uint64_t>(1) << (55 + g_aluShift);

		sr_z_update(d);
		sr_toggle(CCR_V, static_cast<uint64_t>(d.var) == minimum);
		sr_l_update_by_v();
		setCCRDirty(ab, d, CCR_S | CCR_E | CCR_U | CCR_N);
	}

	void DSP::alu_tfr(const bool ab, const TReg56& src)
	{
		TReg56& d = ab ? reg.b : reg.a;
		d = src;
	}

	void DSP::alu_tst(bool ab)
	{
		const bool c = sr_test(CCR_C);
		alu_cmp(ab, TReg56(0), false);

		sr_clear(CCR_V);		// "always cleared"
		sr_toggle(CCR_C,c);	// "unchanged by the instruction" so reset to previous state
	}

	void DSP::alu_neg(bool ab)
	{
		TReg56& d = ab ? reg.b : reg.a;

		// The 56 bit minimum negates to itself, which is the only overflow NEG has; sim56300 gives
		// sr=$00037a for a=$80000000000000 (V and the sticky L set) and leaves both clear for every
		// other input. Unsigned arithmetic also defines that wraparound - negating the left-aligned
		// minimum as a signed 64 bit value is UB, which is what this did.
		constexpr auto minimum = static_cast<uint64_t>(1) << (55 + g_aluShift);
		const auto value = static_cast<uint64_t>(d.var);

		d.var = static_cast<TReg56::MyType>(static_cast<uint64_t>(0) - value);
		aluMask(d);

		sr_z_update(d);
		sr_toggle(CCR_V, value == minimum);
		sr_l_update_by_v();
		setCCRDirty(ab, d, CCR_S | CCR_E | CCR_U | CCR_N);
	}

	void DSP::alu_not(const bool ab)
	{
		auto& d = ab ? reg.b.var : reg.a.var;

		const auto masked = ~d & static_cast<TInt64>(0x00ffffff000000ull << g_aluShift);

		d &= static_cast<TInt64>(0xff000000ffffff00ull);
		d |= masked;

		sr_toggle(CCRB_N, bitvalue<uint64_t, 47 + g_aluShift>(d));	// Set if bit 47 of the result is set
		sr_toggle(CCR_Z, masked == 0);					// Set if bits 47ï¿½24 of the result are 0
		sr_clear(CCR_V);								// Always cleared
		//sr_s_update();								// Changed according to the standard definition
		//sr_l_update_by_v();							// Changed according to the standard definition
	}

	void DSP::set_m( const int which, const TWord val)
	{
		reg.m[which].var = val;

		const TWord moduloTest = (val & 0xffff);

		if (moduloTest == 0xffff)			// Linear addressing
		{
			reg.mModulo[which] = 0;
			reg.mMask[which] = 0xffffff;
			return;
		}

		if (moduloTest == 0)				// Bit reverse
		{
			reg.mMask[which] = 0;
		}
		else if( moduloTest <= 0x007fff )	// Modulo mode
		{
			reg.mMask[which] = AGU::calcModuloMask(val);
			reg.mModulo[which] = val + 1;
		}
		else								// Multiple-wrap-around mode
		{
			reg.mMask[which] = moduloTest & 0x3fff;		// convert multiple-wrap-around to regular modulo
			if (AGU::calcModuloMask(reg.mMask[which]) != reg.mMask[which])
				LOG("Configured multiple-wrap-around mode with non power-of-two size!" << HEXN(reg.mMask[which], 6));
			reg.mModulo[which] = -1;
		}
	}

	TWord DSP::registerInterruptFunc(std::function<void()>&& _func)
	{
		const auto vba = Vba_End + static_cast<TWord>(m_customInterrupts.size());
		m_customInterrupts.emplace_back(std::move(_func));
		return vba;
	}

	bool DSP::injectInterrupt(uint32_t _interruptVectorAddress)
	{
		// A source has one pending flag on the chip. While its request waits for the mask to drop, the peripherals keep
		// running (see execInterrupts), and a source that raises it again does not queue a second one
		const bool masked = _interruptVectorAddress < Vba_End && isInterruptMasked(_interruptVectorAddress);
		if (intTraceActive(*this) && intTraceIsVector(static_cast<TWord>(_interruptVectorAddress)))
			intTraceLog(*this, "inject", static_cast<TWord>(_interruptVectorAddress),
				masked ? 1 : 0, masked ? (hasPendingInterrupt(static_cast<TWord>(_interruptVectorAddress)) ? 1 : 0) : -1);
		if(masked && hasPendingInterrupt(_interruptVectorAddress))
			return true;

		queueInterrupt(_interruptVectorAddress);
		return true;
	}

	void DSP::queueInterrupt(const TWord _vba)
	{
		m_pendingInterrupts.push_back({_vba});

		const bool rearm = m_interruptFunc == m_execPeripheralsFunc;
		if (rearm)
			m_interruptFunc = &dspExecInterrupts;
		if (intTraceActive(*this) && intTraceIsVector(_vba))
			intTraceLog(*this, "queue", _vba, rearm ? 1 : 0, 0);
	}

	bool DSP::injectInterruptImmediate(const uint32_t _interruptVectorAddress)
	{
		if(isInterruptMasked(_interruptVectorAddress))
			return false;

		execInterrupt(_interruptVectorAddress);

		while(m_processingMode != Default)
			exec();

		return true;
	}

	bool DSP::isInterruptMasked(const TWord _vba) const
	{
		if(g_interruptPriorities)
		{
			// PODSCHEME (Option C4, step 2): the level of the source itself, from IPRP/IPRC,
			// against the SR mask. A source whose field is 00 is disabled and is never taken.
			// mask 00 masks nothing, 01 masks IPL 0, 10 masks IPL 0-1, 11 masks IPL 0-2, so a
			// request is taken when its level is >= the mask (UM Table 4-2, and the note in
			// CONTEXT_v4 section 9: mask 00 must accept IPL 0 or the boot hangs).
			const auto prio = interruptPriority(_vba);
			if(prio < 0)
				return true;
			return prio < interruptMask();
		}

		const auto prio = _vba < Vba_IRQA ? 3 : 2;
		const auto minPrio = mr().var & 0x3;

		return prio < minPrio;
	}

	void DSP::injectExternalInterrupt(const TWord _vba)
	{
		m_pendingExternalInterrupts.waitNotFull();
		m_pendingExternalInterrupts.push_back(_vba);
	}

	void DSP::processExternalInterrupts()
	{
		// The device decides how often it raises an interrupt, so each one is queued, but no more are pending at a
		// time than the external ring holds. A host that sends host commands faster than the DSP takes them filled
		// the pending ring past its end, which overwrote its oldest entries: the DSP ran commands out of order with
		// the words they read. The rest waits in the external ring, and a host queue waits for room there.
		// An interrupt is queued before it leaves the external ring: a host that polls both rings from its thread to
		// know whether the DSP took everything it gave would otherwise find it in neither for a moment, for as long
		// as the scheduler holds the DSP's thread there
		while(!m_pendingExternalInterrupts.empty()
			&& m_pendingInterrupts.size() + m_deferredCount.load(std::memory_order_relaxed) < m_pendingExternalInterrupts.capacity())
		{
			queueInterrupt(m_pendingExternalInterrupts.front());
			m_pendingExternalInterrupts.pop_front();
		}
	}

	uint32_t DSP::calcOpcodeCycles(const TWord _pc) const
	{
		TWord opA;
		TWord opB;
		mem.getOpcode(_pc, opA, opB);
		Instruction instA;
		Instruction instB;
		m_opcodes.getInstructionTypes(opA, instA, instB);
		return dsp56k::calcCycles(instA, instB, _pc, opA, mem.getBridgedMemoryAddress(), 1);
	}

	uint8_t DSP::getOpcodeCycles(const TWord _pc)
	{
		// PODSCHEME: an instance that runs on the JIT has no per-PC cache (see clearOpcodeCache).
		// The interpreted path cannot run on one, so this only covers the moment an instance
		// switches engines; it also keeps a stale instruction fetch from writing out of bounds.
		if(_pc >= m_opcodeCycleCache.size())
		{
			static bool reported = false;
			if(!reported)
			{
				reported = true;
				std::fprintf(stderr, "[cycles] getOpcodeCycles(0x%X) with no cycle cache\n", static_cast<unsigned>(_pc));
			}
			return 1;
		}
		auto& cachedCycles = m_opcodeCycleCache[_pc];
		if(!cachedCycles)
			cachedCycles = static_cast<uint8_t>(std::min<uint32_t>(255, std::max<uint32_t>(1, calcOpcodeCycles(_pc))));
		return cachedCycles;
	}

	void DSP::clearOpcodeCache()
	{
		m_opcodeCache.clear();
		m_opcodeCache.resize(mem.sizeP(), {&DSP::op_ResolveCache});

		/*	PODSCHEME: the per-PC cycle cache belongs to the interpreted path, which in a JIT build
			is an instance that was switched to the interpreter (cosim --rt runs the ROM phase
			there). It used to be allocated unconditionally, which a JIT build then paid for on
			every instance and which the JIT build's own unit test rejects (the JIT accounts its
			cycles per compiled block). setInterpreterMode() re-sizes these caches when an
			instance switches engines, so the vector is allocated exactly for the instances that
			interpret.
		*/
		if(!g_useJIT || m_forceInterpreter)
			m_opcodeCycleCache.assign(mem.sizeP(), 0);
		else
			m_opcodeCycleCache.clear();

		/*	PODSCHEME (Option C5, step 2): the POD engine's interrupt handler code lives BELOW
			Vba_End - the ESAI handlers at $8E/$95/$9A are inside the vector area. A JIT build
			compiles a block below Vba_End as a static two-word fast interrupt vector, so the
			engine's handler body never ran: measured in --rt, 4.7 s of digital silence with the
			DSP resident at $9A, mask 3 and the SHI request pending forever, while the ARM ran
			through the boot and settled. With dynamic fast interrupts the decision is made from
			the processing mode at runtime, so the handler body runs from its first instruction.
			Set whenever the priority model is in use; the config is read when a block is
			compiled, and this runs before the blocks are built.
		*/
		if(g_interruptPriorities && g_useJIT && !m_forceInterpreter)
		{
			/*	Two JIT settings the model needs, part of this instance's configuration rather
				than a change of the defaults, so anything that sets its own config (the core's
				unit tests) keeps working:
				- dynamicFastInterrupts: the POD's handler bodies are below Vba_End, which a static
				  fast interrupt compiles as a two-word vector (see the option-C5 report);
				- doLoopExitOnPendingInterrupt: a level-2 request must be able to get in while the
				  SHI handler sits in a `do` over the words of a transaction.
			*/
			JitConfig config = m_jit.getConfig();
			config.dynamicFastInterrupts = true;
			config.doLoopExitOnPendingInterrupt = true;
			m_jit.setConfig(config);
		}
	}

	void DSP::clearOpcodeCache(const TWord _address)
	{
		notifyProgramMemWrite(_address);
		m_jit.notifyProgramMemWrite(_address);
	}
	
	TInstructionFunc DSP::resolvePermutation(const Instruction _inst, const TWord _op)
	{
		const auto funcIndex = g_jumptable.resolve(_inst, _op);
		return g_jumptable.jumptable()[funcIndex];
	}

	void DSP::dumpRegisters() const
	{
		std::stringstream ss;
		dumpRegisters(ss);
		const auto str(ss.str());
		LOGF(str);
	}
	void DSP::dumpRegisters(std::stringstream& _ss) const
	{
		auto logReg = [this](EReg _reg, int _width)
		{
			std::stringstream ss;
			int64_t v;
			if(!readRegToInt(_reg, v))
			{
				readRegToInt(_reg, v);
				assert(false);
			}
			const bool c = m_prevRegStates[_reg].val != v;
			if(c)
				ss << '{';
			if(_width > 0)
				ss << '$' << std::hex << std::setfill('0') << std::setw(_width) << v;
			else
				ss << std::setfill('0') << std::setw(-_width) << v;
			if(c)
				ss << '}';
			const std::string res(ss.str());
			return res;
		};

		_ss << "   x=       " << logReg(Reg_X, 12) << "    y=       " << logReg(Reg_Y, 12) << std::endl;
		_ss << "   a=     " << logReg(Reg_A, 14) << "    b=     " << logReg(Reg_B, 14) << std::endl;
		_ss << "               x1=" << logReg(Reg_X1, 6) << "   x0=" << logReg(Reg_X0, 6) << "   r7=" << logReg(Reg_R7,6) << " n7=" << logReg(Reg_N7,6) << " m7=" << logReg(Reg_M7,6) << std::endl;
		_ss << "               y1=" << logReg(Reg_Y1, 6) << "   y0=" << logReg(Reg_Y0, 6) << "   r6=" << logReg(Reg_R6,6) << " n6=" << logReg(Reg_N6,6) << " m6=" << logReg(Reg_M6,6) << std::endl;
		_ss << "  a2=    " << logReg(Reg_A2, 2) << "   a1=" << logReg(Reg_A1, 6) << "   a0=" << logReg(Reg_A0,6) << "   r5=" << logReg(Reg_R5,6) << " n5=" << logReg(Reg_N5,6) << " m5=" << logReg(Reg_M5,6) << std::endl;
		_ss << "  b2=    " << logReg(Reg_B2, 2) << "   b1=" << logReg(Reg_B1, 6) << "   b0=" << logReg(Reg_B0,6) << "   r4=" << logReg(Reg_R4,6) << " n4=" << logReg(Reg_N4,6) << " m4=" << logReg(Reg_M4,6) << std::endl;
		_ss << "                                         r3=" << logReg(Reg_R3,6) << " n3=" << logReg(Reg_N3,6) << " m3=" << logReg(Reg_M3,6) << std::endl;
		_ss << "  pc=" << logReg(Reg_PC, 6) << "   sr=" << logReg(Reg_SR, 6) << "  omr=" << logReg(Reg_OMR,6) << "   r2=" << logReg(Reg_R2,6) << " n2=" << logReg(Reg_N2,6) << " m2=" << logReg(Reg_M2,6) << std::endl;
		_ss << "  la=" << logReg(Reg_LA, 6) << "   lc=" << logReg(Reg_LC, 6) << "                r1=" << logReg(Reg_R1,6) << " n1=" << logReg(Reg_N1,6) << " m1=" << logReg(Reg_M1,6) << std::endl;
		_ss << " ssh=" << logReg(Reg_SSH, 6) << "  ssl=" << logReg(Reg_SSL, 6) << "   sp=" << logReg(Reg_SP,6) << "   r0=" << logReg(Reg_R0,6) << " n0=" << logReg(Reg_N0,6) << " m0=" << logReg(Reg_M0,6) << std::endl;
		_ss << "  ep=" << logReg(Reg_EP, 6) << "   sz=" << logReg(Reg_SZ, 6) << "   sc=" << logReg(Reg_SC,6) << "  vba=" << logReg(Reg_VBA,6) << std::endl;
		_ss << "iprc=" << logReg(Reg_IPRC, 6) << " iprp=" << logReg(Reg_IPRP, 6) << "  bcr=" << logReg(Reg_BCR,6) << "  dcr=" << logReg(Reg_DCR,6) << std::endl;
		_ss << "aar0=" << logReg(Reg_AAR0, 6) << " aar1=" << logReg(Reg_AAR1, 6) << " aar2=" << logReg(Reg_AAR2,6) << " aar3=" << logReg(Reg_AAR3,6) << std::endl;
		_ss << "  hit=   " << logReg(Reg_HIT, -6) << "   miss=   " << logReg(Reg_MISS, -6) << " replace=" << logReg(Reg_REPLACE,-6) << std::endl;
		_ss << "  cyc=   " << logReg(Reg_CYC, -6) << "   ictr=   " << logReg(Reg_ICTR, -6) << std::endl;
		_ss << " cnt1=   " << logReg(Reg_CNT1, -6) << "   cnt2=   " << logReg(Reg_CNT2, -6) << " cnt3=   " << logReg(Reg_CNT3,-6) << "  cnt4=   " << logReg(Reg_CNT4,-6) << std::endl;
/*
   x=       $000000000000    y=       $000000000000
   a=     $00000000000051    b=     $00000000000000
               x1=$000000   x0=$000000   r7=$000000 n7=$000000 m7=$ffffff
               y1=$000000   y0=$000000   r6=$000000 n6=$000000 m6=$ffffff
  a2=    $00   a1=$000000   a0=$000051   r5=$000000 n5=$000000 m5=$ffffff
  b2=    $00   b1=$000000   b0=$000000   r4=$000000 n4=$000000 m4=$ffffff
                                         r3=$000000 n3=$000000 m3=$ffffff
  pc=$000102   sr=$c00300  omr=$00030e   r2=$000000 n2=$000000 m2=$ffffff
  la=$ffffff   lc=$000000                r1=$000100 n1=$000000 m1=$ffffff
 ssh=$000000  ssl=$000000   sp=$000000   r0=$000151 n0=$000000 m0=$ffffff
  ep=$000000   sz=$000000   sc=$000000  vba=$000000
iprc=$000000 iprp=$000000  bcr=$212421  dcr=$000000
aar0=$000008 aar1=$000000 aar2=$000000 aar3=$000000
  hit=   000000   miss=   000000 replace=000000
  cyc=   001027   ictr=   000259
 cnt1=   000000   cnt2=   000000 cnt3=   000000  cnt4=   000000
*/
	}

	void DSP::errNotImplemented(const char* _opName)
	{
		std::stringstream ss; ss << std::endl;
		ss << "Not Implemented: " << _opName << std::endl;
		coreDump(ss);

		const auto str(ss.str());
		LOG(str);

		// LOG goes to the debugger on Windows, and the assert below is compiled out of release
		// builds, which would leave an unimplemented instruction silently doing nothing at all.
		// Say so on stderr regardless of build type, as the JIT side already does.
		fprintf(stderr, "*** DSP errNotImplemented: %s at PC $%06X\n", _opName, pcCurrentInstruction);
		fflush(stderr);

		// A two word instruction leaves its extension word unconsumed: the dispatcher advanced PC by
		// one and only the missing implementation would have fetched the second word. Without this
		// the PC lands ON the immediate and executes it as an instruction - one observed case decoded
		// as a MOVEP into a peripheral - so skipping the whole instruction is the least wrong thing
		// we can do in a release build, where the assert below is gone.
		setPC(pcCurrentInstruction + m_opcodes.getOpcodeLength(memRead(MemArea_P, pcCurrentInstruction)));

		assert(false && "instruction not implemented, see console for details");
	}

	void DSP::updatePreviousRegisterStates()
	{
		for( size_t i=0; i<Reg_COUNT; ++i )
		{
			int64_t regVal = 0;
			const bool r = readRegToInt( (EReg)i, regVal );

			if( !r )
				continue;
//			assert( r && "failed to read register" );

			if( regVal != m_prevRegStates[i].val )
			{
				SRegChange regChange;
				regChange.reg = static_cast<EReg>(i);
				regChange.valOld.var = static_cast<int>(m_prevRegStates[i].val);
				regChange.valNew.var = static_cast<int>(regVal);
				regChange.pc = pcCurrentInstruction;
				regChange.ictr = m_instructions & 0xffffff;

				m_regChanges.push_back( regChange );

				m_prevRegStates[i].val = regVal;
			}
		}
	}

	void DSP::coreDump(std::stringstream& _ss)
	{
		TWord opA, opB;
		memReadOpcode(pcCurrentInstruction, opA, opB);

		std::string op;
		m_disasm.disassemble(op, opA, opB, 0, 0, pcCurrentInstruction);

		_ss << "Current Instruction: " << op << std::endl;
		_ss << "Current Opcode: $" << HEX(opA) << " ($" << opB << ")" << std::endl;
		_ss << std::endl;
		_ss << "Stack:" << std::endl;
		int s = ssIndex();

		while(s >= 0)
		{
			const auto pc = hiword(reg.ss[s]).var;
			const auto sr = loword(reg.ss[s]).var;
			_ss << '$' << std::setw(2) << std::setfill('0') << std::hex << s << ": ";

			bool found = false;

			if(pc >= 2)
			{
				for(int offset=1; offset<=2; ++offset)
				{
					const TWord foundPC = pc - offset;
					memReadOpcode(foundPC, opA, opB);
					const auto len = m_disasm.disassemble(op, opA, opB, 0, 0, foundPC);
					if(len == offset)
					{
						_ss << '$' << HEX(pc) << ":$" << HEX(sr) << " - pc:$" << HEX(foundPC) << " - " << op << std::endl;
						found = true;
					}
				}
			}

			if(!found)
			{
				memReadOpcode(pc, opA, opB);
				m_disasm.disassemble(op, opA, opB, 0, 0, pc);
				_ss << '$' << HEX(pc) << ":$" << HEX(sr) << " - pc:$" << HEX(pc) << " - " << op << std::endl;
			}

			--s;
		}
		_ss << std::endl;
		_ss << "Registers:" << std::endl;
		updatePreviousRegisterStates();
		dumpRegisters(_ss);
	}

	void DSP::coreDump()
	{
		std::stringstream ss;
		coreDump(ss);
		const std::string dump(ss.str());
		LOG(std::endl << dump);
	}

	/*	PODSCHEME (Option C19): "is there a request the dispatch would take right now?"
		The C4 arbitration keeps a request it may not take yet in m_deferredInterrupts, so looking
		at the producer ring alone answers no for a request that is pending and merely masked. This
		walks the deferred array with the same two rules the dispatch applies: a masked request is
		not takeable, and a level-triggered SHI receive request whose FIFO has already been drained
		is dropped rather than taken (see execInterrupts).
	*/
	bool DSP::hasTakeableInterrupt() const
	{
		const auto count = m_deferredCount.load(std::memory_order_relaxed);
		for(size_t i=0; i<count && i<MaxDeferredInterrupts; ++i)
		{
			const TWord vba = m_deferredInterrupts[i];

			if(vba >= Vba_End)
				return true;			// custom requests are dispatched without a mask

			if(isInterruptMasked(vba))
				continue;

			if(vba == Vba_SHI_Receive_FIFO_Not_Empty)
			{
				if(auto* p = dynamic_cast<Peripherals56362*>(perif[0]))
				{
					if(!p->getSHI().hasRxData())
						continue;		// would be dropped, not taken
				}
			}
			return true;
		}
		return false;
	}

	void DSP::op_Wait(const TWord)
	{
		/*	PODSCHEME (Option C19) probe: what the queues hold when the wait is entered, and how
			long the loop spins. POD_INT_TRACE only.
		*/
		const bool act = intTraceActive(*this);
		const bool tvPend = intTraceVecPending(*this);
		if(tvPend)
			intTraceLog(*this, "wait-enter", static_cast<TWord>(g_intTrace.vec), 0, 0);

		uint32_t iter = 0;

		/*	PODSCHEME (Option C19): the fix. This loop used to wait for m_pendingInterrupts (the
			producer ring) alone. With the C4 arbitration that is not where a request that the mask
			forbids lives: drainPendingInterrupts has already moved it into m_deferredInterrupts, so
			`wait` kept spinning for a request that was pending all along. On the POD the tuner
			program sits in `wait` with its SHI receive request (level 0) deferred and the mask at 0,
			and the request that ends the spin is the next ESAI slot (level 2), which outranks the
			SHI in the arbitration - so the deferred request never got its turn and the next host
			word never came.
			The interpreter never showed this because it dispatches before every instruction, so it
			took the request between the `rti` and the `wait`. Ending the wait for a request the mask
			allows is what makes the JIT path behave the same; the legacy rule stays for the
			interrupt handler that predates the arbitration (g_interruptPriorities == false).
			POD_WAIT_LEGACY=1 restores the old rule, for the on/off comparison of C19 Step 1.
		*/
		static const bool waitLegacy = std::getenv("POD_WAIT_LEGACY") != nullptr;

		while(m_pendingInterrupts.empty() && (waitLegacy || !g_interruptPriorities || !hasTakeableInterrupt()))
		{
			++iter;
			auto delay = perif[0]->getTargetClock();

			if (delay > m_instructions)
				delay = std::max(delay - m_instructions, static_cast<uint64_t>(PeripheralsProcessingStepSize));
			else
				delay = PeripheralsProcessingStepSize;

//			LOG("Delay " << delay);
			m_instructions += delay;
			m_cycles += delay;

			m_execPeripheralsFunc(this);
		}

		m_interruptFunc = &dspExecInterrupts;

		if(tvPend || (act && iter > 8))
			intTraceLog(*this, "wait-exit", static_cast<TWord>(g_intTrace.vec), static_cast<int>(iter), tvPend ? 1 : 0);
	}
}






