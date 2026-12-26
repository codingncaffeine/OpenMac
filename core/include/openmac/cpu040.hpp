#pragma once

// Motorola 68040 interpreter. State-accurate, instruction-level cycle counts
// from the M68040 User's Manual timing tables (cache-hit case once the caches
// are enabled). Full integer ISA including the 68020 additions and the '040's
// MOVE16/CINV/CPUSH, the on-chip MMU (transparent translation + table walk +
// software ATC), and the on-chip FPU's hardware subset with unimplemented
// instructions trapping for the FPSP, as on silicon.
//
// Reference: M68040 User's Manual (M68040UM, 1993), M68000 Family Programmer's
// Reference Manual (M68000PRM). Clean-room from the manuals.

#include "openmac/bus040.hpp"
#include "openmac/types.hpp"

#include <array>
#include <functional>

namespace openmac {

struct CpuOps040;
class IifxStateCodec;

// The 68030 and 68040 share the 68020-generation integer instruction set and
// effective-address machinery, but they emphatically do not share MMU
// instructions, cache controls, exception frames, or timings.  Keep the
// common execution engine in one place and make those boundaries explicit.
enum class M68kCpuModel : u8 {
    M68030,
    M68040,
};

class M68040 {
public:
    explicit M68040(IBus040& bus);
    M68040(IBus040& bus, M68kCpuModel model);

    // Load ISP and PC from vectors 0/1 (physical addresses 0/4), enter
    // supervisor mode with the interrupt stack, IRQ mask 7, MMU and caches
    // disabled, VBR 0.
    void reset();

    // Execute one instruction (or take a pending exception/interrupt).
    // Returns CPU clocks consumed.
    int step();

    // Level currently asserted by the interrupt controller (0 = none).
    // The Quadra autovectors every level.
    void setIrqLevel(int level);

    // Register file: public for the debugger and test harness. a[7] is always
    // the ACTIVE stack pointer; of usp/isp/msp, the fields for the inactive
    // banks hold those banks' true values. uspValue()/ispValue()/mspValue()
    // resolve any bank correctly.
    u32 d[8]{};
    u32 a[8]{};
    u32 usp = 0;
    u32 isp = 0;
    u32 msp = 0;
    u32 pc  = 0;

    u16  getSR() const { return sr_; }
    void setSR(u16 value);   // masks unimplemented bits, banks stack pointers
    void setCCR(u8 value);
    u32  uspValue() const;
    u32  ispValue() const;
    u32  mspValue() const;
    M68kCpuModel model() const { return model_; }
    bool is68030() const { return model_ == M68kCpuModel::M68030; }

    // Control registers (MOVEC): public for the debugger.
    u32 vbr  = 0;
    u32 sfc  = 0;
    u32 dfc  = 0;
    // Model-specific layouts: 040 uses CACR E1/E0 at 31/15 and TC E/P at
    // 15/14; 030 uses its low-order I/D cache controls and TC.E at bit 31.
    u32 cacr = 0;
    u32 tc   = 0;
    u32 itt0 = 0, itt1 = 0;
    u32 dtt0 = 0, dtt1 = 0;
    u32 urp  = 0, srp = 0;
    u32 mmusr = 0;

    // MC68030-only control/MMU state.  The integrated 030 MMU is programmed
    // with PMOVE rather than MOVEC: CRP/SRP are 64-bit root descriptors and
    // TC/TT0/TT1/MMUSR use the 68851-compatible layouts.  `tc` and `mmusr`
    // above hold the model-selected register; these additional fields cover
    // registers that have no 040 counterpart.
    u32 caar = 0;
    u32 tt0 = 0, tt1 = 0;
    u64 crp = 0, srp030 = 0;

    // FPU register file. Values are held in host double precision (documented
    // accuracy tier: the 80-bit extended memory FORMAT converts correctly, the
    // extra mantissa bits beyond a double do not round-trip).
    double fp[8]{};
    u32 fpcr = 0, fpsr = 0, fpiar = 0;

    bool stopped = false;    // STOP: waiting for an interrupt
    bool halted  = false;    // double fault: only reset() recovers

    // Recent instruction addresses, newest first (recentPc(0) = last executed).
    u32 recentPc(int back) const { return pcRing_[(pcRingPos_ - 1 - back) & 127]; }
    // Address of the instruction currently issuing bus accesses. Unlike `pc`,
    // this does not advance while extension words and operands are fetched.
    u32 instructionAddress() const { return instrStart_; }

    // The RESET instruction pulses /RSTO: peripherals reset, CPU continues.
    std::function<void()> onResetInstruction;

    // Fires as any exception is entered (vector, address of the faulting
    // instruction). Diagnostics only.
    std::function<void(int vector, u32 pc)> onException;

    // Fires when an A-line (Toolbox/OS trap) instruction executes, with the
    // trap opcode and its address. Used by the debugger for trap breakpoints.
    std::function<void(u16 opcode, u32 pc)> onTrap;

    // A machine with a call of its own to run on the guest asks for the CPU
    // at a moment the guest could take one. With a class bit set here the
    // CPU stops in front of the next A-line word of that class it meets with
    // interrupts open and tracing off: the PC stays on the word, nothing of
    // it is carried out, the request is cleared and heldAtCall is set. The
    // next step executes the word as if nothing had happened.
    //
    // The event calls are the ones a program makes from its own level, with
    // its heap in order and no call of the system's half done: the moment a
    // real machine mounts an inserted disk. The Resource Manager's reads are
    // the same kind of moment while a startup has no program running yet.
    static constexpr u8 kEventCalls = 1;
    static constexpr u8 kResourceCalls = 2;
    static u8 callClass(u16 opcode) {
        switch (opcode) {
        case 0xA970: case 0xA860: case 0xA971: case 0xA9B4:
            return kEventCalls;      // _GetNextEvent _WaitNextEvent _EventAvail _SystemTask
        case 0xA9A0: case 0xA81F: case 0xA9A1: case 0xA820: case 0xA997: case 0xA81A:
            return kResourceCalls;   // _GetResource _Get1Resource, the two by name,
                                     // _OpenResFile _HOpenResFile
        default:
            return 0;
        }
    }
    u8 holdAtCalls = 0;
    bool heldAtCall = false;

    // Fires when the CPU takes an interrupt, with the level (1-7), the
    // autovector number, and the PC being interrupted. Diagnostics only.
    std::function<void(int level, u32 autovector, u32 pc)> onInterrupt;

    // Fires before each instruction with the PC about to execute.
    std::function<void(u32 pc)> onStep;

    bool mmuEnabled() const {
        return is68030() ? ((tc & 0x80000000u) != 0)
                         : ((tc & 0x00008000u) != 0);
    }

    // Diagnostics: counts EA evaluations that used '020+ extension-word
    // features (scaled index or full format) -- encodings a 68000 would have
    // treated as don't-care bits. The differential test harness uses this to
    // separate architectural divergence from disagreement.
    u32 ext020Count = 0;

    // Diagnostics: the logical address of the most recent access error.
    u32 lastFaultAddr = 0;

    // Resolve an address using the current MMU state without performing the
    // final bus access. This is intentionally diagnostics-only: debuggers use
    // it to inspect logical low memory after the ROM enables the PMMU.
    u32 diagnosticTranslate(u32 logical, bool write = false,
                            bool supervisor = true, bool instruction = false) {
        return translateFc(logical, write, supervisor, instruction);
    }

    struct CacheStats030 {
        u64 instructionHits = 0;
        u64 instructionMisses = 0;
        u64 dataHits = 0;
        u64 dataMisses = 0;
        u64 burstLongwords = 0;
    };
    const CacheStats030& cacheStats030() const { return cacheStats030_; }

    // A device or compatibility bridge changed logical memory without going
    // through a CPU data write.  Real DMA users have to manage the IIfx caches;
    // the ROM-driver bridges use this to model their CPU-copy completion and
    // keep a previously read buffer from returning stale cache data. Both
    // return how many valid entries they dropped -- the count of times a
    // stale line would otherwise have been served.
    u32 invalidateDataCache030(u32 logical, u32 bytes);
    // Code a host bridge wrote into logical memory: a 68030 does not snoop
    // its instruction cache, so a stale line would run the previous bytes.
    u32 invalidateInstructionCache030(u32 logical, u32 bytes);
    // For a store made into RAM from outside the processor, where the
    // logical address the guest reads that memory by is not known (a 24-bit
    // System reaches one byte under 256 of them): the data-cache entries
    // those long words could be held in are dropped whatever their tag. A
    // 68040 keeps no such cache here and nothing happens.
    void dropDataCache030(u32 address, u32 bytes);

    // MC68030UM 11.3 to 11.5. The manual's instruction times are each
    // instruction alone, every bus cycle two clocks, nothing answered by the
    // data cache. A run of instructions takes less: the end of one (its
    // tail, a bus cycle still going) runs under the start of the next (its
    // head, work that needs no bus), an operand the data cache answers
    // saves a clock, and a longer bus cycle lengthens the tail it ends. With
    // this on, step() returns times worked out that way; off, the tables'
    // plain sums, as before. A board asks for it when it is built.
    // An instruction word the cache cannot answer is timed the same way
    // (11.2.2, 11.3.3, figures 11-4 and 11-5): the processor fetches a long
    // word at a time, keeps it for its second half, and goes on working
    // under the fetch until it needs the next one.
    void setOverlapTiming030(bool on) {
        overlapTiming030_ = on;
        prevTail030_ = 0;
        prevFetch030_ = 0;
        fpuBusy030_ = 0;
        fpuResult030_ = 0;
        flushed030_ = true;
        fetched030_[0].valid = fetched030_[1].valid = false;
    }
    bool overlapTiming030() const { return overlapTiming030_; }
    // The tail the last instruction left for the next one (saved state).
    int pendingTail030() const { return prevTail030_; }
    void setPendingTail030(int clocks) { prevTail030_ = clocks; }
    // All that one instruction leaves for the next, for a saved state: the
    // tail, the clocks an instruction fetch still runs, whether the next
    // instruction is a jump's target; and the long word last fetched.
    // What the coprocessor still has to do, and the registers it does it to.
    int pendingFpu030() const { return fpuBusy030_ | (fpuResult030_ << 16); }
    void setPendingFpu030(int packed) {
        fpuBusy030_ = packed & 0xFFFF;
        fpuResult030_ = (packed >> 16) & 0xFF;
    }
    int pendingTiming030() const {
        return (prevTail030_ & 0xFFFF) | ((prevFetch030_ & 0x3FFF) << 16) |
               (flushed030_ ? 0x40000000 : 0);
    }
    void setPendingTiming030(int packed) {
        prevTail030_ = packed & 0xFFFF;
        prevFetch030_ = (packed >> 16) & 0x3FFF;
        flushed030_ = (packed & 0x40000000) != 0;
    }
    // The long word an instruction word is taken from, and the one after it,
    // which the processor asks for ahead of need.
    struct FetchedLong030 {
        u32 at = 0;
        u32 fc = 0;
        u32 data = 0;
        bool valid = false;
        bool holds(u32 where, u32 space) const { return valid && at == where && fc == space; }
    };
    FetchedLong030& fetchedLong030(int which) { return fetched030_[which & 1]; }

private:
    friend struct CpuOps040;
    friend class IifxStateCodec;

    // Internal fault, carrying what the format $7 access-error frame needs.
    struct AccessFault {
        u32  addr;         // faulting logical address
        bool read;
        int  size;         // bytes: 1, 2 or 4
        bool instruction;  // instruction-stream access
        bool atc;          // MMU table walk found no valid translation
    };

    // Logical-address data access. Misaligned accesses are split into
    // naturally-aligned pieces before translation, as the '040 bus does.
    u8   rd8(u32 addr);
    u16  rd16(u32 addr);
    u32  rd32(u32 addr);
    void wr8(u32 addr, u8 v);
    void wr16(u32 addr, u16 v);
    void wr32(u32 addr, u32 v);

    // Instruction-stream fetch at pc (advances pc). Odd pc raises an
    // address error (format $2, vector 3) before the bus sees it.
    u16 fetch16();
    u32 fetch32();

    void push16(u16 v);
    void push32(u32 v);
    u16  pop16();
    u32  pop32();

    // MMU: translate a logical address for one naturally-aligned access.
    // Returns the physical address; throws AccessFault when no valid,
    // permitted translation exists.
    u32 translate(u32 laddr, bool write, bool instruction);
    u32 translateFc(u32 laddr, bool write, bool super, bool instruction);
    u32 translateFc030(u32 laddr, bool write, u32 fc,
                       bool* cacheInhibit = nullptr);
    u32 tableWalk(u32 laddr, bool write, bool super, bool instruction);
    u32 tableWalk030(u32 laddr, bool write, u32 fc, bool* cacheInhibit);
    bool ttrMatch(u32 ttr, u32 laddr, bool super, bool write) const;
    bool ttrMatch030(u32 ttr, u32 laddr, u32 fc, bool write) const;
    void tlbFlush();                 // PFLUSHA / TC / RP writes
    void tlbFlushPage(u32 laddr);    // PFLUSH (An)

    // MC68030 logical I/D caches (MC68030UM section 6).  Each cache has 16
    // direct-mapped lines, four independently valid longwords per line.
    struct CacheLine030 {
        u32 tag = 0xFFFFFFFFu;        // logical A31..A8
        u8 fc = 0;                    // I$: FC2; D$: FC2..FC0
        u8 valid = 0;                 // one bit per longword
        std::array<u32, 4> data{};
    };
    u32 readCached030(u32 addr, int size, u32 fc, bool instruction);
    void writeCached030(u32 addr, u32 value, int size, u32 fc);
    void writeCacr030(u32 value);
    void clearCaches030();
    static u32 extractCached030(u32 word, u32 addr, int size);
    static u32 mergeCached030(u32 word, u32 addr, u32 value, int size);

    // Exception plumbing (frames built by CpuOps040 helpers).
    int exceptionFrame0(int vector, int cycles);
    int exceptionFrame2(int vector, u32 addr, int cycles);
    int doInterrupt(int level);

    IBus040& bus_;
    M68kCpuModel model_ = M68kCpuModel::M68040;
    u16 sr_ = 0x2700;
    int irqLevel_ = 0;
    u32 instrStart_ = 0;   // address of the currently executing instruction
    u16 ir_ = 0;           // currently executing opcode
    u32 pcRing_[128]{};    // recent instruction addresses (debug)
    int pcRingPos_ = 0;

    // Restart semantics: the '040 access-error model re-executes the faulting
    // instruction, so a fault must leave no committed register state behind.
    // The register file is snapshotted per instruction and restored on fault
    // (memory side effects stand, as they do through the real chip's restart).
    u32 snapD_[8]{}, snapA_[8]{};
    u16 snapSR_ = 0;

    // Extra clocks accumulated during EA evaluation (full-format extension
    // words, memory indirection); step() adds them to the handler's return.
    int eaExtra_ = 0;
    bool lastEaIndirect030_ = false; // and it went through a pointer in memory
    bool lastEaFull030_ = false; // last EA used a full extension-word format
    bool fpuUsed_ = false; // FSAVE pushes NULL until the FPU has executed something

    std::array<CacheLine030, 16> instructionCache030_{};
    std::array<CacheLine030, 16> dataCache030_{};
    CacheStats030 cacheStats030_{};

    // Overlap timing (setOverlapTiming030). One instruction's record: the
    // operation's head and tail from the tables, its effective-address
    // stage, and what its bus cycles turned out to be.
    struct Stage030 {
        bool present = false;
        bool plusOpHead = false;   // the tables' "n + op head"
        int head = 0;
        int tail = 0;              // as it came out: cache hit and wait states in
        int cycles = 0;            // the table's time, a cache hit's clock off
        int base = 0;              // the table's time as printed
        int penalty = 0;           // clocks its bus cycles took beyond two each
        int accesses = 0;          // operands read or written up to its end
        int words = 0;             // instruction words it took after the first
        bool operand = false;      // it reads an operand
        bool hit = false;          // which the data cache answered
        bool full = false;         // full extension-word format
    };
    void stage030(bool plusOpHead, int head, int tail, int cycles, int base, bool operand);
    int operandStage030(int head, int tail, int cycles);
    void flushFetch030();
    void noteAccess030();
    struct Split030 { int accesses = 0; };
    Split030 beginSplit030();
    void endSplit030(const Split030& split, bool write);
    int settleTiming030(int cycles);
    u16 fetchWord030(u32 at, u32 fc);
    int fetchLong030(FetchedLong030& into, u32 where, u32 fc);
    int fetchStage030(int head, int tail);
    u32 dataRead030(u32 addr, int size);
    void dataWrite030(u32 addr, u32 value, int size);
    bool overlapTiming030_ = false;
    int prevTail030_ = 0;          // what the last instruction left running
    int opHead030_ = 0;
    int fpuHead030_ = 0;           // clocks this one can run beside the coprocessor's last
    int fpuTail030_ = 0;           // and those it leaves the coprocessor at work
    bool fpuBeside030_ = false;    // it never waits for the last one
    int fpuTarget030_ = 0;         // the registers it writes, one bit each
    int fpuBusy030_ = 0;           // clocks the coprocessor still works
    int fpuResult030_ = 0;         // and the registers it will write then
    int opTail030_ = 0;
    Stage030 ea030_{};
    int readPenalty030_ = 0;       // clocks beyond two of the last operand read
    int writePenalty030_ = 0;      // and of the last operand write
    bool readHit030_ = false;      // the last operand read came from the data cache
    bool lastAccessWrite030_ = false;
    bool fetchedFromBus030_ = false;   // an instruction word needed a bus cycle
    static constexpr int kFetchWords030 = 12;
    int fetchCost030_[kFetchWords030]{};   // each word's bus cycle, 0 without one
    int fetchCount030_ = 0;
    int fetchPenalty030_ = 0;      // clocks beyond two of all those cycles
    int dataAccesses030_ = 0;
    int splitClocks030_ = 0;       // clocks operands across a long word's boundary took more
    int cachePieces030_ = 0;       // such an operand's pieces: from the data cache,
    int busPieces030_ = 0;         // from the bus,
    int piecePenalty030_ = 0;      // and the clocks beyond two of their cycles
    int accessPenalty030_[3]{};    // clocks beyond two up to each of the first
    int storeGaps030_ = 0;         // clocks a run of stores waits between them
    bool fetchLast030_ = false;    // the operation's own fetch follows its write
    int prevFetch030_ = 0;         // clocks a fetch runs past the last instruction
    bool flushed030_ = true;       // the next instruction does not follow on
    u32 fetchNext030_ = 0;
    FetchedLong030 fetched030_[2];
    int fetchWait030_ = 0;         // clocks a word not asked for ahead took
    bool refetch030_ = false;      // the instruction empties the pipe itself
    int searchClocks030_ = 0;      // table searches (11.7), start to end
    int searchPenalty030_ = 0;     // and what the board reported of them
    bool exception030_ = false;        // exception processing: nothing overlaps it

    // Software ATC: direct-mapped, tag = vpn | super, per-entry write and
    // modified bits so a write through a read-established entry re-walks to
    // set the descriptor's M bit, as hardware does.
    struct TlbEntry {
        u32 tag = 0xFFFFFFFFu;   // vpn<<1 | super
        u32 phys = 0;            // physical page base
        bool writable = false;
        bool modified = false;
        bool cacheInhibit = false;
        u8 pageShift = 12;       // 030 supports 256 B through 32 KiB pages
        u8 fc = 0;               // 030 ATC tag includes all three FC bits
    };
    static constexpr int kTlbSize = 256;   // power of two
    TlbEntry tlb_[kTlbSize];
    int tlbNext030_ = 0;                  // 22-entry fully associative ATC
    int tlbLastHit030_ = -1;              // most recent ATC hit (lookup hint)
    TlbEntry& atcEntryFor030(u32 tag, u32 fc);
};

} // namespace openmac
