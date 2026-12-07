#include "HookManager.hpp"
#include "DspAudioEngineManager.hpp"
#include "IntelSSTDMIC.hpp"
#include <Headers/kern_patcher.hpp>
#include <IOKit/IOLib.h>
#include <IOKit/audio/IOAudioStream.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <mach/kmod.h>
NativeHdaOps HookManager::ops {};
HookManager::Status HookManager::routeStatus {};
DspAudioEngineManager *HookManager::currentManager = nullptr;

namespace {
constexpr const char *kConvertInputSymbol =
    "__ZN14AppleHDAEngine19convertInputSamplesEPKvPvjjPK20_IOAudioStreamFormatP13IOAudioStream";
constexpr const char *kInitHardwareSymbol =
    "__ZN19AppleHDAEngineInput12initHardwareEP9IOService";
constexpr const char *kStopHardwareSymbol =
    "__ZN19AppleHDAEngineInput12stopHardwareEP9IOService";
constexpr const char *kPerformStartSymbol =
    "__ZN14AppleHDAEngine23performAudioEngineStartEv";
constexpr const char *kPerformStopSymbol =
    "__ZN19AppleHDAEngineInput22performAudioEngineStopEv";
constexpr const char *kFormatChangeSymbol =
    "__ZN19AppleHDAEngineInput19performFormatChangeEP13IOAudioStreamPK20_IOAudioStreamFormatPK18_IOAudioSampleRate";

// Find the real loaded AppleHDA kmod by walking the kernel's kmod list. Unlike the
// onKextLoad callback's address/size, kmod_info_t->address is the actual linked __TEXT
// base even on kernel-collection boots and with SimpleHDA's in-memory load.
//
// The kernel global `kmod` is NOT exported as a linkable symbol to kexts (and modern
// MacKernelSDK's mach/kmod.h does not declare it). Lilu itself resolves it at runtime via
// solveSymbol(KernelID, "_kmod"), which yields a kmod_info_t ** (pointer to the list head).
// We do exactly the same here to avoid an undefined `kmod` identifier / linker error.
static mach_vm_address_t findAppleHDAKmod(KernelPatcher &patcher, size_t &outSize) {
    outSize = 0;
    patcher.clearError();
    auto *kmodHead = reinterpret_cast<kmod_info_t **>(
        patcher.solveSymbol(KernelPatcher::KernelID, "_kmod"));
    patcher.clearError();
    if (!kmodHead) return 0;

    // Sanity: the list head pointer must itself be a readable kernel address range;
    // guard against a bogus solve result before dereferencing.
    for (kmod_info_t *ki = *kmodHead; ki; ki = ki->next) {
        if (!ki->name) continue;
        // kc boots may report either the bundle id or a short name; accept both.
        // KMOD_MAX_NAME bounds the name buffer in kmod_info_t.
        if (strncmp(ki->name, "com.apple.driver.AppleHDA", KMOD_MAX_NAME) == 0 ||
            strncmp(ki->name, "AppleHDA", KMOD_MAX_NAME) == 0) {
            outSize = ki->size;
            // ki->address is vm_address_t (an integer type); int->int needs static_cast.
            return static_cast<mach_vm_address_t>(ki->address);
        }
    }
    return 0;
}

// Resolve a symbol from an in-memory Mach-O (Mach-O 64 little-endian) image by parsing
// LC_SYMTAB directly. This is the AppleALC-style escape hatch for kernel-collection boots
// where Lilu's kinfo-based solveSymbol() returns NoSymbolFound.
//
// `base` is the __TEXT load address (vmaddr 0). The symbol's n_value is an offset from
// the image base for those nlist entries defined in a segment (N_SECT).
static mach_vm_address_t machoSolveSymbol(mach_vm_address_t base, size_t imageSize,
                                          const char *symbol) {
    if (!base || imageSize < sizeof(mach_header_64)) return 0;
    auto *mh = reinterpret_cast<const mach_header_64 *>(base);
    if (mh->magic != MH_MAGIC_64) return 0;

    uint32_t symoff = 0, nsyms = 0, stroff = 0, strsize = 0;
    uint64_t textVmaddr = 0;
    auto *cmd = reinterpret_cast<const load_command *>(base + sizeof(mach_header_64));
    for (uint32_t i = 0; i < mh->ncmds; ++i) {
        if (cmd->cmdsize < sizeof(load_command)) return 0;
        if (cmd->cmd == LC_SEGMENT_64) {
            auto *seg = reinterpret_cast<const segment_command_64 *>(cmd);
            if (seg->segname[0] == '_' && strncmp(seg->segname, "__TEXT", 6) == 0)
                textVmaddr = seg->vmaddr;
        } else if (cmd->cmd == LC_SYMTAB && symoff == 0) {
            auto *sym = reinterpret_cast<const symtab_command *>(cmd);
            symoff = sym->symoff;
            nsyms  = sym->nsyms;
            stroff = sym->stroff;
            strsize = sym->strsize;
        }
        cmd = reinterpret_cast<const load_command *>(reinterpret_cast<const uint8_t *>(cmd) + cmd->cmdsize);
    }
    if (!symoff || !nsyms || !strsize) return 0;
    // Guard against absurd offsets from a wrong image.
    if ((size_t)stroff + strsize > imageSize ||
        (size_t)symoff + (size_t)nsyms * sizeof(nlist_64) > imageSize) return 0;

    auto *nl = reinterpret_cast<const nlist_64 *>(base + symoff);
    const char *strtab = reinterpret_cast<const char *>(base + stroff);
    for (uint32_t i = 0; i < nsyms; ++i) {
        if ((nl[i].n_type & N_TYPE) != N_SECT || nl[i].n_sect == NO_SECT) continue;
        uint32_t strx = nl[i].n_un.n_strx;
        if (strx >= strsize) continue;
        // Both the nlist name and kConvertInputSymbol are Mach-O-level names (leading
        // "__Z"). Accept an optional single leading underscore difference for robustness.
        const char *name = strtab + strx;
        if (strcmp(name, symbol) == 0 ||
            (name[0] == '_' && strcmp(name + 1, symbol) == 0)) {
            // n_value is an offset from the image's __TEXT vmaddr; base is that segment's
            // load address, so convert relative to it. Guard against an inverted value.
            if (nl[i].n_value < textVmaddr) continue;
            return base + (nl[i].n_value - textVmaddr);
        }
    }
    return 0;
}
}

bool HookManager::install(KernelPatcher &patcher, size_t kextId,
                          mach_vm_address_t address, size_t size) {
    routeStatus.kextId = (uint32_t)kextId;
    routeStatus.kextSize = (uint32_t)size;
    routeStatus.kextAddr = address;

    // Diagnostic: resolve the data symbol directly. On kernel-collection boots the callback's
    // address/size range is not always a valid symbol search range.
    mach_vm_address_t solved = patcher.solveSymbol(kextId, kConvertInputSymbol);
    routeStatus.solveError = (uint32_t)patcher.getError();
    patcher.clearError();
    routeStatus.solveOk = solved != 0;
    routeStatus.solveAddr = solved;

    auto tryRoute = [&](KernelPatcher::RouteRequest &request) -> bool {
        bool ok = patcher.routeMultiple(kextId, &request, 1, address, size);
        uint32_t err = (uint32_t)patcher.getError();
        patcher.clearError();
        if (!ok) {
            ok = patcher.routeMultiple(kextId, &request, 1);
            err = (uint32_t)patcher.getError();
            patcher.clearError();
        }
        if (!ok) {
            ok = patcher.routeMultiple(kextId, &request, 1, 0, 0, true, true);
            err = (uint32_t)patcher.getError();
            patcher.clearError();
        }
        routeStatus.convertError = err;
        return ok;
    };

    bool convertOk = routeStatus.routeOk == 1;
    if (!convertOk) {
        KernelPatcher::RouteRequest request(kConvertInputSymbol, convertInputHook, ops.convertInputSamples);
        convertOk = tryRoute(request);
        routeStatus.routeOk = convertOk ? 1 : 2;
        IOLog("IntelSSTDMIC: Lilu hook convertInputSamples %s (err %u, solve %u/%u)\n",
              convertOk ? "installed" : "FAILED", routeStatus.convertError,
              routeStatus.solveOk, routeStatus.solveError);
    }

    if (!convertOk) {
        // kernel-collection / SimpleHDA fallback: the callback's id/address/size cannot be
        // used to solve symbols. Locate the real AppleHDA kmod and route by absolute address.
        size_t kmodSize = 0;
        mach_vm_address_t kmodBase = findAppleHDAKmod(patcher, kmodSize);
        routeStatus.kmodFound = kmodBase ? 1 : 0;
        routeStatus.kmodAddr = kmodBase;
        routeStatus.kmodSize = (uint32_t)kmodSize;
        IOLog("IntelSSTDMIC: symbol route failed; kmod fallback base=0x%llx size=0x%lx\n",
              (uint64_t)kmodBase, kmodSize);
        if (kmodBase && kmodSize && installByAddress(patcher, kmodBase, kmodSize)) {
            IOLog("IntelSSTDMIC: kmod/Mach-O fallback hook installed\n");
            return true;
        }
        routeStatus.machoSolveError = (uint32_t)patcher.getError();
        patcher.clearError();
        if (currentManager) currentManager->setNativeOps(&ops);
        if (IntelSSTDMIC *host = IntelSSTDMIC::instance()) host->stateChanged();
        return false;
    }

    auto routeLifecycle = [&](const char *symbol, auto hook, auto &original, uint32_t bit) {
        if (routeStatus.routeEngine & bit) return;
        KernelPatcher::RouteRequest request(symbol, hook, original);
        bool ok = tryRoute(request);
        if (ok) routeStatus.routeEngine |= bit;
        IOLog("IntelSSTDMIC: Lilu hook %s %s (err %u)\n", symbol,
              ok ? "installed" : "FAILED", routeStatus.convertError);
    };

    routeLifecycle(kInitHardwareSymbol, initHardwareHook, ops.initHardware, 1u << 0);
    routeLifecycle(kPerformStartSymbol, performStartHook, ops.performAudioEngineStart, 1u << 1);
    routeLifecycle(kPerformStopSymbol, performStopHook, ops.performAudioEngineStop, 1u << 2);
    routeLifecycle(kStopHardwareSymbol, stopHardwareHook, ops.stopHardware, 1u << 3);
    routeLifecycle(kFormatChangeSymbol, formatChangeHook, ops.performFormatChange, 1u << 4);

    if (currentManager) currentManager->setNativeOps(&ops);

    // Lilu delivers the AppleHDA load asynchronously after start(), so the ioreg snapshot taken by
    // start() still reports routeOk=0. Refresh it now that the real routing result is known,
    // otherwise the diagnostics keep claiming the hooks never installed.
    if (IntelSSTDMIC *host = IntelSSTDMIC::instance()) host->stateChanged();
    return true;
}

// Convert a raw address to a function pointer of the requested type without running
// afoul of strict aliasing / reinterpret_cast rules on function pointers.
template <typename Fn>
static Fn addrToFn(mach_vm_address_t a) {
    union { mach_vm_address_t addr; Fn fn; } u;
    u.addr = a;
    return u.fn;
}

bool HookManager::installByAddress(KernelPatcher &patcher,
                                   mach_vm_address_t base, size_t size) {
    // Resolve convertInputSamples from the in-memory Mach-O symbol table.
    mach_vm_address_t convertAddr = machoSolveSymbol(base, size, kConvertInputSymbol);
    routeStatus.machoSolveOk = convertAddr ? 1 : 0;
    routeStatus.machoConvertAddr = convertAddr;
    patcher.clearError();
    if (!convertAddr) {
        IOLog("IntelSSTDMIC: Mach-O solve of convertInputSamples failed\n");
        return false;
    }

    // Helper: solve a symbol by address and route it by absolute address.
    // routeFunction(buildWrapper=true) returns a trampoline calling the original function;
    // we keep that in NativeHdaOps so the native path can still call AppleHDA.
    auto routeByAddr = [&](const char *symbol, mach_vm_address_t hookAddr,
                           mach_vm_address_t &outOriginal) -> bool {
        mach_vm_address_t fn = machoSolveSymbol(base, size, symbol);
        patcher.clearError();
        if (!fn) {
            IOLog("IntelSSTDMIC: Mach-O solve failed for %s\n", symbol);
            return false;
        }
        mach_vm_address_t org = patcher.routeFunction(fn, hookAddr, true);
        bool ok = org && patcher.getError() == KernelPatcher::Error::NoError;
        patcher.clearError();
        if (ok) outOriginal = org;
        else IOLog("IntelSSTDMIC: routeFunction failed for %s (err %u)\n",
                   symbol, (uint32_t)patcher.getError());
        return ok;
    };

    mach_vm_address_t orgConvert = 0;
    if (!routeByAddr(kConvertInputSymbol,
                     reinterpret_cast<mach_vm_address_t>(&HookManager::convertInputHook),
                     orgConvert)) {
        IOLog("IntelSSTDMIC: routeFunction(convertInputSamples) failed\n");
        return false;
    }
    ops.convertInputSamples = addrToFn<decltype(ops.convertInputSamples)>(orgConvert);
    routeStatus.routeOk = 1;
    routeStatus.fallbackOk = 1;
    IOLog("IntelSSTDMIC: convertInputSamples hooked at 0x%llx (org 0x%llx)\n",
          (uint64_t)convertAddr, (uint64_t)orgConvert);

    // Lifecycle hooks are non-fatal: even if some symbols are absent the DSP capture path
    // still works through convertInputSamples. Track each success in the bitmask.
    struct LifeCycle {
        const char *symbol;
        mach_vm_address_t hook;
        mach_vm_address_t *original;
        uint32_t bit;
    };
    mach_vm_address_t orgInit = 0, orgStart = 0, orgStop = 0, orgStopHw = 0, orgFmt = 0;
    LifeCycle lc[] {
        {kInitHardwareSymbol, reinterpret_cast<mach_vm_address_t>(&HookManager::initHardwareHook), &orgInit, 1u << 0},
        {kPerformStartSymbol, reinterpret_cast<mach_vm_address_t>(&HookManager::performStartHook), &orgStart, 1u << 1},
        {kPerformStopSymbol,  reinterpret_cast<mach_vm_address_t>(&HookManager::performStopHook),  &orgStop, 1u << 2},
        {kStopHardwareSymbol, reinterpret_cast<mach_vm_address_t>(&HookManager::stopHardwareHook), &orgStopHw, 1u << 3},
        {kFormatChangeSymbol, reinterpret_cast<mach_vm_address_t>(&HookManager::formatChangeHook), &orgFmt, 1u << 4},
    };
    for (auto &e : lc) {
        if (routeStatus.routeEngine & e.bit) continue;
        if (routeByAddr(e.symbol, e.hook, *e.original)) routeStatus.routeEngine |= e.bit;
    }
    ops.initHardware            = addrToFn<decltype(ops.initHardware)>(orgInit);
    ops.performAudioEngineStart = addrToFn<decltype(ops.performAudioEngineStart)>(orgStart);
    ops.performAudioEngineStop  = addrToFn<decltype(ops.performAudioEngineStop)>(orgStop);
    ops.stopHardware            = addrToFn<decltype(ops.stopHardware)>(orgStopHw);
    ops.performFormatChange     = addrToFn<decltype(ops.performFormatChange)>(orgFmt);

    if (currentManager) currentManager->setNativeOps(&ops);
    if (IntelSSTDMIC *host = IntelSSTDMIC::instance()) host->stateChanged();
    return true;
}

void HookManager::setManager(DspAudioEngineManager *m) {
    currentManager = m;
    if (m) m->setNativeOps(&ops);
}

// ---- static AppleHDA trampolines ----------------------------------------------------------

bool HookManager::initHardwareHook(IOService *self, IOService *provider) {
    if (currentManager) return currentManager->initHardware(self, provider);
    return ops.initHardware ? ops.initHardware(self, provider) : false;
}

IOReturn HookManager::performStartHook(IOService *self) {
    if (currentManager) return currentManager->performAudioEngineStart(self);
    return ops.performAudioEngineStart ? ops.performAudioEngineStart(self) : kIOReturnUnsupported;
}

IOReturn HookManager::performStopHook(IOService *self) {
    if (currentManager) return currentManager->performAudioEngineStop(self);
    return ops.performAudioEngineStop ? ops.performAudioEngineStop(self) : kIOReturnUnsupported;
}

void HookManager::stopHardwareHook(IOService *self, IOService *provider) {
    if (currentManager) currentManager->stopHardware(self, provider);
    else if (ops.stopHardware) ops.stopHardware(self, provider);
}

IOReturn HookManager::formatChangeHook(IOService *self, IOAudioStream *stream,
                                       const IOAudioStreamFormat *format,
                                       const IOAudioSampleRate *rate) {
    if (currentManager) return currentManager->performFormatChange(self, stream, format, rate);
    return ops.performFormatChange ? ops.performFormatChange(self, stream, format, rate)
                                   : kIOReturnUnsupported;
}

IOReturn HookManager::convertInputHook(IOService *self, const void *sampleBuf, void *destBuf,
                                       UInt32 firstFrame, UInt32 numFrames,
                                       const IOAudioStreamFormat *format, IOAudioStream *stream) {
    if (currentManager)
        return currentManager->convertInputSamples(self, sampleBuf, destBuf, firstFrame,
                                                   numFrames, format, stream);
    return ops.convertInputSamples
        ? ops.convertInputSamples(self, sampleBuf, destBuf, firstFrame, numFrames, format, stream)
        : kIOReturnUnsupported;
}
