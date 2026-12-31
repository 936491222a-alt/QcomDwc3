// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure, freestanding helpers for QcomDwc3 xHCI secondary interrupter dispatch,
// single-segment event-ring bounds validation, and diagnostic reader gating.
#pragma once
#include <stddef.h>
#include <stdint.h>

struct QcomDwc3IrqGate {
    static constexpr uint32_t kClosed = 1u << 31;
    static constexpr uint32_t kInFlightMask = 0x7fffffffu;

    volatile uint32_t state = kClosed;

    struct EnterGuard {
        QcomDwc3IrqGate *gate = nullptr;
        bool entered = false;

        explicit EnterGuard(QcomDwc3IrqGate &g) : gate(&g) {
            uint32_t cur = __atomic_load_n(&gate->state, __ATOMIC_ACQUIRE);
            for (;;) {
                if ((cur & kClosed) || ((cur & kInFlightMask) >= kInFlightMask)) return;
                if (__atomic_compare_exchange_n(&gate->state, &cur, cur + 1u, true,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    entered = true;
                    return;
                }
            }
        }
        EnterGuard(const EnterGuard &) = delete;
        EnterGuard &operator=(const EnterGuard &) = delete;
        ~EnterGuard() {
            if (entered && gate) __atomic_fetch_sub(&gate->state, 1u, __ATOMIC_RELEASE);
        }
    };

    template <typename WaitFn>
    void close(WaitFn &&waitFn) {
        __atomic_fetch_or(&state, kClosed, __ATOMIC_ACQ_REL);
        while ((__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kInFlightMask) != 0u) {
            waitFn();
        }
    }

    void open() {
        __atomic_fetch_and(&state, ~kClosed, __ATOMIC_RELEASE);
    }

    bool isClosed() const {
        return (__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kClosed) != 0u;
    }
};

struct QcomDwc3DiagGate {
    static constexpr uint32_t kTransitioning = 1u << 31;
    static constexpr uint32_t kHostClosed = 1u << 30;
    static constexpr uint32_t kReaderMask = 0x3fffffffu;

    volatile uint32_t state = kHostClosed;

    struct ReaderGuard {
        QcomDwc3DiagGate *gate = nullptr;
        bool held = false;
        bool coreReadable = false;
        bool hostReadable = false;

        explicit ReaderGuard(QcomDwc3DiagGate &g) : gate(&g) {
            uint32_t cur = __atomic_load_n(&gate->state, __ATOMIC_ACQUIRE);
            for (;;) {
                if ((cur & kTransitioning) || ((cur & kReaderMask) >= kReaderMask)) return;
                if (__atomic_compare_exchange_n(&gate->state, &cur, cur + 1u, true,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    held = true;
                    coreReadable = true;
                    hostReadable = ((cur & kHostClosed) == 0u);
                    return;
                }
            }
        }
        ReaderGuard(const ReaderGuard &) = delete;
        ReaderGuard &operator=(const ReaderGuard &) = delete;
        ~ReaderGuard() {
            if (held && gate) __atomic_fetch_sub(&gate->state, 1u, __ATOMIC_RELEASE);
        }
    };

    template <typename SleepFn>
    void close(uint32_t flags, SleepFn &&sleepFn) {
        __atomic_fetch_or(&state, flags, __ATOMIC_ACQ_REL);
        while ((__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kReaderMask) != 0u) {
            sleepFn();
        }
    }

    void clearFlags(uint32_t flags) {
        __atomic_fetch_and(&state, ~flags, __ATOMIC_RELEASE);
    }
};

// xHCI 1.2 Table 6-40: Event Ring Segment Base Address bits 5:0 are RsvdZ (64-byte aligned).
static inline bool qcom_dwc3_ring_validate_single_seg(uint32_t erstsz, uint64_t base,
                                                      uint32_t len, uint64_t erdp) {
    if (erstsz != 1u || !base || (base & 63ull) != 0ull || len < 16u || len > 4096u) {
        return false;
    }
    const uint64_t span = 16ull * static_cast<uint64_t>(len);
    const uint64_t maxU64 = ~0ull;
    if (base > maxU64 - (span - 1ull)) return false;
    return erdp >= base && (erdp - base) < span;
}

static inline uint32_t qcom_dwc3_ring_last_event_index(uint64_t base, uint32_t len,
                                                       uint64_t erdp) {
    const uint32_t idx = static_cast<uint32_t>((erdp - base) / 16ull);
    return idx ? (idx - 1u) : (len - 1u);
}

static inline void qcom_dwc3_ir1_scan_window(uint64_t base, uint32_t len,
                                             uint64_t prevErdp, uint64_t curErdp,
                                             uint32_t &outStartIdx, uint32_t &outSteps) {
    const uint32_t endIdx = static_cast<uint32_t>((curErdp - base) / 16ull);
    uint32_t steps = 1u;
    uint32_t startIdx = endIdx ? (endIdx - 1u) : (len - 1u);
    const uint64_t span = 16ull * static_cast<uint64_t>(len);
    if (prevErdp >= base && prevErdp - base < span) {
        const uint32_t prevIdx = static_cast<uint32_t>((prevErdp - base) / 16ull);
        const uint32_t delta = (endIdx + len - prevIdx) % len;
        steps = (delta > 0u) ? (delta > 16u ? 16u : delta) : (len < 16u ? len : 16u);
        startIdx = (endIdx + len - steps) % len;
    }
    outStartIdx = startIdx;
    outSteps = steps;
}

struct QcomDwc3IsoDrainResult {
    bool anyMoved;
    bool anyWork;
    bool regsActive;
    bool controllerUnavailable;
    uint32_t passes;
    uint64_t finalErdp;
};

// Callers must stop touching the controller for the remainder of the poll
// whenever either MMIO/role became inactive OR AppleUSBXHCI reported
// controllerUnavailable (_controllerState != 1).
static inline bool qcom_dwc3_service_secondary_should_continue(const QcomDwc3IsoDrainResult &r) {
    return r.regsActive && !r.controllerUnavailable;
}

// Bounded IR2 drain loop grounded in the macOS 26C5035r AppleUSBXHCI binary contract:
// - AppleUSBXHCI::isochronousFilterInterrupt(source) returns true ONLY when the controller
//   is inactive or unavailable (_controllerState != 1), and returns false on ALL active
//   paths (both idle and after draining IR2 events and setting _isoFlags bit 0 = scavenge).
// - When polled on the workloop thread, ml_at_interrupt_context() == 0 so the filter does
//   not call source->signalInterrupt() for normal completions; we must explicitly invoke
//   AppleUSBXHCI::isochronousInterrupt(source, 0) to drain deferred/scavenge work.
// - On active idle polls (_isoFlags == 0), isochronousInterrupt() is a ~15-instruction
//   no-op (zero MMIO, zero locks). Invoking it on pass 0 whenever the controller is available
//   ensures even a race-window exact full-ring wraparound (ERDP A -> A) or pre-existing
//   _isoFlags is never stranded un-scavenged.
// - Hardware pending state is tracked via ERDP.EHB (bit 3, matching
//   AppleUSBXHCIInterrupter::isEventPending) and IMAN.IP (bit 0). Movement in filter and
//   action is tracked separately so single-pass A -> B -> A wraparound cannot mask progress.
//   Note on anyWork semantics: anyWork reports observable hardware progress (ERDP delta or
//   pending bit cleared). On a race-window exact full-ring burst where pre/post EHB and IMAN
//   are both 0, pass 0 still invokes actionFn(0) to complete scavenge even if anyWork stays false.
// - Allows at most 1 consecutive no-ERDP-move retry when EHB/IMAN remains pending, and
//   never keeps fast-polling pinned if controllerUnavailable or a status bit sticks high
//   without clearing or moving ERDP.
template <typename FilterFn, typename ActionFn, typename ReadErdpFn,
          typename ImanPendingFn, typename RegsActiveFn>
static inline QcomDwc3IsoDrainResult qcom_dwc3_drain_iso_ring(uint64_t initialErdp,
                                                              FilterFn &&filterFn,
                                                              ActionFn &&actionFn,
                                                              ReadErdpFn &&readErdpFn,
                                                              ImanPendingFn &&imanPendingFn,
                                                              RegsActiveFn &&regsActiveFn,
                                                              uint32_t maxPasses = 16u) {
    uint64_t isoPassBefore = initialErdp;
    bool anyMoved = false;
    bool anyWork = false;
    uint32_t passes = 0u;
    uint32_t consecutiveNoMove = 0u;
    for (uint32_t pass = 0u; pass < maxPasses; ++pass) {
        if (!regsActiveFn()) {
            return {anyMoved, anyWork, false, false, passes, isoPassBefore};
        }
        const bool ehbBefore = (isoPassBefore & 0x8ull) != 0ull;
        const bool imanBefore = imanPendingFn();
        const bool hwPendingBefore = ehbBefore || imanBefore;

        const bool controllerUnavailable = filterFn();
        if (!regsActiveFn()) {
            return {anyMoved, anyWork, false, controllerUnavailable, passes, isoPassBefore};
        }
        if (controllerUnavailable) {
            return {anyMoved, anyWork, true, true, passes, isoPassBefore};
        }

        const uint64_t isoAfterFilter = readErdpFn();
        const bool movedInFilter = ((isoPassBefore ^ isoAfterFilter) & ~15ull) != 0ull;
        const bool clearedEhbInFilter = ehbBefore && ((isoAfterFilter & 0x8ull) == 0ull);

        uint64_t isoPassAfter = isoAfterFilter;
        bool movedInAction = false;
        if (pass == 0u || hwPendingBefore || movedInFilter) {
            actionFn(0);
            if (!regsActiveFn()) {
                return {anyMoved || movedInFilter,
                        anyWork || movedInFilter || clearedEhbInFilter,
                        false,
                        false,
                        passes + (movedInFilter ? 1u : 0u),
                        isoAfterFilter};
            }
            isoPassAfter = readErdpFn();
            movedInAction = ((isoAfterFilter ^ isoPassAfter) & ~15ull) != 0ull;
        }

        const bool passMoved = movedInFilter || movedInAction;
        if (passMoved) {
            anyMoved = true;
            ++passes;
            consecutiveNoMove = 0u;
        }

        const bool ehbAfter = (isoPassAfter & 0x8ull) != 0ull;
        const bool imanAfter = imanPendingFn();
        const bool hwPendingAfter = ehbAfter || imanAfter;
        const bool clearedPending = clearedEhbInFilter || (hwPendingBefore && !hwPendingAfter);
        if (passMoved || clearedPending) anyWork = true;
        isoPassBefore = isoPassAfter;

        if (!hwPendingAfter) break;
        if (!passMoved) {
            if (consecutiveNoMove >= 1u) break;
            ++consecutiveNoMove;
        }
    }
    return {anyMoved, anyWork, true, false, passes, isoPassBefore};
}
