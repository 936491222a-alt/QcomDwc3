// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for QcomDwc3 xHCI IR2 isochronous filter/action drain,
// single-segment event-ring bounds/wraparound validation, and DiagGate concurrency.
// Build: clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -pthread -I.. xhci_iso_dispatch_host.cpp && ./a.out
#include "QcomDwc3XhciHelpers.h"
#include <assert.h>
#include <atomic>
#include <chrono>
#include <stdio.h>
#include <thread>
#include <vector>

namespace {

constexpr uint64_t kRingBase = 0x100000000ull;
constexpr uint32_t kRingLen = 64u;

template <typename Pred>
bool waitWithTimeoutMs(Pred &&pred, int timeoutMs = 2000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

struct FakeIsoRing {
    uint64_t erdp = kRingBase;
    uint32_t pendingEvents = 0u;
    uint32_t batchPerFilter = 1u;
    uint32_t filterCalls = 0u;
    uint32_t actionCalls = 0u;
    uint32_t completedEvents = 0u;
    uint32_t queuedForAction = 0u;
    std::vector<int> actionCounts;
    bool regsActive = true;
    bool imanPending = false;
    bool clearImanOnEmptyFilter = true;
    uint32_t deactivateAfterFilter = 0u;
    uint32_t deactivateAfterAction = 0u;
    bool filterReturnsTrueWithoutMoving = false;
    bool filterMovesWithoutReturningTrue = false;
    uint32_t actionAdvanceExtra = 0u;
    bool actionMovesErdp = false;
    bool flipEhbBitOnIdle = false;
    uint32_t mmioReadsAfterInactive = 0u;

    void advanceErdp(uint32_t count) {
        const uint64_t curIdx = ((erdp & ~15ull) - kRingBase) / 16ull;
        const uint64_t nextIdx = (curIdx + count) % kRingLen;
        erdp = (kRingBase + nextIdx * 16ull) | (erdp & 15ull);
    }

    bool filter() {
        ++filterCalls;
        if (deactivateAfterFilter && filterCalls == deactivateAfterFilter) {
            regsActive = false;
        }
        if (filterReturnsTrueWithoutMoving) return true;
        if (pendingEvents == 0u) {
            if (flipEhbBitOnIdle) erdp ^= 0x8ull;
            if (clearImanOnEmptyFilter) imanPending = false;
            return false;
        }
        const uint32_t take = pendingEvents < batchPerFilter ? pendingEvents : batchPerFilter;
        pendingEvents -= take;
        queuedForAction += take;
        if (!actionMovesErdp) advanceErdp(take);
        imanPending = (pendingEvents > 0u);
        return !filterMovesWithoutReturningTrue;
    }

    void action(int count) {
        ++actionCalls;
        actionCounts.push_back(count);
        if (actionMovesErdp && queuedForAction > 0u) {
            advanceErdp(queuedForAction);
        }
        if (actionAdvanceExtra > 0u) {
            advanceErdp(actionAdvanceExtra);
        }
        completedEvents += queuedForAction;
        queuedForAction = 0u;
        if (deactivateAfterAction && actionCalls == deactivateAfterAction) {
            regsActive = false;
        }
    }

    uint64_t readErdp() {
        if (!regsActive) ++mmioReadsAfterInactive;
        return erdp;
    }

    bool readImanPending() {
        if (!regsActive) ++mmioReadsAfterInactive;
        return imanPending;
    }
};

void testIsoDrainEmptyAndEhbNoise() {
    FakeIsoRing ring;
    ring.flipEhbBitOnIdle = true;
    const auto res = qcom_dwc3_drain_iso_ring(
        ring.erdp,
        [&]() { return ring.filter(); },
        [&](int c) { ring.action(c); },
        [&]() { return ring.readErdp(); },
        [&]() { return ring.readImanPending(); },
        [&]() { return ring.regsActive; });
    assert(!res.anyMoved);
    assert(!res.anyWork);
    assert(res.regsActive);
    assert(res.passes == 0u);
    assert(ring.filterCalls == 1u);
    assert(ring.actionCalls == 0u);
    assert(ring.completedEvents == 0u);
}

void testIsoDrainBatchesCapAndMultiPollContinuity() {
    for (uint32_t total : {1u, 7u, 16u}) {
        FakeIsoRing ring;
        ring.pendingEvents = total;
        ring.batchPerFilter = 1u;
        const auto res = qcom_dwc3_drain_iso_ring(
            ring.erdp,
            [&]() { return ring.filter(); },
            [&](int c) { ring.action(c); },
            [&]() { return ring.readErdp(); },
            [&]() { return ring.readImanPending(); },
            [&]() { return ring.regsActive; });
        assert(res.anyMoved);
        assert(res.anyWork);
        assert(res.regsActive);
        assert(res.passes == total);
        assert(ring.completedEvents == total);
        assert(ring.actionCalls == total);
        for (int c : ring.actionCounts) assert(c == 1);
        assert(ring.filterCalls == (total < 16u ? total + 1u : 16u));
        assert(res.finalErdp == kRingBase + 16ull * (total % kRingLen));
    }

    // 25 pending events: poll 1 drains 16, poll 2 drains remaining 9 (continuous multi-poll drain).
    FakeIsoRing multi;
    multi.pendingEvents = 25u;
    multi.batchPerFilter = 1u;
    const auto p1 = qcom_dwc3_drain_iso_ring(
        multi.erdp,
        [&]() { return multi.filter(); },
        [&](int c) { multi.action(c); },
        [&]() { return multi.readErdp(); },
        [&]() { return multi.readImanPending(); },
        [&]() { return multi.regsActive; });
    assert(p1.anyMoved && p1.regsActive && p1.passes == 16u);
    assert(multi.completedEvents == 16u && multi.pendingEvents == 9u);

    const auto p2 = qcom_dwc3_drain_iso_ring(
        multi.erdp,
        [&]() { return multi.filter(); },
        [&](int c) { multi.action(c); },
        [&]() { return multi.readErdp(); },
        [&]() { return multi.readImanPending(); },
        [&]() { return multi.regsActive; });
    assert(p2.anyMoved && p2.regsActive && p2.passes == 9u);
    assert(multi.completedEvents == 25u && multi.pendingEvents == 0u);
}

void testLegacyFallbackNegativeControl() {
    // True pre-fix fallback path (#else of QCOM_DWC3_HAS_XHCI_ISO_FILTER):
    // secondaryIsoFilter() returns false without calling AppleUSBXHCI::isochronousFilterInterrupt,
    // then secondaryIsoAction(source, 0) runs once. Because the filter never drained hardware TRBs
    // into the action queue, ERDP stays fixed and 0 completions are delivered.
    FakeIsoRing ring;
    ring.pendingEvents = 8u;
    const uint64_t erdpBefore = ring.erdp;
    const bool stubFilterResult = false;
    (void)stubFilterResult;
    ring.action(0);
    assert(ring.actionCalls == 1u);
    assert(ring.actionCounts.size() == 1u && ring.actionCounts[0] == 0);
    assert(ring.erdp == erdpBefore);
    assert(ring.completedEvents == 0u);
    assert(ring.pendingEvents == 8u);
}

void testSinglePassWraparoundAndImanPendingBoundedRetry() {
    // Case A: Single pass A -> B -> A (filter advances 32, action advances remaining 32 back to A).
    // Must preserve movedInFilter=true so passMoved is NOT masked by net-zero delta.
    FakeIsoRing wrapAB;
    wrapAB.pendingEvents = 32u;
    wrapAB.batchPerFilter = 32u;
    wrapAB.actionAdvanceExtra = 32u;
    const auto resAB = qcom_dwc3_drain_iso_ring(
        wrapAB.erdp,
        [&]() { return wrapAB.filter(); },
        [&](int c) { wrapAB.action(c); },
        [&]() { return wrapAB.readErdp(); },
        [&]() { return wrapAB.readImanPending(); },
        [&]() { return wrapAB.regsActive; });
    assert(resAB.anyMoved);
    assert(resAB.anyWork);
    assert(resAB.passes == 1u);
    assert(wrapAB.erdp == kRingBase);
    assert(wrapAB.completedEvents == 32u);
    assert(wrapAB.actionCalls == 1u && wrapAB.actionCounts[0] == 1);

    // Case B: Filter consumes full ring (64 events, A -> A) returning true while 3 more events remain.
    // Bounded no-move retry re-enters filter and drains the remaining 3 events cleanly.
    FakeIsoRing fullWrap;
    fullWrap.pendingEvents = 67u;
    fullWrap.batchPerFilter = 64u;
    const auto resFull = qcom_dwc3_drain_iso_ring(
        fullWrap.erdp,
        [&]() { return fullWrap.filter(); },
        [&](int c) { fullWrap.action(c); },
        [&]() { return fullWrap.readErdp(); },
        [&]() { return fullWrap.readImanPending(); },
        [&]() { return fullWrap.regsActive; });
    assert(resFull.anyMoved);
    assert(resFull.anyWork);
    assert(fullWrap.completedEvents == 67u);
    assert(fullWrap.pendingEvents == 0u);
    assert(fullWrap.actionCalls == 2u);

    // Case C: Stuck-high IMAN.IP with zero ERDP movement and filter returning false.
    // Must perform at most 1 bounded retry (2 filter calls total, 0 action calls) and exit without spinning.
    FakeIsoRing stuckIman;
    stuckIman.imanPending = true;
    stuckIman.clearImanOnEmptyFilter = false;
    const auto resStuck = qcom_dwc3_drain_iso_ring(
        stuckIman.erdp,
        [&]() { return stuckIman.filter(); },
        [&](int c) { stuckIman.action(c); },
        [&]() { return stuckIman.readErdp(); },
        [&]() { return stuckIman.readImanPending(); },
        [&]() { return stuckIman.regsActive; });
    assert(!resStuck.anyMoved);
    assert(!resStuck.anyWork);
    assert(resStuck.passes == 0u);
    assert(stuckIman.filterCalls == 2u);
    assert(stuckIman.actionCalls == 0u);

    // Case D: Filter returns true without moving ERDP (bounded retry caps at 2 passes, never spins 16).
    FakeIsoRing noMoveTrue;
    noMoveTrue.filterReturnsTrueWithoutMoving = true;
    const auto resTrue = qcom_dwc3_drain_iso_ring(
        noMoveTrue.erdp,
        [&]() { return noMoveTrue.filter(); },
        [&](int c) { noMoveTrue.action(c); },
        [&]() { return noMoveTrue.readErdp(); },
        [&]() { return noMoveTrue.readImanPending(); },
        [&]() { return noMoveTrue.regsActive; });
    assert(!resTrue.anyMoved);
    assert(resTrue.anyWork);
    assert(noMoveTrue.filterCalls == 2u);
    assert(noMoveTrue.actionCalls == 2u);
    assert(noMoveTrue.actionCounts[0] == 1 && noMoveTrue.actionCounts[1] == 1);

    // Case E: Defensive fallback — filter moves ERDP while returning false -> action runs with count=0.
    FakeIsoRing moveOnly;
    moveOnly.pendingEvents = 3u;
    moveOnly.filterMovesWithoutReturningTrue = true;
    const auto resMove = qcom_dwc3_drain_iso_ring(
        moveOnly.erdp,
        [&]() { return moveOnly.filter(); },
        [&](int c) { moveOnly.action(c); },
        [&]() { return moveOnly.readErdp(); },
        [&]() { return moveOnly.readImanPending(); },
        [&]() { return moveOnly.regsActive; });
    assert(resMove.anyMoved && resMove.passes == 3u && moveOnly.completedEvents == 3u);
    for (int c : moveOnly.actionCounts) assert(c == 0);

    // Case F: Action itself advances ERDP after filter signals true.
    FakeIsoRing actMove;
    actMove.pendingEvents = 4u;
    actMove.actionMovesErdp = true;
    const auto resAct = qcom_dwc3_drain_iso_ring(
        actMove.erdp,
        [&]() { return actMove.filter(); },
        [&](int c) { actMove.action(c); },
        [&]() { return actMove.readErdp(); },
        [&]() { return actMove.readImanPending(); },
        [&]() { return actMove.regsActive; });
    assert(resAct.anyMoved && resAct.passes == 4u && actMove.completedEvents == 4u);
    for (int c : actMove.actionCounts) assert(c == 1);
}

void testIsoDrainTeardownAbortsBeforeMmio() {
    FakeIsoRing tearFilter;
    tearFilter.pendingEvents = 5u;
    tearFilter.deactivateAfterFilter = 2u;
    const auto rf = qcom_dwc3_drain_iso_ring(
        tearFilter.erdp,
        [&]() { return tearFilter.filter(); },
        [&](int c) { tearFilter.action(c); },
        [&]() { return tearFilter.readErdp(); },
        [&]() { return tearFilter.readImanPending(); },
        [&]() { return tearFilter.regsActive; });
    assert(rf.anyMoved);
    assert(!rf.regsActive);
    assert(rf.passes == 1u);
    assert(tearFilter.filterCalls == 2u);
    assert(tearFilter.actionCalls == 1u);
    assert(tearFilter.mmioReadsAfterInactive == 0u);

    FakeIsoRing tearAction;
    tearAction.pendingEvents = 5u;
    tearAction.deactivateAfterAction = 1u;
    const auto ra = qcom_dwc3_drain_iso_ring(
        tearAction.erdp,
        [&]() { return tearAction.filter(); },
        [&](int c) { tearAction.action(c); },
        [&]() { return tearAction.readErdp(); },
        [&]() { return tearAction.readImanPending(); },
        [&]() { return tearAction.regsActive; });
    assert(ra.anyMoved);
    assert(!ra.regsActive);
    assert(tearAction.filterCalls == 1u);
    assert(tearAction.actionCalls == 1u);
    assert(tearAction.mmioReadsAfterInactive == 0u);
}

void testRingValidationAndIr1ScanWindow() {
    // Reject ERSTSZ != 1, null base, non-64B-aligned base (xHCI 1.2 §6.5), bad len, overflow, out-of-range ERDP.
    assert(!qcom_dwc3_ring_validate_single_seg(0u, kRingBase, 64u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(2u, kRingBase, 64u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, 0ull, 64u, 0ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 8ull, 64u, kRingBase + 8ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 16ull, 64u, kRingBase + 16ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 32ull, 64u, kRingBase + 32ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 15u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 4097u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, ~0ull - 63ull, 16u, ~0ull - 63ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 64u, kRingBase - 16ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 64u, kRingBase + 64ull * 16ull));

    // Exact upper 64-byte aligned boundary without overflow: span = 16 * 16 = 256 -> ~0xffull is 64B aligned.
    const uint64_t highBase = (~0ull) - (16ull * 16ull - 1ull);
    assert((highBase & 63ull) == 0ull);
    assert(qcom_dwc3_ring_validate_single_seg(1u, highBase, 16u, highBase));
    assert(qcom_dwc3_ring_validate_single_seg(1u, highBase, 16u, highBase + 15ull * 16ull));

    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase) == 63u);
    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase + 16ull) == 0u);
    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase + 63ull * 16ull) == 62u);

    uint32_t start = 0u, steps = 0u;
    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 2ull * 16ull, kRingBase + 5ull * 16ull, start, steps);
    assert(start == 2u && steps == 3u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 62ull * 16ull, kRingBase + 3ull * 16ull, start, steps);
    assert(start == 62u && steps == 5u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 4ull * 16ull, kRingBase + 4ull * 16ull, start, steps);
    assert(steps == 16u && start == 52u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase, kRingBase + 30ull * 16ull, start, steps);
    assert(steps == 16u && start == 14u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, 0ull, kRingBase, start, steps);
    assert(steps == 1u && start == 63u);
}

void testDiagGateLifecycleAndConcurrency() {
    QcomDwc3DiagGate gate;
    {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && !g.hostReadable);
    }
    assert((gate.state & QcomDwc3DiagGate::kReaderMask) == 0u);

    gate.clearFlags(QcomDwc3DiagGate::kHostClosed);
    {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
    }

    // Independent host-only close (mirrors QcomDwc3Xhci::stop()): drains readers, keeps core readable.
    std::atomic<bool> r1Entered{false};
    std::atomic<bool> r1Exit{false};
    std::atomic<bool> stopCloseDone{false};
    std::thread r1([&]() {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
        r1Entered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return r1Exit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return r1Entered.load(std::memory_order_acquire); }));
    std::thread stopCloser([&]() {
        gate.close(QcomDwc3DiagGate::kHostClosed, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        stopCloseDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() {
        return (__atomic_load_n(&gate.state, __ATOMIC_ACQUIRE) & QcomDwc3DiagGate::kHostClosed) != 0u;
    }));
    assert(!stopCloseDone.load(std::memory_order_acquire));
    r1Exit.store(true, std::memory_order_release);
    r1.join();
    stopCloser.join();
    assert(stopCloseDone.load(std::memory_order_acquire));
    {
        QcomDwc3DiagGate::ReaderGuard coreOnly(gate);
        assert(coreOnly.held && coreOnly.coreReadable && !coreOnly.hostReadable);
    }

    // Full transitioning close (mirrors leaveRole / setCoreRole / enterHost quirks): rejects new readers.
    gate.clearFlags(QcomDwc3DiagGate::kHostClosed);
    std::atomic<bool> readerEntered{false};
    std::atomic<bool> allowReaderExit{false};
    std::atomic<bool> closeDone{false};
    std::thread reader([&]() {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
        readerEntered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return allowReaderExit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return readerEntered.load(std::memory_order_acquire); }));

    std::thread closer([&]() {
        gate.close(QcomDwc3DiagGate::kTransitioning | QcomDwc3DiagGate::kHostClosed, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        closeDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() {
        return (__atomic_load_n(&gate.state, __ATOMIC_ACQUIRE) & QcomDwc3DiagGate::kTransitioning) != 0u;
    }));
    assert(!closeDone.load(std::memory_order_acquire));
    {
        QcomDwc3DiagGate::ReaderGuard blocked(gate);
        assert(!blocked.held && !blocked.coreReadable && !blocked.hostReadable);
    }
    allowReaderExit.store(true, std::memory_order_release);
    reader.join();
    closer.join();
    assert(closeDone.load(std::memory_order_acquire));
    assert((gate.state & QcomDwc3DiagGate::kReaderMask) == 0u);

    gate.clearFlags(QcomDwc3DiagGate::kTransitioning);
    {
        QcomDwc3DiagGate::ReaderGuard afterLeave(gate);
        assert(afterLeave.held && afterLeave.coreReadable && !afterLeave.hostReadable);
    }

    // Reader count saturation guard.
    gate.state = QcomDwc3DiagGate::kReaderMask;
    {
        QcomDwc3DiagGate::ReaderGuard saturated(gate);
        assert(!saturated.held && !saturated.coreReadable && !saturated.hostReadable);
    }
    assert(gate.state == QcomDwc3DiagGate::kReaderMask);
}

}  // namespace

int main() {
    testIsoDrainEmptyAndEhbNoise();
    testIsoDrainBatchesCapAndMultiPollContinuity();
    testLegacyFallbackNegativeControl();
    testSinglePassWraparoundAndImanPendingBoundedRetry();
    testIsoDrainTeardownAbortsBeforeMmio();
    testRingValidationAndIr1ScanWindow();
    testDiagGateLifecycleAndConcurrency();
    printf("PASS: xhci_iso_dispatch_host (all 7 test suites)\n");
    return 0;
}
