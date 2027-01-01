/**
 * @file fault_journal.cpp
 * @brief 每域无锁 SPSC 故障日志环（满环丢新不覆首错、首错锁存、急停黑匣子一次性冻结）。
 */

#include "cord/barrier.h"
#include "cord/core/safety.hpp"

namespace cord::core {

void FaultJournal::reset() noexcept {
    cord_store_u32(&head_, 0u);
    cord_store_u32(&tail_, 0u);
    dropped_ = 0u;
    has_first_fault_ = false;
    first_fault_ = FaultRecord{};
    blackbox_frozen_ = false;
    estop_trigger_ = FaultRecord{};
}

uint32_t FaultJournal::pending_count() const noexcept {
    const uint32_t head = cord_load_u32(&head_);
    const uint32_t tail = cord_load_u32(&tail_);
    return head - tail;
}

bool FaultJournal::push(const FaultRecord& rec) noexcept {
    const uint32_t head = cord_load_u32(&head_);
    const uint32_t tail = cord_load_u32(&tail_);
    cord_barrier_local_load();
    if ((head - tail) >= kFaultJournalCapacity) {
        ++dropped_;
        return false;
    }
    ring_[head & (kFaultJournalCapacity - 1u)] = rec;
    cord_barrier_local_store();
    cord_store_u32(&head_, head + 1u);
    if (!has_first_fault_ &&
        static_cast<uint32_t>(rec.severity) >= static_cast<uint32_t>(FaultSeverity::kError)) {
        first_fault_ = rec;
        has_first_fault_ = true;
    }
    return true;
}

bool FaultJournal::pop(FaultRecord& out) noexcept {
    const uint32_t tail = cord_load_u32(&tail_);
    const uint32_t head = cord_load_u32(&head_);
    cord_barrier_local_load();
    if (head == tail) {
        return false;
    }
    out = ring_[tail & (kFaultJournalCapacity - 1u)];
    cord_barrier_local_store();
    cord_store_u32(&tail_, tail + 1u);
    return true;
}

void FaultJournal::freeze_estop_blackbox(const FaultRecord& trigger) noexcept {
    if (blackbox_frozen_) {
        return;
    }
    estop_trigger_ = trigger;
    blackbox_frozen_ = true;
}

}  // namespace cord::core
