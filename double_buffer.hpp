#pragma once

#include "swap_buffer.hpp"

// Generic lock-free double buffer for use between a main-loop and an ISR.
//
// The ISR calls active() once at the start of each cycle and uses that
// pointer for the whole cycle. The main loop builds into spare(), then
// calls commit(). The pointer change is an acquire/release pair, so no
// interrupt masking is needed.
//
// Only the main loop may write. If an ISR also writes, use TripleBuffer.
//
// Memory placement is entirely the caller's responsibility: allocate both
// buffers in the desired section (TCM, system RAM, …) and pass them in.
// This makes the same switching logic reusable across memory types.
//
// Lifecycle rule: after commit(), wait at least one full ISR cycle before
// touching spare() again, because the ISR may still be reading what was
// just swapped out.
//
// Usage — plain array (e.g. the motor dispatch order, Motor*[kMaxMotors]):
//
//   Motor* order_a[kMaxMotors];
//   Motor* order_b[kMaxMotors];
//   DoubleBuffer<Motor*> db(order_a, order_b);     // T = Motor*, buffers are the arrays
//
//   // main loop, when dependency changes:
//   if (build_dispatch_order(n, motors, db.spare())) db.commit();
//
//   // ISR:
//   Motor* const* order = db.active();   // read once
//   for (size_t i = 0; i < n; ++i) order[i]->calculate();
//
// Usage — placement new (e.g. PulseGeneratorSet):
//
//   // Initial construction (both buffers must be live objects):
//   new(db.spare()) PulseGeneratorSet(initial_params);
//   db.commit();
//   new(db.spare()) PulseGeneratorSet(initial_params);
//
//   // On new command:
//   db.spare()->~PulseGeneratorSet();
//   new(db.spare()) PulseGeneratorSet(new_params);
//   db.commit();
//   // --- wait one ISR cycle ---
//   // spare() now points to the old active; destroy it before next use:
//   db.spare()->~PulseGeneratorSet();

template <typename T>
class DoubleBuffer : public SwapBuffer<T, 1> {
    typedef SwapBuffer<T, 1> Base;
public:
    DoubleBuffer(T* buf_a, T* buf_b) noexcept : Base(buf_a) { Base::set_work(0, buf_b); }

    // ISR side: call once per cycle, use the returned pointer for the whole
    // cycle. The acquire load pairs with the release store in commit().
    T* active() const noexcept { return Base::active(); }

    // Main-loop side: returns the buffer that is not currently active.
    T* spare() const noexcept { return Base::work(0); }

    // Main-loop side: atomically makes the spare buffer the active one.
    // All writes to spare() must be complete before this call.
    void commit() noexcept { Base::swap(0); }
};
