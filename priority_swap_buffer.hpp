#pragma once

#include "pulse_irq.hpp"
#include "swap_buffer.hpp"

#include <cstddef>
#include <cstdint>

// SwapBuffer に優先度を足したもの。書き手の番号がそのまま優先度（大きいほど強い）。
//   例: 1 = main、2 = 緊急の割り込み
//
// SwapBuffer は後から commit した人が勝つので、main が組み立てている途中で緊急が入ると、
// その後の main の commit が緊急の列を上書きしてしまう。
// ここでは、今の active を自分より強い人が出していたら commit を断る。
//
// 使い方:
//   PrioritySwapBuffer<Steps, 3>::Writer w(buf, 1);
//   w->clear();
//   w->emplace_back<...>(...);
//   if (!w.commit()) { ... }    // 断られた。列は自動で捨てられる。自動でやり直さないこと
//
// 決まり（SwapBuffer の決まりに加えて）:
//   ・緊急の列が終わっても、優先度は自動では下がらない。安全を確かめてから reset_level() を呼ぶ。
//   ・reset_level() を呼ぶのは main だけ。解除してから Writer を作り、位置や速度を読んで計画する。
//     組み立ての途中で解除すると、解除前の古い計画が通ってしまうので、_Assert で止める。
//   ・割り込みを止めるのは commit() の中の数命令だけ。組み立て中は止めない。
template <typename T, std::size_t N>
class PrioritySwapBuffer : private SwapBuffer<T, N> {
    typedef SwapBuffer<T, N> Base;
public:
    // 面を N 個並べて渡す。最初は1個目が active
    template <class... P>
    explicit PrioritySwapBuffer(P*... bufs) : Base(bufs...), level_(0), count_(0) {}

    // ISR が読む面
    using Base::active;

    // commit された回数。ISR は、前に見た値と違えば「新しい列に切り替わった」と分かる
    uint32_t count() const { return count_; }

    // 今の active を出した人の番号（reset_level() の後は 0）
    std::size_t level() const { return level_; }

    // 優先度を下げて、誰でも commit できるようにする。active は変わらないので、これだけでは何も動かない
    void reset_level() {
        for (std::size_t i = 1; i < N; ++i) {
            _Assert( !Base::busy(i) , "PrioritySwapBuffer : reset_level() while writer %d is building" , (int)i);
        }
        level_ = 0;
    }

    class Writer {
    public:
        Writer(PrioritySwapBuffer& buf, std::size_t i) : buf_(buf), i_(i), w_(buf, i) {}

        T* operator->() const { return w_.operator->(); }

        // 組み立てたものを active にする。断られたら false（active は変わらない）
        bool commit() {
            const uint32_t irq = pulse_irq_save();   // 調べてから交換するまでの間に、強い人を入れない
            const bool ok = i_ >= buf_.level_;
            if (ok) {
                w_.commit();
                buf_.level_ = i_;
                buf_.count_ = buf_.count_ + 1;
            }
            pulse_irq_restore(irq);
            return ok;
        }

    private:
        PrioritySwapBuffer&   buf_;
        std::size_t           i_;
        typename Base::Writer w_;   // 占有と解放は SwapBuffer の Writer がする
    };

private:
    volatile std::size_t level_;
    volatile uint32_t    count_;
};
