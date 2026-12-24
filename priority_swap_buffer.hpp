#pragma once

#include "pulse_irq.hpp"
#include "swap_buffer.hpp"

#include <cstddef>
#include <cstdint>

// SwapBuffer に優先度を足したもの。書き手の番号がそのまま優先度（大きいほど強い）。
//   例: 1 = main、2 = 緊急の割り込み
//
// SwapBuffer は後から commit した人が勝つので、main が組み立てている途中で緊急が入ると、
// その後の main の commit が緊急の列を上書きしてしまう。ここでは次のどれかなら commit を断る。
//   ・今の active を、自分より強い人が出している
//   ・Writer を作ってから今までに、誰かが commit した（計画が古い。緊急が解除済みでも断る）
//   ・Writer を作ったとき、すでに自分より強い人が出していた
//
// 使い方:
//   PrioritySwapBuffer<Steps, 3>::Writer w(buf, 1);   // 位置や速度を読む前に作る
//   w->clear();
//   w->emplace_back<...>(...);
//   if (!w.commit()) { ... }    // 断られた。列は自動で捨てられる。自動でやり直さないこと
//
// 決まり（SwapBuffer の決まりに加えて）:
//   ・緊急の列が終わっても、優先度は自動では下がらない。安全を確かめてから reset_level() を呼ぶ。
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
    void reset_level() { level_ = 0; }

    class Writer {
    public:
        // count_ を最初に控える。この後に誰かが commit すれば、必ず気づける
        Writer(PrioritySwapBuffer& buf, std::size_t i)
            : buf_(buf), i_(i), count_(buf.count_), allowed_(i >= buf.level_), w_(buf, i) {}

        T* operator->() const { return w_.operator->(); }

        // 組み立てたものを active にする。断られたら false（active は変わらない）
        bool commit() {
            const uint32_t irq = pulse_irq_save();   // 調べてから交換するまでの間に、強い人を入れない
            const bool ok = allowed_ && i_ >= buf_.level_ && count_ == buf_.count_;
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
        uint32_t              count_;     // 作ったときの回数
        bool                  allowed_;   // 作ったとき、自分より強い人がいなかったか
        typename Base::Writer w_;         // 占有と解放は SwapBuffer の Writer がする
    };

private:
    volatile std::size_t level_;
    volatile uint32_t    count_;
};
