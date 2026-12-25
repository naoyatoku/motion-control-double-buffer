#pragma once

#include "pulse_irq.hpp"
#include "swap_buffer.hpp"

#include <cstddef>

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
class PrioritySwapBuffer : public SwapBuffer<T, N> {
    typedef SwapBuffer<T, N> Base;
public:
    // 面を N 個並べて渡す。最初は1個目が active
    template <class... P>
    explicit PrioritySwapBuffer(P*... bufs) : Base(bufs...), level_(0) {}

    // 今の active を出した人の番号（reset_level() の後は 0）
    std::size_t level() const { return level_; }

    // 優先度を下げて、誰でも commit できるようにする。active は変わらないので、これだけでは何も動かない
    void reset_level() {
        for (std::size_t i = 1; i < N; ++i) {
            _Assert( !Base::busy(i) , "PrioritySwapBuffer : reset_level() while writer %d is building" , (int)i);
        }
        level_ = 0;
    }

protected:
    // Writer::commit() から呼ばれる。今の active を自分より強い人が出していたら断る
    bool do_commit(std::size_t i) override {
        const unsigned char mask = get_imask();
        set_imask(IMASK_ALL);   // 調べてから交換するまでの間に、強い人を入れない
        const bool ok = i >= level_;
        if (ok) {
            Base::do_commit(i);
            level_ = i;
        }
        set_imask(mask);
        return ok;
    }

private:
    volatile std::size_t level_;
};
