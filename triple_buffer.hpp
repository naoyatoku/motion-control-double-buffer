#pragma once

#include "swap_buffer.hpp"

// 書き手が2人（main と緊急の割り込み）いるときのバッファ。DoubleBuffer との違いは書き手の数だけ。
// 書き手ごとに自分の面があるので、main が組み立てている途中で緊急側が書いても壊れない。
//
//                      active  MAIN  ALARM
//   最初                  a      b      c
//   commit(MAIN)          b      a      c
//   commit(ALARM)         c      a      b
//
// 使い方（main も緊急側も同じ。違うのは MAIN / ALARM だけ）:
//   T* s = buf.work(TripleBuffer<T>::MAIN);   // 毎回取り直す（commit のたびに面が入れ替わる）
//   ... s に組み立てる（前の中身が残っているので、まず消す） ...
//   割り込み禁止;  buf.commit(TripleBuffer<T>::MAIN);  割り込みを元に戻す;
//
// 決まり:
//   ・main の commit() は割り込み禁止の中で呼ぶ（交換の途中で緊急側が commit() すると壊れる）。
//     組み立ては割り込み許可のままでよい。
//   ・緊急の割り込みは、active() を読む ISR と同じ優先度にする（互いに割り込まない）。
//   ・緊急側を main が後から上書きしないようにするのは、使う側の仕事（triple_buffer_example.cpp）。
template <typename T>
class TripleBuffer : public SwapBuffer<T, 2> {
    typedef SwapBuffer<T, 2> Base;
public:
    enum Writer { MAIN = 0, ALARM = 1 };

    TripleBuffer(T* a, T* b, T* c) : Base(a) {
        Base::set_work(MAIN, b);
        Base::set_work(ALARM, c);
    }

    // 書き手 w が組み立てる面
    T* work(Writer w) const { return Base::work(w); }

    // 書き手 w の面を active にする
    void commit(Writer w) { Base::swap(w); }
};
