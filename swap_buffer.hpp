#pragma once

#include <atomic>
#include <cstddef>

// DoubleBuffer と TripleBuffer の共通の基底。直接は使わない。
//
// 面は「書き手の数 + 1」個。ISR が読む active が1つと、書き手ごとに自分の面が1つずつ。
// 書き手は自分の面に組み立て、commit で active と交換する。中身のコピーはしない。
//
//   kWriters = 1 : DoubleBuffer（書き手は main だけ）
//   kWriters = 2 : TripleBuffer（書き手は main と緊急の割り込み）
//
// 仮想関数は使わない。書き手の数はコンパイル時に決まるので、基底に分けた分の負担はない。
// 面の実体は呼び出し側が用意する（TCM、SYSTEM_RAM など、置き場所は自由）。
template <typename T, std::size_t kWriters>
class SwapBuffer {
public:
    // ISR が読む面。1周期に1回だけ呼び、その周期の間は同じポインタを使う。
    T* active() const { return active_.load(std::memory_order_acquire); }

protected:
    explicit SwapBuffer(T* active) : active_(active) {}

    // 書き手 w の面
    T* work(std::size_t w) const { return work_[w]; }
    void set_work(std::size_t w, T* buf) { work_[w] = buf; }

    // 書き手 w の面を active にする。今までの active は、書き手 w の次の面になる。
    void swap(std::size_t w) {
        T* old = active_.load(std::memory_order_relaxed);
        active_.store(work_[w], std::memory_order_release);
        work_[w] = old;
    }

private:
    std::atomic<T*> active_;
    T*              work_[kWriters];
};
