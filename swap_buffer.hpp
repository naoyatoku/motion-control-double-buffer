#pragma once

#include <atomic>
#include <cassert>
#include <cstddef>

// _Assert はプロジェクトのものを使う。なければ標準の assert にする。
// （プロジェクトで _Assert が関数のときは、ここの3行を消して、その宣言を先に include する）
#ifndef _Assert
#define _Assert(cond, ...) assert(cond)
#endif

// N 面のバッファ。N は「書き手の数 + 1」。
//
//   0番        : active。ISR が読む面
//   1番以降    : 書き手の面。1人に1つ、番号は固定（例: 1 = main、2 = 緊急の割り込み）
//
// commit(i) は 0番と i番のポインタを交換するだけで、中身のコピーはしない。
//
//                  0番(active)  1番  2番
//   最初                a        b    c
//   commit(1)           b        a    c
//   commit(2)           c        a    b
//
//   N = 2 : ダブル（書き手1人）    N = 3 : トリプル（書き手2人）
//
// 使い方: 占有してから書き、commit か release で手放す。
//   T* s = buf.acquire(1);   // 占有。誰かが占有中なら _Assert で止まる
//   ... s に組み立てる（前の中身が残っているので、まず消す） ...
//   buf.commit(1);           // active にして手放す。やめるときは buf.release(1);
//
// 決まり:
//   ・commit / release の後は、acquire で受け取ったポインタを使わない（面が入れ替わっている）。
//   ・acquire も commit も、割り込み禁止は要らない。
//     ただし「緊急中なら commit しない」のように、調べてから commit するなら、その全体を割り込み禁止にする。
//   ・書き手の割り込みは、active() を読む ISR と同じ優先度にする（読んでいる途中に割り込まない）。
//   ・commit は最後に呼んだ人が勝つ。優先順位は使う側で決める（triple_buffer_example.cpp）。
//   ・このオブジェクトは TCM かキャッシュ有効の RAM に置く（exchange が LDREX/STREX を使うため）。
template <typename T, std::size_t N>
class SwapBuffer {
    static_assert(N >= 2, "SwapBuffer needs active and at least one writer");
public:
    // 面を N 個並べて渡す。例: SwapBuffer<Steps, 3> buf(&a, &b, &c);   最初は a が active
    template <class... P>
    explicit SwapBuffer(P*... bufs) {
        static_assert(sizeof...(P) == N, "pass exactly N buffers");
        T* const list[N] = {bufs...};
        for (std::size_t i = 0; i < N; ++i) {
            bufs_[i].store(list[i], std::memory_order_relaxed);
            busy_[i].store(false, std::memory_order_relaxed);
        }
    }

    // ISR が読む面。1周期に1回だけ呼び、その周期の間は同じポインタを使う。
    T* active() const { return bufs_[0].load(std::memory_order_acquire); }

    // i番の面を占有して、書き込み先を返す。
    // すでに占有されていたら、書いている途中に別の誰かが同じ面を使おうとしている。
    T* acquire(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : acquire(%d) : bad number" , (int)i);
        const bool was_busy = busy_[i].exchange(true, std::memory_order_acquire);
        _Assert( !was_busy , "SwapBuffer : acquire(%d) : already in use" , (int)i);
        (void)was_busy;
        return face(i);
    }

    // 占有した i番の面を active にして、手放す。
    void commit(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : commit(%d) : bad number" , (int)i);
        _Assert( busy_[i].load() , "SwapBuffer : commit(%d) : not acquired" , (int)i);
        swap(i);
        busy_[i].store(false, std::memory_order_release);
    }

    // active にせずに手放す（組み立てたものは捨てる）。
    void release(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : release(%d) : bad number" , (int)i);
        _Assert( busy_[i].load() , "SwapBuffer : release(%d) : not acquired" , (int)i);
        busy_[i].store(false, std::memory_order_release);
    }

protected:
    T* face(std::size_t i) const { return bufs_[i].load(std::memory_order_relaxed); }

    // 0番と i番を交換する。0番の出し入れは exchange で1回に行うので、途中で割り込まれても壊れない。
    void swap(std::size_t i) {
        T* old = bufs_[0].exchange(face(i), std::memory_order_acq_rel);
        bufs_[i].store(old, std::memory_order_relaxed);
    }

private:
    std::atomic<T*>   bufs_[N];
    std::atomic<bool> busy_[N];   // 占有中か（0番は使わない）
};
