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
//   1番以降    : 書き手の面。1人に1つ、番号は固定（1 = main、2 = 緊急の割り込み、…）
//
// 書き手は自分の番号の面に組み立て、commit(自分の番号) で 0番と交換する。中身のコピーはしない。
//
//                  0番(active)  1番  2番
//   最初                a        b    c
//   commit(1)           b        a    c
//   commit(2)           c        a    b
//
//   N = 2 : ダブル（書き手1人。DoubleBuffer はこれに名前を付けたもの）
//   N = 3 : トリプル（書き手2人）
//
// 使い方:
//   T* s = buf.work(1);     // 毎回取り直す（commit のたびに中身の面が入れ替わる）
//   ... s に組み立てる（前の中身が残っているので、まず消す） ...
//   buf.commit(1);
//
// 決まり:
//   ・組み立ても commit() も、割り込み禁止は要らない（交換は途中で割り込まれても壊れない）。
//     ただし「緊急中なら commit しない」のように、調べてから commit するなら、その全体を割り込み禁止にする。
//   ・書き手の割り込みは、active() を読む ISR と同じ優先度にする（読んでいる途中に割り込まない）。
//   ・commit は最後に呼んだ人が勝つ。優先順位は使う側で決める（triple_buffer_example.cpp）。
//   ・このオブジェクトは TCM かキャッシュ有効の RAM に置く（交換に LDREX/STREX を使うため）。

// ---- 書き手の検査（デバッグ用） ----
// いま動いているのが何番の書き手か。何も指定しなければ main（1番）。
// 割り込みの先頭で宣言しておくと、違う番号の work() や commit() を呼んだとき _Assert で止まる。
//
//   void alarm_isr() { SwapWriter writer(2);  ... }   // 2番だけ書ける
//   void pulse_isr() { SwapWriter writer(0);  ... }   // 読むだけ。どこにも書けない
//
// 関数を抜けると元の番号に戻るので、割り込みが重なってもよい。
class SwapWriter {
public:
    explicit SwapWriter(std::size_t id) : before_(current()) { current() = id; }
    ~SwapWriter() { current() = before_; }

    static volatile std::size_t& current() {
        static volatile std::size_t id = 1;
        return id;
    }

private:
    SwapWriter(const SwapWriter&);              // コピー禁止
    SwapWriter& operator=(const SwapWriter&);

    std::size_t before_;
};

template <typename T, std::size_t N>
class SwapBuffer {
    static_assert(N >= 2, "SwapBuffer needs active and at least one writer");
public:
    // 面を N 個並べて渡す。例: SwapBuffer<Steps, 3> buf(&a, &b, &c);   最初は a が active
    template <class... P>
    explicit SwapBuffer(P*... bufs) {
        static_assert(sizeof...(P) == N, "pass exactly N buffers");
        T* const list[N] = {bufs...};
        for (std::size_t i = 0; i < N; ++i) bufs_[i].store(list[i], std::memory_order_relaxed);
    }

    // ISR が読む面。1周期に1回だけ呼び、その周期の間は同じポインタを使う。
    T* active() const { return bufs_[0].load(std::memory_order_acquire); }

    // i番の書き手が組み立てる面
    T* work(std::size_t i) const {
        check_writer(i);
        return bufs_[i].load(std::memory_order_relaxed);
    }

    // i番の面を active にする。今までの active は、i番の次の面になる。
    void commit(std::size_t i) {
        check_writer(i);
        T* mine = bufs_[i].load(std::memory_order_relaxed);
        T* old  = bufs_[0].exchange(mine, std::memory_order_acq_rel);   // 入れるのと取り出すのを1回で行う
        bufs_[i].store(old, std::memory_order_relaxed);
    }

private:
    static void check_writer(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : bad writer number %d" , (int)i);
        _Assert( i == SwapWriter::current() , "SwapBuffer : writer %d touched the buffer of %d" , (int)SwapWriter::current() , (int)i);
        (void)i;
    }

    std::atomic<T*> bufs_[N];
};
