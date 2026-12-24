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
// 使い方: 書くときは Writer を作る。
//   {
//       SwapBuffer<Steps, 3>::Writer w(buf, 1);   // 1番の面を占有。誰かが占有中なら _Assert で止まる
//       w->clear();                               // 前の中身が残っているので、まず消す
//       w->emplace_back<...>(...);
//       if (やめる) return;                       // commit しなければ、自動で手放すだけ。何も変わらない
//       w.commit();                               // active にして、その場で手放す
//   }
//
// 決まり:
//   ・面には、いつも w-> で触る。面のポインタや参照は取り出せないようにしてある。
//     commit() の後に w-> で触ると _Assert で止まる。
//   ・Writer には必ず名前を付ける（名前がないと、その行ですぐ手放してしまう）。
//   ・組み立ても commit() も、割り込み禁止は要らない。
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
            _Assert( list[i] != nullptr , "SwapBuffer : buffer %d is null" , (int)i);
            bufs_[i].store(list[i], std::memory_order_relaxed);
            busy_[i].store(false, std::memory_order_relaxed);
        }
    }

    // ISR が読む面。1周期に1回だけ呼び、その周期の間は同じポインタを使う。
    T* active() const { return bufs_[0].load(std::memory_order_acquire); }

    // i番の面を占有して書くためのもの。作ると占有し、commit() するか、なくなるときに手放す。
    // 受け持つのは排他だけ。commit してよいかは、バッファ側の do_commit() が決める。
    class Writer {
    public:
        Writer(SwapBuffer& buf, std::size_t i) : buf_(buf), i_(i), p_(buf.acquire(i)) {}
        ~Writer() { if (p_ != nullptr) buf_.unlock(i_); }   // commit していなければ、捨てて手放す

        // 占有した面に触る
        T* operator->() const {
            _Assert( p_ != nullptr , "SwapBuffer : Writer(%d) used after commit" , (int)i_);
            return p_;
        }

        // 占有した面を active にして、手放す。この後 Writer は空になる。
        // バッファに断られたら false（active は変わらない。面は Writer がなくなるときに手放す）。
        bool commit() {
            _Assert( p_ != nullptr , "SwapBuffer : Writer(%d) committed twice" , (int)i_);
            if (!buf_.do_commit(i_)) return false;
            p_ = nullptr;
            buf_.unlock(i_);
            return true;
        }

    private:
        Writer(const Writer&) = delete;
        Writer& operator=(const Writer&) = delete;

        SwapBuffer& buf_;
        std::size_t i_;
        T*          p_;   // 占有している面。手放したら nullptr
    };

protected:
    // i番の面を active にする。条件を付けたい派生クラスは、これを上書きする（断るなら false）。
    virtual bool do_commit(std::size_t i) {
        swap(i);
        return true;
    }

    bool busy(std::size_t i) const { return busy_[i].load(std::memory_order_relaxed); }   // 占有中か
    T* face(std::size_t i) const { return bufs_[i].load(std::memory_order_relaxed); }

    // 0番と i番を交換する。0番の出し入れは exchange で1回に行うので、途中で割り込まれても壊れない。
    void swap(std::size_t i) {
        T* old = bufs_[0].exchange(face(i), std::memory_order_acq_rel);
        bufs_[i].store(old, std::memory_order_relaxed);
    }

private:
    T* acquire(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : bad writer number %d" , (int)i);
        const bool was_busy = busy_[i].exchange(true, std::memory_order_acquire);
        _Assert( !was_busy , "SwapBuffer : buffer %d is already in use" , (int)i);   // 書いている途中に、別の誰かが来た
        (void)was_busy;
        return face(i);
    }
    void unlock(std::size_t i) { busy_[i].store(false, std::memory_order_release); }

    std::atomic<T*>   bufs_[N];
    std::atomic<bool> busy_[N];   // 占有中か（0番は使わない）
};
