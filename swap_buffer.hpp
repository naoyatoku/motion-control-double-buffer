#pragma once

#include "pulse_irq.hpp"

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
// 使い方: 書くときは writer() で Writer を作る。
//   {
//       auto w = buf.writer(1);                   // 1番の面を占有。誰かが占有中なら _Assert で止まる
//       w->clear();                               // 前の中身が残っているので、まず消す
//       w->emplace_back<...>(...);
//       if (やめる) return;                       // commit しなければ、自動で手放すだけ。何も変わらない
//       w.commit();                               // active にして、その場で手放す
//   }
//
// 決まり:
//   ・面には、いつも w-> で触る。面のポインタや参照は取り出せないようにしてある。
//     commit() の後に w-> で触ると _Assert で止まる。
//   ・Writer は auto w = で受けて使う（buf.writer(1)->... と直接つなげるとコンパイルエラーになる）。
//   ・使う側で割り込み禁止にする必要はない（commit() の中で、入れ替えの数命令だけ止めている）。
//     ただし「緊急中なら commit しない」のように、調べてから commit するなら、その全体を割り込み禁止にする。
//   ・書き手の割り込みは、active() を読む ISR と同じ優先度にする（読んでいる途中に割り込まない）。
//   ・commit は最後に呼んだ人が勝つ。優先順位は使う側で決める（triple_buffer_example.cpp）。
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
            bufs_[i] = list[i];
            busy_[i] = false;
        }
    }

    // ISR が読む面。1周期に1回だけ呼び、その周期の間は同じポインタを使う。
    T* active() const { return bufs_[0]; }

    // i番の面を占有して書くためのもの。作ると占有し、commit() するか、なくなるときに手放す。
    // 受け持つのは排他だけ。commit してよいかは、バッファ側の do_commit() が決める。
    class Writer {
    public:
        Writer(SwapBuffer& buf, std::size_t i) : buf_(buf), i_(i) { buf_.occupy(i_); }
        Writer(Writer&& o) : buf_(o.buf_), i_(o.i_) { o.i_ = 0; }   // 占有を引き継ぐ（writer() から返すため）
        ~Writer() { if (i_ != 0) buf_.unlock(i_); }   // commit していなければ、捨てて手放す

        // 占有した面に触る
        T* operator->() && = delete;   // buf.writer(1)->... と直接つなげるのは禁止（その行ですぐ手放してしまう）
        T* operator->() const & {
            _Assert( i_ != 0 , "SwapBuffer : Writer used after commit");
            return buf_.buf(i_);
        }

        // 占有した面を active にして、手放す。この後 Writer は空になる。
        // バッファに断られたら false（active は変わらない。面は Writer がなくなるときに手放す）。
        bool commit() {
            _Assert( i_ != 0 , "SwapBuffer : Writer committed twice");
            if (!buf_.do_commit(i_)) return false;
            buf_.unlock(i_);
            i_ = 0;
            return true;
        }

    private:
        Writer(const Writer&) = delete;
        Writer& operator=(const Writer&) = delete;

        SwapBuffer& buf_;
        std::size_t i_;   // 占有している面の番号。手放したら 0（0番は active なので、書き手の番号にはならない）
    };

    // i番の面に書く Writer を作る。例: auto w = buf.writer(1);
    Writer writer(std::size_t i) { return Writer(*this, i); }

protected:
    // 0番と i番を交換して、i番の面を active にする。
    // 入れ替えの途中に割り込まれると壊れるので、その間だけ割り込みを止める。
    // 条件を付けたい派生クラスは、これを上書きする（断るなら false）。
    virtual bool do_commit(std::size_t i) {
        const unsigned char mask = get_imask();
        set_imask(IMASK_ALL);
        T* old   = bufs_[0];
        bufs_[0] = bufs_[i];
        bufs_[i] = old;
        set_imask(mask);
        return true;
    }

    bool busy(std::size_t i) const { return busy_[i]; }   // 占有中か
    T* buf(std::size_t i) const { return bufs_[i]; }     // i番の面

private:
    void occupy(std::size_t i) {
        _Assert( i >= 1 && i < N , "SwapBuffer : bad writer number %d" , (int)i);
        _Assert( !busy(i) , "SwapBuffer : buffer %d is already in use" , (int)i);   // 書いている途中に、別の誰かが来た
        busy_[i] = true;
    }
    void unlock(std::size_t i) { busy_[i] = false; }

    T* volatile   bufs_[N];   // volatile: 割り込みと共有するので、読み書きを省かせない
    volatile bool busy_[N];   // 占有中か（0番は使わない）
};
