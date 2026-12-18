#pragma once

// ring_container<Base>
//   派生クラスのオブジェクトを、1本のバッファの中に先入れ先出しで並べる（大きさはまちまちでよい）。
//   container と同じく、ヒープは使わず placement new で作る。container との違いは:
//     ・番号では引かない。末尾に足して（emplace_back）、先頭から捨てる（pop_front）
//     ・捨てた場所は使い回す（バッファの終わりまで来たら先頭に戻る）
//     ・デストラクタは呼ばない。要素は trivially destructible に限る（捨てる = 場所を返すだけ）
//
//   バッファの中の並び: [見出し][オブジェクト本体][見出し][オブジェクト本体]…
//     見出しは「大きさ」と「Base* ポインタ」。どちらも 8 バイト境界にそろえる。
//     末尾に入りきらないときは、そこに「先頭へ戻る」印を書いて先頭から続ける。
//
//   排他はしない。足す側と捨てる側を同じ文脈（同じ割り込みの中など）から呼ぶこと。

#include <cassert>
#include <cstddef>
#include <new>
#include <type_traits>
#include <utility>

template <class Base>
class ring_container {
public:
    static constexpr std::size_t kAlign = 8;

    // バッファを渡す。中身は空になる。配列でも、先頭とバイト数でもよい。
    template <std::size_t M>
    void init(unsigned char (&buf)[M]) noexcept { init(buf, M); }
    void init(unsigned char* buf, std::size_t cap) noexcept {
        buf_ = buf;
        cap_ = align_down(cap);
        clear();
    }

    // 末尾に T を作る。空きが足りなければ nullptr（先頭が捨てられてから、もう一度）。
    template <class T, class... Args>
    T* emplace_back(Args&&... args) noexcept {
        static_assert(std::is_base_of<Base, T>::value,          "T must derive from Base");
        static_assert(alignof(T) <= kAlign,                     "T needs a larger alignment than the ring has");
        static_assert(std::is_trivially_destructible<T>::value, "T must be trivially destructible: the ring never calls destructors");
        T* p = nullptr;
        emplace_with(sizeof(T), [&](void* where) -> Base* {
            p = new (where) T(std::forward<Args>(args)...);
            return p;
        });
        return p;
    }

    // 先頭の要素（なければ nullptr）
    Base* front() noexcept {
        if (count_ == 0) return nullptr;
        if (cap_ - head_ < rec_bytes() || rec_at(head_)->obj == nullptr) {   // 「先頭へ戻る」印
            used_ -= cap_ - head_;
            head_  = 0;
        }
        return rec_at(head_)->obj;
    }

    // 先頭の要素を捨てる（デストラクタは呼ばない）
    void pop_front() noexcept {
        assert(count_ != 0);
        front();   // 戻りの印の上にいたら、先に先頭へ戻しておく
        Rec* r  = rec_at(head_);
        head_  += r->size;
        used_  -= r->size;
        --count_;
    }

    // 全部捨てる
    void clear() noexcept {
        head_ = 0; tail_ = 0; used_ = 0; count_ = 0;
    }

    bool        empty()    const noexcept { return count_ == 0; }
    std::size_t count()    const noexcept { return count_; }   // 入っている要素の数
    std::size_t used()     const noexcept { return used_; }    // 使っているバイト数（容量チューニング用）
    std::size_t capacity() const noexcept { return cap_; }

    // size バイトの要素が、空のときなら入るか（false なら、いつまで待っても入らない）
    bool fits(std::size_t size) const noexcept { return need(size) <= cap_; }

    // 8 バイト境界への切り上げ・切り捨て（使う側でも同じ境界で計算するため公開）
    static constexpr std::size_t align_up(std::size_t n)   noexcept { return (n + kAlign - 1) & ~(kAlign - 1); }
    static constexpr std::size_t align_down(std::size_t n) noexcept { return n & ~(kAlign - 1); }

private:
    // size バイトの場所を取り、construct(where) で作る（construct は Base* を返す）。
    // 空きが足りなければ nullptr。型の検査は emplace_back で済んでいる。
    template <class F>
    Base* emplace_with(std::size_t size, F&& construct) noexcept {
        const std::size_t n = need(size);
        std::size_t at;
        if (!place(n, at)) return nullptr;
        Rec* r  = rec_at(at);
        r->obj  = construct(buf_ + at + rec_bytes());
        r->size = n;
        tail_   = at + n;
        used_  += n;
        ++count_;
        assert(used_ <= cap_);
        return r->obj;
    }

    struct Rec {
        std::size_t size;   // 見出しを含めた全体
        Base*       obj;    // nullptr なら「先頭へ戻る」印
    };
    static std::size_t rec_bytes() noexcept { return align_up(sizeof(Rec)); }
    static std::size_t need(std::size_t size) noexcept { return rec_bytes() + align_up(size); }
    Rec* rec_at(std::size_t off) const noexcept { return reinterpret_cast<Rec*>(buf_ + off); }

    // n バイトを置く場所を決める。空きが足りなければ false。
    bool place(std::size_t n, std::size_t& at) noexcept {
        if (count_ == 0) clear();                        // 空なら先頭から
        if (tail_ > head_ || count_ == 0) {              // 使用中は [head, tail)
            if (n <= cap_ - tail_) { at = tail_; return true; }
            if (n <= head_) {                            // 末尾に入らないので先頭へ戻る
                if (cap_ - tail_ >= rec_bytes()) {
                    Rec* mark  = rec_at(tail_);
                    mark->size = cap_ - tail_;
                    mark->obj  = nullptr;
                }
                used_ += cap_ - tail_;
                at = 0;
                return true;
            }
            return false;
        }
        if (n > head_ - tail_) return false;             // 一周している。空きは [tail, head)
        at = tail_;
        return true;
    }

    unsigned char* buf_;
    std::size_t    cap_;
    std::size_t    head_;    // 先頭の要素の位置
    std::size_t    tail_;    // 次に作る位置
    std::size_t    used_;    // 使っているバイト数（戻りの印の分も含む）
    std::size_t    count_;   // 入っている要素の数
};
