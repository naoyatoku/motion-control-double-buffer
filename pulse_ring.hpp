#pragma once

// パルス掃き出しオブジェクトのプールとリング（簡単なサンプル）
//
// ・ATCM にバイト列を1本置き、起動時に軸数で等分する。
// ・各軸は自分の区画を「可変長のリング」として使う。掃き出しオブジェクト
//   （PulseGen の派生クラス）は、それぞれ自分の大きさの分だけ場所を取る。
//   箱の大きさを決めておく必要はない。
// ・列（PulseStep の配列）は SYSTEM_RAM に置く。補充（refill）がそこから
//   1個ずつリングの中に placement new する。
// ・動作を始める・変えるときは、いつも同じ手順:
//     t = snapshot(s);           今の状態 s を読む
//     （s から列を計画する）
//     post_immediate(seq, t);    次の ISR の頭で必ず seq に切り替わる。snapshot() の後に
//                                ISR が入っていたら false なので、snapshot() からやり直す。
//   （今の列の後ろにつなぐ機能は、今はない）
// ・止めるときも特別な処理はしない。減速して止まる列を post_immediate() で渡す。
//   非常停止そのものはハードウェア（STO など）で担保する。
// ・リングが空なのに軸が動いていたら（補充が間に合わなかった）、速度を0にして
//   underrun() を立てる。デバッグで気づくためのもの。
//
// 呼ぶ側の約束:
//   isr_step(), refill()  : パルス ISR から、この順に（refill は ISR の後半で）。
//                           リングを触るのはこの2つだけなので、リングに排他は要らない。
//   snapshot(), post_immediate() など : メインループから

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

// ---- 置き場所 ----
// 実機（arm-none-eabi-gcc）では .atcm_noinit に置く。リンカスクリプトに
//   .atcm_noinit (NOLOAD) : ALIGN(8) { *(.atcm_noinit .atcm_noinit.*) } > ATCM
// を足しておく。NOLOAD なので起動時のゼロクリアはされない。中身は init() で設定する。
#if defined(__GNUC__) && defined(__arm__)
#define PULSE_ATCM_NOINIT __attribute__((section(".atcm_noinit")))
#else
#define PULSE_ATCM_NOINIT
#endif

// ---- 割り込み禁止（ごく短い間だけ使う） ----
// snapshot() と post_immediate() の中で、数命令の間だけパルス ISR を止める。
// 実機（arm-none-eabi-gcc）では CPSR の I ビットで IRQ を止めて、元に戻す。
// パルス ISR を FIQ にしている場合や、FSP の割り込み禁止の仕組みを使う場合は、ここを置き換える。
// PC のサンプルには割り込みがないので、何もしない。
#if defined(__GNUC__) && defined(__arm__)
inline uint32_t pulse_irq_save() noexcept {
    uint32_t cpsr;
    __asm volatile("mrs %0, cpsr\n\tcpsid i" : "=r"(cpsr) : : "memory");
    return cpsr;
}
inline void pulse_irq_restore(uint32_t cpsr) noexcept {
    __asm volatile("msr cpsr_c, %0" : : "r"(cpsr) : "memory");
}
#else
inline uint32_t pulse_irq_save() noexcept { return 0; }
inline void     pulse_irq_restore(uint32_t) noexcept {}
#endif

// 軸の状態。vel は1周期あたりのパルス数（符号つき）。
struct AxisState {
    int32_t pos;
    int32_t vel;
};

inline int32_t approach(int32_t v, int32_t target, int32_t step) noexcept {
    if (v < target) return (target - v > step) ? v + step : target;
    if (v > target) return (v - target > step) ? v - step : target;
    return v;
}

// ---- パルス掃き出しオブジェクトの基底 ----
// 派生クラスごとに大きさもパラメータも違ってよい。派生クラスには次の2つを用意する:
//   struct Params { ... };                 列に置くパラメータ
//   explicit Xxx(const Params&) noexcept;  Params から組み立てるコンストラクタ
class PulseGen {
public:
    // ISR がこのオブジェクトを使い始めるときに1回呼ぶ。今の位置・速度から計画を立てる場所。
    virtual void begin(const AxisState& s) noexcept = 0;

    // 1周期分進める。もう終わっていたら何もせず false。
    virtual bool step(AxisState& s) noexcept = 0;

protected:
    // 仮想デストラクタにはしない。リングの場所は上書きして使い回すので、デストラクタは呼ばれない。
    ~PulseGen() = default;
};

static constexpr uint32_t kPulseAlign = 8;   // リングの中の置き場所はすべて8バイト境界

// ---- 列（SYSTEM_RAM に置く） ----
// 列の1個分：どの派生クラスを、どのパラメータで作るか。
struct PulseStep {
    PulseGen*   (*build)(void* where, const void* params);   // where に作り、基底ポインタを返す
    const void* params;
    uint32_t    size;                                        // sizeof(派生クラス)
};

template <class T>
PulseGen* build_as(void* where, const void* p) noexcept {
    return new (where) T(*static_cast<const typename T::Params*>(p));
}

// 列の1個分を作る。例: step_of<RampGen>(params)
// params は、その列が使われ終わるまで残しておくこと（static やグローバルに置く）。
template <class T>
PulseStep step_of(const typename T::Params& p) noexcept {
    static_assert(std::is_base_of<PulseGen, T>::value,      "T must derive from PulseGen");
    static_assert(alignof(T) <= kPulseAlign,                "T needs a larger alignment than the ring has");
    static_assert(std::is_trivially_destructible<T>::value, "T must be trivially destructible: the ring is overwritten without destroying");
    PulseStep s = { &build_as<T>, &p, static_cast<uint32_t>(sizeof(T)) };
    return s;
}

// 列。count は1以上。
struct PulseSequence {
    const PulseStep* steps;
    uint32_t         count;
};

class PulseAxis {
public:
    // 起動時（ISR を動かす前）に1回。全メンバをここで設定する（NOLOAD に置くため）。
    void init(unsigned char* buf, uint32_t cap) noexcept {
        buf_       = buf;
        cap_       = cap;
        head_      = 0;
        tail_      = 0;
        used_      = 0;
        count_     = 0;
        started_   = false;
        state_.pos = 0;
        state_.vel = 0;
        seq_       = nullptr;
        next_      = 0;
        switch_seq_ = nullptr;
        tick_       = 0;
        underrun_   = false;
        oversize_   = false;
    }

    // ================= パルス ISR =================
    // 周期ごとに1回。差し替えの要求があれば、まずそれを済ませてから1周期進める。
    void isr_step() noexcept {
        const PulseSequence* p = switch_seq_;
        if (p != nullptr) {
            switch_seq_ = nullptr;
            do_switch(p);
        }
        tick_ = tick_ + 1;   // ISR が動いたことを snapshot() / post_immediate() に知らせる
        run();
    }

    // ISR の後半で呼ぶ。空きがある限り、列の次のオブジェクトをリングに作る（最大 max_count 個）。
    uint32_t refill(uint32_t max_count) noexcept {
        uint32_t made = 0;
        while (made < max_count && seq_ != nullptr && next_ < seq_->count) {
            if (!push(seq_->steps[next_])) break;   // 空きが足りない。次の周期で
            ++next_;
            ++made;
        }
        return made;
    }

    // ================= メインループ =================
    // 計画のもとにする状態を読む。返す値は post_immediate() に渡す。
    uint32_t snapshot(AxisState& s) const noexcept {
        const uint32_t key = pulse_irq_save();
        s = state_;
        const uint32_t t = tick_;
        pulse_irq_restore(key);
        return t;
    }

    // snapshot() の後に ISR が1回も入っていなければ、次の ISR の頭で必ず seq に切り替わる（true）。
    // 入っていたら false。そのときは snapshot() からやり直す。
    // 切り替わると、先読みしていたものも実行中のものも捨てて、seq の先頭から始まる。
    // seq の最初のオブジェクトの begin() には、snapshot() で読んだのと同じ状態が渡る。
    // seq（とその Params）は、次の列に切り替わるまで書き換えないこと。
    // 列が nullptr や空のとき、リングに入らないとき（oversize() が true）も false。
    // この2つは、やり直しても成功しない。
    bool post_immediate(const PulseSequence* seq, uint32_t tick) noexcept {
        oversize_ = false;
        if (seq == nullptr || seq->count == 0) return false;
        if (!all_fit(seq)) return false;
        const uint32_t key = pulse_irq_save();
        const bool     ok  = (tick_ == tick);   // snapshot() の後に ISR が入っていない
        if (ok) switch_seq_ = seq;              // 次の ISR の頭で拾われる
        pulse_irq_restore(key);
        return ok;
    }

    // 渡した列を最後まで実行し終えたか（リングが空で、作り残しもない）
    bool finished() const noexcept {
        return switch_seq_ == nullptr && count_ == 0 && (seq_ == nullptr || next_ >= seq_->count);
    }

    bool             underrun() const noexcept { return underrun_; }
    bool             oversize() const noexcept { return oversize_; }   // 直前の post_immediate が、リングに入らない列で断られた
    // 以下は表示用（ISR と同時に読むと途中の値もありうる）
    const AxisState& state()      const noexcept { return state_; }
    uint32_t         count()      const noexcept { return count_; }   // リングの中のオブジェクト数
    uint32_t         used_bytes() const noexcept { return used_; }
    uint32_t         capacity()   const noexcept { return cap_; }

private:
    // ---- リングの1件分 ----
    // [Rec][オブジェクト本体] を8バイト境界で並べる。size は Rec を含めた全体。
    // gen == nullptr の Rec は「ここから先は使っていない。先頭へ戻る」の印。
    struct Rec {
        uint32_t  size;
        PulseGen* gen;
    };
    static uint32_t round_up(uint32_t n) noexcept { return (n + kPulseAlign - 1) & ~(kPulseAlign - 1); }
    static uint32_t rec_bytes() noexcept { return round_up(static_cast<uint32_t>(sizeof(Rec))); }
    static uint32_t need(const PulseStep& st) noexcept { return rec_bytes() + round_up(st.size); }
    Rec* rec_at(uint32_t off) const noexcept { return reinterpret_cast<Rec*>(buf_ + off); }

    // 列の中に、この軸のリングより大きいものがないか（あれば一生入らない）
    bool all_fit(const PulseSequence* seq) noexcept {
        for (uint32_t i = 0; i < seq->count; ++i) {
            if (need(seq->steps[i]) > cap_) {
                oversize_ = true;
                assert(!"pulse generator is larger than the axis ring");
                return false;
            }
        }
        return true;
    }

    // 末尾に1件作る。空きが足りなければ false。
    bool push(const PulseStep& st) noexcept {
        const uint32_t n = need(st);
        if (count_ == 0) { head_ = 0; tail_ = 0; used_ = 0; }   // 空なら先頭から
        uint32_t at;
        if (tail_ > head_ || count_ == 0) {          // 使用中は [head, tail)
            if (n <= cap_ - tail_) {
                at = tail_;
            } else if (n <= head_) {                  // 末尾に入らないので先頭へ戻る
                if (cap_ - tail_ >= rec_bytes()) {
                    Rec* mark = rec_at(tail_);
                    mark->size = cap_ - tail_;
                    mark->gen  = nullptr;
                }
                used_ += cap_ - tail_;
                at = 0;
            } else {
                return false;
            }
        } else {                                      // 一周している。空きは [tail, head)
            if (n > head_ - tail_) return false;
            at = tail_;
        }
        Rec* r  = rec_at(at);
        r->gen  = st.build(buf_ + at + rec_bytes(), st.params);
        r->size = n;
        tail_   = at + n;
        used_  += n;
        ++count_;
        assert(used_ <= cap_);
        return true;
    }

    // 先頭の1件（なければ nullptr）
    Rec* front() noexcept {
        if (count_ == 0) return nullptr;
        if (cap_ - head_ < rec_bytes() || rec_at(head_)->gen == nullptr) {   // 戻りの印
            used_ -= cap_ - head_;
            head_  = 0;
        }
        return rec_at(head_);
    }

    // 先頭の1件を捨てる
    void pop() noexcept {
        Rec* r  = rec_at(head_);
        head_  += r->size;
        used_  -= r->size;
        --count_;
    }

    // ---- ISR：差し替え ----
    // リングを丸ごと空にして、新しい列の最初の1個を作る。空なので必ず入る（all_fit で確認済み）。
    void do_switch(const PulseSequence* p) noexcept {
        head_ = 0; tail_ = 0; used_ = 0; count_ = 0;
        push(p->steps[0]);
        started_ = false;   // この後の run() で begin(state_) が呼ばれる
        seq_  = p;
        next_ = 1;
    }

    // ---- ISR：リングの先頭から実行する ----
    void run() noexcept {
        for (Rec* r = front(); r != nullptr; r = front()) {
            if (!started_) { r->gen->begin(state_); started_ = true; }
            if (r->gen->step(state_)) return;
            pop();   // 終わったので捨てる。その場所は refill が次に使う
            started_ = false;
        }
        // 何もない。止まっていれば待機。動いていたら補充が間に合わなかった（パルスはここで止まる）
        if (state_.vel != 0) {
            underrun_ = true;
            state_.vel = 0;
        }
    }

    // リング（ISR と refill だけが触る）
    unsigned char* buf_;
    uint32_t       cap_;
    uint32_t       head_;    // 先頭の1件（実行中）の位置
    uint32_t       tail_;    // 次に作る位置
    uint32_t       used_;    // 使っているバイト数（戻りの印の分も含む）
    uint32_t       count_;   // 入っている件数
    bool           started_; // 先頭の1件の begin() を呼んだか

    AxisState state_;

    // 補充が読んでいる列
    const PulseSequence* seq_;
    uint32_t             next_;

    // メインループとのやりとり（書くのは割り込み禁止の中か ISR の中だけ）
    volatile uint32_t                      tick_;        // ISR が動いた回数
    const PulseSequence* volatile          switch_seq_;  // 次の ISR で切り替える列（なければ nullptr）
    volatile bool                          underrun_;
    volatile bool                          oversize_;
};

// バイト列と軸。丸ごと ATCM の .atcm_noinit に置く。
template <uint32_t kBytes, uint32_t kMaxAxes>
struct PulsePool {
    alignas(kPulseAlign) unsigned char bytes[kBytes];
    PulseAxis axes[kMaxAxes];
    uint32_t  axis_count;
    uint32_t  bytes_per_axis;

    // 起動時に1回。バイト列を n 軸で等分し、各軸に連続した区画を渡す。1軸あたりのバイト数を返す。
    uint32_t init(uint32_t n) noexcept {
        if (n == 0 || n > kMaxAxes) return 0;
        const uint32_t per = (kBytes / n) & ~(kPulseAlign - 1);
        if (per == 0) return 0;
        for (uint32_t i = 0; i < n; ++i) axes[i].init(&bytes[i * per], per);
        axis_count     = n;
        bytes_per_axis = per;
        return per;
    }
};
