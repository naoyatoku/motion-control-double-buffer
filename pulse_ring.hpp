#pragma once

// パルス掃き出しオブジェクトのプールとリング（簡単なサンプル）
//
// ・ATCM にバイト列を1本置き、起動時に軸数で等分する。
// ・各軸は自分の区画を「可変長のリング」として使う。掃き出しオブジェクト
//   （PulseGen の派生クラス）は、それぞれ自分の大きさの分だけ場所を取る。
//   箱の大きさを決めておく必要はない。
// ・列（PulseStep の配列）は SYSTEM_RAM に置く。列の1個ごとに、作り方を選べる:
//     step_of<T>(params)      ISR が params からリングの中に作る（コンストラクタは ISR で動く）
//     step_copy_of(prebuilt)  メインループが SYSTEM_RAM に作っておいた完成品を、ISR がリングに
//                             コピーする（重い計算はメインループで済ませられる）
//   どちらでも、オブジェクトの実体は必ずリング（TCM）の中に置かれ、そこで実行される。
// ・動いている間に作業用のメモリが要るジェネレータは、各軸の作業領域（PulseWork）を使える。
//   1軸で同時に動くのは1つだけなので、begin() の直前に空にして、そのジェネレータが使う。
// ・大きなデータが要るジェネレータは、自分で好きなメモリ（SYSTEM_RAM の表など）を指してよい。
//   その表は、そのジェネレータが使われ終わるまで残しておくこと。
//   ただし、オブジェクトの中に「自分自身の中を指すポインタ」は持たないこと（コピーで壊れる）。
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
// ・ISR の時間:
//   1回の ISR で作るオブジェクトは、どの軸も最大1個（切り替えた軸は、その周期の補充をしない）。
//   なので最悪でも「軸数 ×（パルス計算 + 1個の構築）」で頭打ちになる。
//   PulsePool が毎周期 ISR の時間を測り、周期の warn_percent %（既定 50%）を超えたら
//   near_count、周期を超えたら over_count を数える。開発中に「ぎりぎりで危ない」と分かる。
//   起動時に measure_worst_case() で、その装置での最悪の場合を実際に動かして測れる。
//
// 呼ぶ側の約束:
//   PulsePool::step_all()   : パルス ISR の前半（この後でパルスの出力をハードウェアに書く）
//   PulsePool::refill_all() : パルス ISR の後半
//                             リングを触るのはこの2つだけなので、リングに排他は要らない。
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

// ---- 時間を測る ----
// pulse_now() の単位は、実機では CPU のサイクル数（PMCCNTR）、PC では ns。
// 実機では起動時に1回 pulse_cycle_counter_init() を呼んで、サイクルカウンタを動かしておく。
#if defined(__GNUC__) && defined(__arm__)
inline void pulse_cycle_counter_init() noexcept {
    uint32_t pmcr;
    __asm volatile("mrc p15, 0, %0, c9, c12, 0" : "=r"(pmcr));
    __asm volatile("mcr p15, 0, %0, c9, c12, 0" : : "r"(pmcr | 1u | 4u));   // PMCR: E=有効, C=0から
    __asm volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(1u << 31));        // PMCNTENSET: サイクルカウンタ
}
inline uint32_t pulse_now() noexcept {
    uint32_t c;
    __asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(c));                // PMCCNTR
    return c;
}
#else
#include <chrono>
inline void     pulse_cycle_counter_init() noexcept {}
inline uint32_t pulse_now() noexcept {
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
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
// 派生クラスごとに大きさもパラメータも違ってよい。派生クラスには次のものを用意する:
//   step_of で使うなら        : struct Params { ... }; と explicit Xxx(const Params&) noexcept;
//   step_copy_of で使うなら   : コピーコンストラクタ（ふつうは書かなくてよい）
class PulseWork;

class PulseGen {
public:
    // ISR がこのオブジェクトを使い始めるときに1回呼ぶ。今の位置・速度から計画を立てる場所。
    // work はこの軸の作業領域。空の状態で渡され、このジェネレータが終わるまで使える。
    virtual void begin(const AxisState& s, PulseWork& work) noexcept = 0;

    // 1周期分進める。もう終わっていたら何もせず false。
    virtual bool step(AxisState& s) noexcept = 0;

protected:
    // 仮想デストラクタにはしない。リングの場所は上書きして使い回すので、デストラクタは呼ばれない。
    ~PulseGen() = default;
};

static constexpr uint32_t kPulseAlign = 8;   // リングの中の置き場所はすべて8バイト境界

// ---- 各軸の作業領域（アリーナ） ----
// その軸でいま動いているジェネレータだけが使う。begin() の直前に空になるので、使えるのは
// そのジェネレータが終わるまで（次のジェネレータに切り替わったら中身は消える）。
// 置き場所は呼ぶ側が決める（TCM でも SYSTEM_RAM でもよい）。確保は先頭から切り出すだけで、
// 時間は一定。個別の解放はない。
class PulseWork {
public:
    void set(unsigned char* buf, uint32_t cap) noexcept {
        buf_ = buf; cap_ = cap; used_ = 0; peak_ = 0; overflow_ = false;
    }
    void reset() noexcept { used_ = 0; }

    // bytes バイトを確保する（8バイト境界）。足りなければ nullptr を返し、overflow() が立つ
    // （デバッグビルドでは assert で止まる）。
    void* alloc(uint32_t bytes) noexcept {
        const uint32_t n = (bytes + kPulseAlign - 1) & ~(kPulseAlign - 1);
        if (n > cap_ - used_) {
            overflow_ = true;
            assert(!"axis work area is too small");
            return nullptr;
        }
        void* p = buf_ + used_;
        used_ += n;
        if (used_ > peak_) peak_ = used_;
        return p;
    }
    template <class T>
    T* alloc_array(uint32_t count) noexcept {
        static_assert(alignof(T) <= kPulseAlign, "T needs a larger alignment than the work area has");
        return static_cast<T*>(alloc(count * static_cast<uint32_t>(sizeof(T))));
    }

    uint32_t capacity() const noexcept { return cap_; }
    uint32_t peak()     const noexcept { return peak_; }       // これまでの最大使用量（開発中に見る）
    bool     overflow() const noexcept { return overflow_; }   // 足りなかったことがある

private:
    unsigned char* buf_;
    uint32_t       cap_;
    uint32_t       used_;
    uint32_t       peak_;
    bool           overflow_;
};

// ---- 列（SYSTEM_RAM に置く） ----
// 列の1個分：どの派生クラスを、どのパラメータで作るか。
struct PulseStep {
    PulseGen*   (*build)(void* where, const void* params);   // where に作り、基底ポインタを返す
    const void* params;                                      // Params か、完成品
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

template <class T>
PulseGen* copy_as(void* where, const void* prebuilt) noexcept {
    return new (where) T(*static_cast<const T*>(prebuilt));   // 完成品をコピーコンストラクタで写す
}

// 列の1個分を、完成品のコピーで作る。例: step_copy_of(prebuilt_ramp)
// prebuilt はメインループで作って SYSTEM_RAM に置き、その列が使われ終わるまで残しておくこと。
template <class T>
PulseStep step_copy_of(const T& prebuilt) noexcept {
    static_assert(std::is_base_of<PulseGen, T>::value,          "T must derive from PulseGen");
    static_assert(alignof(T) <= kPulseAlign,                    "T needs a larger alignment than the ring has");
    static_assert(std::is_trivially_destructible<T>::value,     "T must be trivially destructible: the ring is overwritten without destroying");
    static_assert(std::is_nothrow_copy_constructible<T>::value, "T must be copy constructible without throwing");
    PulseStep s = { &copy_as<T>, &prebuilt, static_cast<uint32_t>(sizeof(T)) };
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
    // 作業領域を渡す（なくてもよい。そのときは alloc が nullptr を返す）。init() の後で呼ぶ。
    void set_work(unsigned char* buf, uint32_t cap) noexcept { work_.set(buf, cap); }

    void init(unsigned char* buf, uint32_t cap) noexcept {
        work_.set(nullptr, 0);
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
    // この周期で切り替えたら true（そのときは、この周期の refill() を呼ばない）。
    bool isr_step() noexcept {
        const PulseSequence* p = switch_seq_;
        if (p != nullptr) {
            switch_seq_ = nullptr;
            do_switch(p);
        }
        tick_ = tick_ + 1;   // ISR が動いたことを snapshot() / post_immediate() に知らせる
        run();
        return p != nullptr;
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
    const PulseWork& work()     const noexcept { return work_; }       // 作業領域（peak() と overflow() を開発中に見る）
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
            if (!started_) { work_.reset(); r->gen->begin(state_, work_); started_ = true; }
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
    PulseWork work_;      // いま動いているジェネレータの作業領域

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

    // ---- ISR の時間の見張り（単位は pulse_now() の単位） ----
    uint32_t  period;       // ISR の周期
    uint32_t  warn;         // これを超えたら注意（周期の warn_percent %）
    uint32_t  last_time;    // 直近の ISR の時間（step_all の頭から refill_all の終わりまで）
    uint32_t  max_time;     // これまでの最大
    uint32_t  near_count;   // warn を超えた回数。0 でなければ「ぎりぎりで危ない」
    uint32_t  over_count;   // 周期を超えた回数。0 でなければ間に合っていない

    // 起動時に1回。バイト列を n 軸で等分し、各軸に連続した区画を渡す。1軸あたりのバイト数を返す。
    // period_ticks は ISR の周期を pulse_now() の単位で（実機: CPU のクロック / 1000 で 1ms）。
    uint32_t init(uint32_t n, uint32_t period_ticks, uint32_t warn_percent = 50) noexcept {
        if (n == 0 || n > kMaxAxes) return 0;
        const uint32_t per = (kBytes / n) & ~(kPulseAlign - 1);
        if (per == 0) return 0;
        axis_count     = n;
        bytes_per_axis = per;
        work_          = nullptr;
        work_per_axis  = 0;
        init_axes();
        period         = period_ticks;
        warn           = static_cast<uint32_t>(static_cast<uint64_t>(period_ticks) * warn_percent / 100);
        clear_time();
        return per;
    }

    // ISR の前半：全軸を1周期進める（必要なら切り替える）。この後でパルスの出力を書く。
    void step_all() noexcept {
        start_ = pulse_now();
        for (uint32_t i = 0; i < axis_count; ++i) switched_[i] = axes[i].isr_step();
    }

    // ISR の後半：切り替えなかった軸だけ、1個ずつ補充する。ISR の時間を記録する。
    void refill_all() noexcept {
        for (uint32_t i = 0; i < axis_count; ++i) {
            if (!switched_[i]) axes[i].refill(1);
        }
        last_time = pulse_now() - start_;
        if (last_time > max_time) max_time = last_time;
        if (last_time > warn)     ++near_count;
        if (last_time > period)   ++over_count;
    }

    bool near_limit() const noexcept { return near_count != 0; }   // 開発中に見る

    // 各軸の作業領域を、buf（size バイト、8バイト境界）を軸数で等分して渡す。init() の後で呼ぶ。
    // buf はどのメモリに置いてもよい（速さが要るなら TCM、大きさが要るなら SYSTEM_RAM）。
    uint32_t set_work(unsigned char* buf, uint32_t size) noexcept {
        work_         = buf;
        work_per_axis = (size / axis_count) & ~(kPulseAlign - 1);
        for (uint32_t i = 0; i < axis_count; ++i) axes[i].set_work(work_ + i * work_per_axis, work_per_axis);
        return work_per_axis;
    }
    uint32_t work_per_axis;

    void clear_time() noexcept {
        last_time = 0; max_time = 0; near_count = 0; over_count = 0;
    }

    // 起動時（ISR を動かす前）に呼ぶ。その装置での最悪の場合を実際に動かして、最大の時間を返す。
    //   1周期目: 全軸が同じ周期に heavy へ切り替わる（全軸で1個ずつ構築）
    //   2周期目: 全軸が heavy の2個目を補充する（全軸で1個ずつ構築）
    // heavy には、いちばん重いジェネレータを2個以上並べた列を渡す。
    // 測った後は、全軸を init し直し、時間の記録も消す。戻り値を warn と比べて判断する。
    uint32_t measure_worst_case(const PulseSequence* heavy) noexcept {
        for (uint32_t i = 0; i < axis_count; ++i) {
            AxisState s;
            axes[i].post_immediate(heavy, axes[i].snapshot(s));
        }
        clear_time();
        for (int k = 0; k < 2; ++k) {
            step_all();
            refill_all();
        }
        const uint32_t worst = max_time;
        init_axes();
        if (work_ != nullptr) set_work(work_, work_per_axis * axis_count);
        clear_time();
        return worst;
    }

private:
    void init_axes() noexcept {
        for (uint32_t i = 0; i < axis_count; ++i) axes[i].init(&bytes[i * bytes_per_axis], bytes_per_axis);
    }

    unsigned char* work_;
    uint32_t start_;
    bool     switched_[kMaxAxes];
};
