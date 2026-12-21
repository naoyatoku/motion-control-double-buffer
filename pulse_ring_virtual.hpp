#pragma once

// パルス掃き出しオブジェクトのプールと、軸ごとの箱（簡単なサンプル）
// 【仮想関数版】pulse_ring.hpp とは次の2点が違う:
//   ・列の1個分（PulseStep）は仮想関数 make() を持つクラス（pulse_ring.hpp は関数ポインタ＋void*）
//   ・軸ごとにリングで先読みせず、1個分の箱に、使い終わったらその場で次を作る
//   同じクラス名を使うので、2つを同じ .cpp で include しないこと。
//
// ・ATCM にバイト列を1本置き、起動時に軸数で等分する。各軸の区画が「1個分の箱」になる。
//   箱の大きさは、その軸で使ういちばん大きいジェネレータ以上にする。
// ・1軸で同時に動くジェネレータは1つだけ。今のジェネレータが終わったら、同じ ISR の中で
//   列の次を箱に作り、続けてその周期を進める（先読みはしない）。
// ・列（PulseStep へのポインタの配列）は SYSTEM_RAM に置く。列の1個ごとに、作り方を選べる:
//     StepOf<T>(params)       ISR が params から箱の中に作る（コンストラクタは ISR で動く）
//     StepCopyOf<T>(prebuilt) メインループが作っておいた完成品を、ISR が箱にコピーする
//                             （重い計算はメインループで済ませられる）
//     StepArgsOf<T, A...>     ISR がコンストラクタの引数から箱の中に作る（Params 構造体が要らない）
//   どれでも、オブジェクトの実体は必ず箱（TCM）の中に置かれ、そこで実行される。
//   StepOf / StepCopyOf / StepArgsOf は、Params・完成品・引数を自分の中にコピーして持つ。
// ・C++11 で書いてある（C++14 以降の機能は使わない）。
// ・命令を受けてから列を組み立てるときは PulsePlan を使う。関数のローカル変数で計画を立て、
//   PulsePlan に add() すると、中にコピーされる。PulsePlan は軸ごとに2つ用意し、
//   in_use() でない方に組み立てる（今動いている列の PulsePlan は書き換えない）。
// ・動いている間に作業用のメモリが要るジェネレータは、各軸の作業領域（PulseWork）を使える。
//   begin() の直前に空にして、そのジェネレータが使う。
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
//
// ・ジェネレータの約束: 最低1周期は動くこと（最初の step() で true を返す）。
//   1回の ISR で作るのは、どの軸も最大1個。作ったものが1周期も動かずに終わると、その周期は
//   出すものがない。動いていたら速度を0にして underrun() を立てる（デバッグで気づくため）。
//
// ・ISR の時間:
//   1回の ISR で作るオブジェクトは、どの軸も最大1個。なので最悪でも
//   「軸数 ×（終わったジェネレータの step + 1個の構築 + begin + step）」で頭打ちになる。
//   PulsePool が毎周期 ISR の時間を測り、周期の warn_percent %（既定 50%）を超えたら
//   near_count、周期を超えたら over_count を数える。開発中に「ぎりぎりで危ない」と分かる。
//   起動時に measure_worst_case() で、その装置での最悪の場合を実際に動かして測れる。
//   構築はパルスの出力を書く前に入るが、出力はハードウェアが次の 1ms 境界で確定させるので、
//   周期内に終わればパルスには影響しない。
//
// 呼ぶ側の約束:
//   PulsePool::step_all()   : パルス ISR（この後でパルスの出力をハードウェアに書く）
//                             箱を触るのはこれだけなので、箱に排他は要らない。
//   snapshot(), post_immediate(), in_use() など : メインループから

#include <cassert>

// container.hpp は、プロジェクトの _Assert(条件, 書式, ...) を使う。
// このリポジトリだけでビルドするときのために、なければ assert で代わりにする。
// （プロジェクトで _Assert が関数のときは、ここの3行を消して、その宣言を先に include する）
#ifndef _Assert
#define _Assert(cond, ...) assert(cond)
#endif
#include "container.hpp"

#include <cstddef>
#include <cstdint>
#include <new>
#include <tuple>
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
inline uint32_t pulse_irq_save() {
    uint32_t cpsr;
    __asm volatile("mrs %0, cpsr\n\tcpsid i" : "=r"(cpsr) : : "memory");
    return cpsr;
}
inline void pulse_irq_restore(uint32_t cpsr) {
    __asm volatile("msr cpsr_c, %0" : : "r"(cpsr) : "memory");
}
#else
inline uint32_t pulse_irq_save() { return 0; }
inline void     pulse_irq_restore(uint32_t) {}
#endif

// ---- 時間を測る ----
// pulse_now() の単位は、実機では CPU のサイクル数（PMCCNTR）、PC では ns。
// 実機では起動時に1回 pulse_cycle_counter_init() を呼んで、サイクルカウンタを動かしておく。
#if defined(__GNUC__) && defined(__arm__)
inline void pulse_cycle_counter_init() {
    uint32_t pmcr;
    __asm volatile("mrc p15, 0, %0, c9, c12, 0" : "=r"(pmcr));
    __asm volatile("mcr p15, 0, %0, c9, c12, 0" : : "r"(pmcr | 1u | 4u));   // PMCR: E=有効, C=0から
    __asm volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(1u << 31));        // PMCNTENSET: サイクルカウンタ
}
inline uint32_t pulse_now() {
    uint32_t c;
    __asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(c));                // PMCCNTR
    return c;
}
#else
#include <chrono>
inline void     pulse_cycle_counter_init() {}
inline uint32_t pulse_now() {
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
#endif

// 軸の状態。vel は1周期あたりのパルス数（符号つき）。
struct AxisState {
    int32_t pos;
    int32_t vel;
};

inline int32_t approach(int32_t v, int32_t target, int32_t step) {
    if (v < target) return (target - v > step) ? v + step : target;
    if (v > target) return (v - target > step) ? v - step : target;
    return v;
}

// ---- パルス掃き出しオブジェクトの基底 ----
// 派生クラスごとに大きさもパラメータも違ってよい。派生クラスには次のものを用意する:
//   StepOf で使うなら         : struct Params { ... }; と explicit Xxx(const Params&);
//   StepCopyOf で使うなら     : コピーコンストラクタ（ふつうは書かなくてよい）
//   StepArgsOf で使うなら     : 好きな引数のコンストラクタ
class PulseWork;

class PulseGen {
public:
    // ISR がこのオブジェクトを使い始めるときに1回呼ぶ。今の位置・速度から計画を立てる場所。
    // work はこの軸の作業領域。空の状態で渡され、このジェネレータが終わるまで使える。
    virtual void begin(const AxisState& s, PulseWork& work) = 0;

    // 1周期分進める。もう終わっていたら何もせず false。
    virtual bool step(AxisState& s) = 0;

protected:
    // 仮想デストラクタにはしない。箱の場所は上書きして使い回すので、デストラクタは呼ばれない。
    // そのため派生クラスは trivially destructible に限る（StepOf / StepCopyOf で検査する）。
    ~PulseGen() = default;
};

// 軸ごとの箱。次に書き込める位置（data()）と、大きさ・使用量（capacity()、used()）を container が持つ。
// ジェネレータは make() が data() の位置に作る（container の create() は使わないので used() は 0 のまま。
// data() は常に箱の先頭 = 8バイト境界）。
using PulseBox = container<PulseGen, 1>;

// 置き場所の境界（8バイト）。箱、作業領域、区画分けは、すべてこの値でそろえる。
static constexpr uint32_t kPulseAlign = 8;
inline uint32_t pulse_align_up(uint32_t n) { return (n + kPulseAlign - 1) & ~(kPulseAlign - 1); }
inline uint32_t pulse_align_down(uint32_t n) { return n & ~(kPulseAlign - 1); }

// T が箱に入れてよいジェネレータか（コンパイル時に検査する）
template <class T>
struct pulse_gen_check {
    static_assert(std::is_base_of<PulseGen, T>::value,      "T must derive from PulseGen");
    static_assert(alignof(T) <= kPulseAlign,                "T needs a larger alignment than the box has");
    static_assert(std::is_trivially_destructible<T>::value, "T must be trivially destructible: the box is reused without destroying");
    static constexpr bool ok = true;
};

// ---- 各軸の作業領域（アリーナ） ----
// その軸でいま動いているジェネレータだけが使う。begin() の直前に空になるので、使えるのは
// そのジェネレータが終わるまで（次のジェネレータに切り替わったら中身は消える）。
// 置き場所は呼ぶ側が決める（TCM でも SYSTEM_RAM でもよい）。確保は先頭から切り出すだけで、
// 時間は一定。個別の解放はない。
class PulseWork {
public:
    void set(unsigned char* buf, uint32_t cap) {
        buf_ = buf; cap_ = cap; used_ = 0; peak_ = 0; overflow_ = false;
    }
    void reset() { used_ = 0; }

    // bytes バイトを確保する（8バイト境界）。足りなければ nullptr を返し、overflow() が立つ
    // （デバッグビルドでは assert で止まる）。
    void* alloc(uint32_t bytes) {
        const uint32_t n = pulse_align_up(bytes);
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
    T* alloc_array(uint32_t count) {
        static_assert(alignof(T) <= kPulseAlign, "T needs a larger alignment than the work area has");
        return static_cast<T*>(alloc(count * static_cast<uint32_t>(sizeof(T))));
    }

    uint32_t capacity() const { return cap_; }
    uint32_t peak()     const { return peak_; }       // これまでの最大使用量（開発中に見る）
    bool     overflow() const { return overflow_; }   // 足りなかったことがある

private:
    unsigned char* buf_;
    uint32_t       cap_;
    uint32_t       used_;
    uint32_t       peak_;
    bool           overflow_;
};

// ---- 列（SYSTEM_RAM に置く） ----
// 列の1個分 = 「どの派生クラスを、何から作るか」を知っているオブジェクト。
// ISR は make() を呼ぶだけで、型は StepOf / StepCopyOf の中の placement new が知っている。
class PulseStep {
public:
    // where（軸の箱の先頭。8バイト境界）に作る。cap は where から使えるバイト数。
    // 入らなければ（sizeof(派生クラス) > cap）何も書かずに nullptr を返す。
    virtual PulseGen* make(void* where, uint32_t cap) const = 0;
    uint32_t size() const { return size_; }              // sizeof(派生クラス)。入るかを作る前に調べる

    // 仮想デストラクタにはしない。派生クラスは trivially destructible（PulsePlan で検査する）なので、
    // PulsePlan の container::clear() が基底のデストラクタを呼んでも何もしない。
    ~PulseStep() = default;

protected:
    constexpr explicit PulseStep(uint32_t size) : size_(size) {}

private:
    uint32_t size_;
};

// Params から作る。例: static const StepOf<RampGen> kUp(kRampParams);
// Params は中にコピーして持つので、渡した元の変数は消えてもよい。
template <class T>
class StepOf : public PulseStep {
    static_assert(pulse_gen_check<T>::ok, "");
public:
    constexpr explicit StepOf(const typename T::Params& params)
        : PulseStep(static_cast<uint32_t>(sizeof(T))), params_(params) {}

    PulseGen* make(void* where, uint32_t cap) const override {
        if (sizeof(T) > cap) return nullptr;   // 入らない。箱の外には書かない
        return new (where) T(params_);
    }

private:
    typename T::Params params_;
};

// 完成品をコピーして作る。例: static const StepCopyOf<RampGen> kUp(prebuilt_ramp);
// 完成品は中にコピーして持つ（重い計算はメインループで済ませ、ISR は箱に写すだけ）。
template <class T>
class StepCopyOf : public PulseStep {
    static_assert(pulse_gen_check<T>::ok, "");
public:
    constexpr explicit StepCopyOf(const T& prebuilt)
        : PulseStep(static_cast<uint32_t>(sizeof(T))), prebuilt_(prebuilt) {}

    PulseGen* make(void* where, uint32_t cap) const override {
        if (sizeof(T) > cap) return nullptr;   // 入らない。箱の外には書かない
        return new (where) T(prebuilt_);
    }

private:
    T prebuilt_;
};

// コンストラクタの引数から作る。例: plan.add_args<RampGen>(vel, 1, 10u);
// Params 構造体がなくても、T のどのコンストラクタでも使える。引数は中にコピーして持つ
// （ローカル変数を渡してよい。ただしローカル変数を指すポインタや参照は渡さないこと）。
// C++11 には std::index_sequence がないので、引数を並べ直すための番号の列を自前で作る。
template <std::size_t... I> struct pulse_index_seq {};
template <std::size_t N, std::size_t... I>
struct pulse_make_index : pulse_make_index<N - 1, N - 1, I...> {};
template <std::size_t... I>
struct pulse_make_index<0, I...> { typedef pulse_index_seq<I...> type; };

template <class T, class... A>
class StepArgsOf : public PulseStep {
    static_assert(pulse_gen_check<T>::ok, "");
public:
    explicit StepArgsOf(const A&... a)
        : PulseStep(static_cast<uint32_t>(sizeof(T))), args_(a...) {}

    PulseGen* make(void* where, uint32_t cap) const override {
        if (sizeof(T) > cap) return nullptr;   // 入らない。箱の外には書かない
        return build(where, typename pulse_make_index<sizeof...(A)>::type());
    }

private:
    template <std::size_t... I>
    PulseGen* build(void* where, pulse_index_seq<I...>) const {
        return new (where) T(std::get<I>(args_)...);   // 持っている引数を順に渡す
    }

    std::tuple<A...> args_;
};

// 列。count は1以上。
struct PulseSequence {
    const PulseStep* const* steps;
    uint32_t         count;
};

// ---- 命令を受けてから組み立てる列（SYSTEM_RAM に置く） ----
// 最大 kMaxSteps 個のステップを、kBytes バイトの中に作る。
//   plan.clear();
//   plan.add<RampGen>(params);         params はローカル変数でよい（中にコピーされる）
//   plan.add_copy(prebuilt);           完成品もローカル変数でよい
//   plan.add_args<RampGen>(v, 1, 10u); コンストラクタの引数をそのまま渡す（中にコピーされる）
//   ax.post_immediate(plan.sequence(), t);
// 渡した後、その軸が in_use(plan.sequence()) の間は、clear() も add() もしないこと。
template <uint32_t kMaxSteps, uint32_t kBytes>
class PulsePlan {
public:
    PulsePlan() : store_(bytes_) { clear(); }

    void clear() {
        store_.clear();
        seq_.steps = store_.base_adr();   // container のポインタの配列が、そのまま列になる
        seq_.count = 0;
    }

    // Params から作るステップを足す。入りきらなければ false（デバッグビルドでは assert で止まる）
    template <class T>
    bool add(const typename T::Params& params) { return put<StepOf<T>>(params); }
    // 完成品をコピーするステップを足す
    template <class T>
    bool add_copy(const T& prebuilt) { return put<StepCopyOf<T>>(prebuilt); }
    // コンストラクタの引数から作るステップを足す。例: plan.add_args<RampGen>(vel, 1, 10u);
    template <class T, class... A>
    bool add_args(const A&... a) { return put<StepArgsOf<T, typename std::decay<A>::type...>>(a...); }

    const PulseSequence* sequence() const { return &seq_; }
    uint32_t             count()    const { return seq_.count; }
    uint32_t             used()     const { return static_cast<uint32_t>(store_.used()); }   // 容量チューニング用

private:
    template <class S, class... A>
    bool put(const A&... a) {
        static_assert(std::is_trivially_destructible<S>::value, "a step must be trivially destructible");
        if (seq_.count >= kMaxSteps) {
            assert(!"PulsePlan: too many steps");
            return false;
        }
        if (!store_.template can_create<S>()) {
            assert(!"PulsePlan: out of bytes");
            return false;
        }
        store_.template create<S>(seq_.count, a...);   // seq_.count 番目に作る
        ++seq_.count;
        return true;
    }

    // ステップの置き場所。番号順に作るだけ
    alignas(kPulseAlign) unsigned char bytes_[kBytes];
    container<PulseStep, kMaxSteps>    store_;
    PulseSequence                      seq_;
};

class PulseAxis {
public:
    // 起動時（ISR を動かす前）に1回。全メンバをここで設定する（NOLOAD に置くため）。
    // buf / cap がこの軸の箱になる。
    void init(unsigned char* buf, uint32_t cap) {
        work_.set(nullptr, 0);
        box_.init(buf, cap);
        cur_        = nullptr;
        started_    = false;
        state_.pos  = 0;
        state_.vel  = 0;
        seq_        = nullptr;
        next_       = 0;
        switch_seq_ = nullptr;
        tick_       = 0;
        underrun_   = false;
        oversize_   = false;
    }

    // 作業領域を渡す（なくてもよい。そのときは alloc が nullptr を返す）。init() の後で呼ぶ。
    void set_work(unsigned char* buf, uint32_t cap) { work_.set(buf, cap); }

    // ================= パルス ISR =================
    // 周期ごとに1回。差し替えの要求があれば、まずそれを済ませてから1周期進める。
    void isr_step() {
        const PulseSequence* p = switch_seq_;
        if (p != nullptr) {
            switch_seq_ = nullptr;
            seq_  = p;          // 今のジェネレータは捨てて、p の先頭から
            next_ = 0;
            cur_  = nullptr;
        }
        tick_ = tick_ + 1;   // ISR が動いたことを snapshot() / post_immediate() に知らせる
        run();
    }

    // ================= メインループ =================
    // 計画のもとにする状態を読む。返す値は post_immediate() に渡す。
    uint32_t snapshot(AxisState& s) const {
        const uint32_t key = pulse_irq_save();
        s = state_;
        const uint32_t t = tick_;
        pulse_irq_restore(key);
        return t;
    }

    // snapshot() の後に ISR が1回も入っていなければ、次の ISR の頭で必ず seq に切り替わる（true）。
    // 入っていたら false。そのときは snapshot() からやり直す。
    // 切り替わると、実行中のものは捨てて、seq の先頭から始まる。
    // seq の最初のオブジェクトの begin() には、snapshot() で読んだのと同じ状態が渡る。
    // seq は、in_use(seq) が false になるまで書き換えないこと。
    // 列が nullptr や空のとき、箱に入らないものがあるとき（oversize() が true）も false。
    // この2つは、やり直しても成功しない。
    // 切り替え待ちの列があっても、上書きする（後に渡した方が勝つ）。
    bool post_immediate(const PulseSequence* seq, uint32_t tick) {
        oversize_ = false;
        if (seq == nullptr || seq->count == 0) return false;
        if (!all_fit(seq)) return false;
        const uint32_t key = pulse_irq_save();
        const bool     ok  = (tick_ == tick);   // snapshot() の後に ISR が入っていない
        if (ok) switch_seq_ = seq;              // 次の ISR の頭で拾われる
        pulse_irq_restore(key);
        return ok;
    }

    // seq をこの軸が使っているか（今動いている列か、次の ISR で切り替える列）。
    // false なら、その列（PulsePlan）を書き換えてよい。切り替えた時点で、古い列から作った
    // ジェネレータは捨てられている。
    bool in_use(const PulseSequence* seq) const {
        const uint32_t key = pulse_irq_save();
        const bool     r   = (seq == seq_ || seq == switch_seq_);
        pulse_irq_restore(key);
        return r;
    }

    // 渡した列を最後まで実行し終えたか（動いているものも、作り残しもない）
    bool finished() const {
        return switch_seq_ == nullptr && cur_ == nullptr && (seq_ == nullptr || next_ >= seq_->count);
    }

    bool             underrun() const { return underrun_; }
    bool             oversize() const { return oversize_; }   // 直前の post_immediate が、箱に入らない列で断られた
    const PulseWork& work()     const { return work_; }       // 作業領域（peak() と overflow() を開発中に見る）
    // 以下は表示用（ISR と同時に読むと途中の値もありうる）
    const AxisState& state()      const { return state_; }
    bool             running()    const { return cur_ != nullptr; }   // 箱にジェネレータがいる
    uint32_t         used_bytes() const { return cur_ != nullptr ? seq_->steps[next_ - 1]->size() : 0; }   // 箱の中のジェネレータの大きさ
    uint32_t         capacity()   const { return static_cast<uint32_t>(box_.capacity()); }

private:
    // 列の中に、この軸の箱より大きいものがないか（あれば一生入らない）
    bool all_fit(const PulseSequence* seq) {
        for (uint32_t i = 0; i < seq->count; ++i) {
            if (seq->steps[i]->size() > box_.capacity()) {   // 箱の先頭は8バイト境界なので、大きさだけで決まる
                oversize_ = true;
                assert(!"pulse generator is larger than the axis box");
                return false;
            }
        }
        return true;
    }

    // ---- ISR：1周期進める ----
    // 今のジェネレータが終わったら、同じ周期の中で列の次を箱に作って続ける。
    // 作るのは1周期に1個まで（ISR の時間の上限を守るため）。
    void run() {
        bool built = false;
        for (;;) {
            if (cur_ == nullptr) {
                if (built || seq_ == nullptr || next_ >= seq_->count) break;   // 作るものがない／もう1個作った
                // 前のジェネレータの上に作る（trivially destructible なので、消す処理は要らない）。
                // make() には箱の先頭と残り容量だけを渡す（入らなければ作らずに nullptr）
                const PulseStep& st = *seq_->steps[next_++];
                cur_ = st.make(box_.data(), static_cast<uint32_t>(box_.capacity() - box_.used()));
                if (cur_ == nullptr) {
                    // post_immediate で確認済みなので、ここには来ないはず。来たら作り間違い。
                    // リリースビルドでは、このステップを飛ばして、この周期は出すものなしにする。
                    assert(!"pulse generator does not fit the axis box");
                    break;
                }
                built    = true;
                started_ = false;
            }
            if (!started_) { work_.reset(); cur_->begin(state_, work_); started_ = true; }
            if (cur_->step(state_)) return;   // この周期のパルスが決まった
            cur_ = nullptr;                   // 終わった
        }
        // この周期に出すものがない。止まっていれば待機。動いていたら、1周期も動かない
        // ジェネレータがあった（パルスはここで止まる）
        if (state_.vel != 0) {
            underrun_  = true;
            state_.vel = 0;
        }
    }

    // 箱（ISR だけが触る）。init() で渡されたバイト列（8バイト境界）
    PulseBox  box_;
    PulseGen* cur_;       // 箱の中で動いているジェネレータ（いなければ nullptr）
    bool      started_;   // cur_ の begin() を呼んだか

    AxisState state_;
    PulseWork work_;      // いま動いているジェネレータの作業領域

    // 今の列と、次に作るのは何番目か
    const PulseSequence* seq_;
    uint32_t             next_;

    // メインループとのやりとり（書くのは割り込み禁止の中か ISR の中だけ）
    volatile uint32_t                      tick_;        // ISR が動いた回数
    const PulseSequence* volatile          switch_seq_;  // 次の ISR で切り替える列（なければ nullptr）
    volatile bool                          underrun_;
    volatile bool                          oversize_;
};

// バイト列と軸。丸ごと ATCM の .atcm_noinit に置く。バイト列を軸数で分けて、各軸の箱にする。
template <uint32_t kBytes, uint32_t kMaxAxes>
struct PulsePool {
    alignas(kPulseAlign) unsigned char bytes[kBytes];
    PulseAxis axes[kMaxAxes];
    uint32_t  axis_count;
    uint32_t  bytes_per_axis;

    // ---- ISR の時間の見張り（単位は pulse_now() の単位） ----
    uint32_t  period;       // ISR の周期
    uint32_t  warn;         // これを超えたら注意（周期の warn_percent %）
    uint32_t  last_time;    // 直近の ISR の時間（step_all の頭から終わりまで）
    uint32_t  max_time;     // これまでの最大
    uint32_t  near_count;   // warn を超えた回数。0 でなければ「ぎりぎりで危ない」
    uint32_t  over_count;   // 周期を超えた回数。0 でなければ間に合っていない

    // 起動時に1回。バイト列を n 軸で等分し、各軸の箱にする。1軸あたりのバイト数（箱の大きさ）を返す。
    // period_ticks は ISR の周期を pulse_now() の単位で（実機: CPU のクロック / 1000 で 1ms）。
    uint32_t init(uint32_t n, uint32_t period_ticks, uint32_t warn_percent = 50) {
        if (n == 0 || n > kMaxAxes) return 0;
        const uint32_t per = pulse_align_down(kBytes / n);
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

    // ISR：全軸を1周期進める（必要なら切り替え、終わったら次を作る）。この後でパルスの出力を書く。
    // かかった時間を記録する。
    void step_all() {
        const uint32_t start = pulse_now();
        for (uint32_t i = 0; i < axis_count; ++i) axes[i].isr_step();
        last_time = pulse_now() - start;
        if (last_time > max_time) max_time = last_time;
        if (last_time > warn)     ++near_count;
        if (last_time > period)   ++over_count;
    }

    bool near_limit() const { return near_count != 0; }   // 開発中に見る

    // 各軸の作業領域を、buf（size バイト、8バイト境界）を軸数で等分して渡す。init() の後で呼ぶ。
    // buf はどのメモリに置いてもよい（速さが要るなら TCM、大きさが要るなら SYSTEM_RAM）。
    uint32_t set_work(unsigned char* buf, uint32_t size) {
        work_         = buf;
        work_per_axis = pulse_align_down(size / axis_count);
        for (uint32_t i = 0; i < axis_count; ++i) axes[i].set_work(work_ + i * work_per_axis, work_per_axis);
        return work_per_axis;
    }
    uint32_t work_per_axis;

    void clear_time() {
        last_time = 0; max_time = 0; near_count = 0; over_count = 0;
    }

    // 起動時（ISR を動かす前）に呼ぶ。その装置での最悪の場合を実際に動かして、最大の時間を返す。
    // 全軸が同じ周期に heavy へ切り替わり、heavy を最後まで動かす。ジェネレータが終わって
    // 次を作る周期（全軸で1個ずつ構築）が、いちばん重い周期になる。
    // heavy には、いちばん重いジェネレータを2個以上並べた列を渡す（最大 1000 周期まで動かす）。
    // 測った後は、全軸を init し直し、時間の記録も消す。戻り値を warn と比べて判断する。
    uint32_t measure_worst_case(const PulseSequence* heavy) {
        for (uint32_t i = 0; i < axis_count; ++i) {
            AxisState s;
            axes[i].post_immediate(heavy, axes[i].snapshot(s));
        }
        clear_time();
        for (int k = 0; k < 1000 && !all_finished(); ++k) step_all();
        const uint32_t worst = max_time;
        init_axes();
        if (work_ != nullptr) set_work(work_, work_per_axis * axis_count);
        clear_time();
        return worst;
    }

private:
    void init_axes() {
        for (uint32_t i = 0; i < axis_count; ++i) axes[i].init(&bytes[i * bytes_per_axis], bytes_per_axis);
    }

    bool all_finished() const {
        for (uint32_t i = 0; i < axis_count; ++i) {
            if (!axes[i].finished()) return false;
        }
        return true;
    }

    unsigned char* work_;
};
