#pragma once

// パルス掃き出しオブジェクトのプールとリング（簡単なサンプル）
//
// ・ATCM に箱（PulseBox）の配列を1本置き、起動時に軸数で区切る。
// ・区切った各区画を、その軸がリングとして使う。
//     head : ISR が実行中の箱。終わったら進める（ISR だけが書く）
//     tail : 次に作る箱。作ったら進める（補充側だけが書く）
// ・掃き出しオブジェクトは PulseGen の派生クラス。大きさはまちまちでよいが、
//   箱（PULSE_BOX_SIZE）に入らないものはビルドエラーになる。
// ・列（PulseStep の配列）は SYSTEM_RAM に置く。補充側がそこから
//   1個ずつ箱の中に placement new する。
// ・動作の変更は post()。immediate=false なら今の列の後ろにつなぐ、
//   true なら先読み済みの箱を捨てて、次の周期で新しい列に飛び移る。
// ・非常停止とアンダーランは、リングを使わず、軸ごとの減速停止で止める。
//
// 呼ぶ側の約束:
//   isr_step()          : パルス ISR から（周期ごとに1回）
//   refill()            : 1か所からだけ（ISR の後半、または ISR より低い優先度の割り込み）
//   post(), reset_after_stop(), taken(), mode(), underrun() : メインループから

#include <atomic>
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
// 派生クラスごとに大きさは違ってよい。派生クラスには次の2つを用意する:
//   struct Params { ... };                 列に置くパラメータ
//   explicit Xxx(const Params&) noexcept;  Params から組み立てるコンストラクタ
class PulseGen {
public:
    // ISR がこの箱を使い始めるときに1回呼ぶ。今の位置・速度から計画を立てる場所。
    virtual void begin(const AxisState& s) noexcept = 0;

    // 1周期分進める。この箱がもう終わっていたら何もせず false。
    virtual bool step(AxisState& s) noexcept = 0;

protected:
    // 仮想デストラクタにはしない。箱は上書きして使い回すので、デストラクタは呼ばれない。
    ~PulseGen() = default;
};

// ---- 箱 ----
// 大きさは固定。一番大きい派生クラスが入るようにする。
// 入らない派生クラスを列に入れると、emplace() の static_assert でビルドエラーになる。
#ifndef PULSE_BOX_SIZE
#define PULSE_BOX_SIZE 512
#endif
static constexpr std::size_t kPulseBoxSize  = PULSE_BOX_SIZE;
static constexpr std::size_t kPulseBoxAlign = 8;

struct PulseBox {
    alignas(kPulseBoxAlign) unsigned char raw[kPulseBoxSize];
    PulseGen* gen;   // raw に作ったオブジェクト（基底クラスとして見たもの）
};

// 箱の中に派生クラス T を作る。
template <class T>
void emplace(PulseBox& b, const typename T::Params& p) noexcept {
    static_assert(std::is_base_of<PulseGen, T>::value,           "T must derive from PulseGen");
    static_assert(sizeof(T)  <= kPulseBoxSize,                   "T does not fit in a box: make it smaller or raise PULSE_BOX_SIZE");
    static_assert(alignof(T) <= kPulseBoxAlign,                  "T needs a larger alignment than a box has");
    static_assert(std::is_trivially_destructible<T>::value,      "T must be trivially destructible: boxes are overwritten without destroying");
    b.gen = new (b.raw) T(p);
}

// ---- 列（SYSTEM_RAM に置く） ----
// 列の1個分：どの派生クラスを、どのパラメータで作るか。
struct PulseStep {
    void (*build)(PulseBox&, const void* params);
    const void* params;
};

template <class T>
void build_as(PulseBox& b, const void* p) noexcept {
    emplace<T>(b, *static_cast<const typename T::Params*>(p));
}

// 列の1個分を作る。例: step_of<RampGen>(params)
// params は、その列が使われ終わるまで残しておくこと（static やグローバルに置く）。
template <class T>
PulseStep step_of(const typename T::Params& p) noexcept {
    PulseStep s = { &build_as<T>, &p };
    return s;
}

// 列。count は1以上。
struct PulseSequence {
    const PulseStep* steps;
    uint32_t         count;
};

class PulseAxis {
public:
    enum Mode : uint8_t { kRun, kStopping, kStopped };

    // 起動時（ISR を動かす前）に1回。全メンバをここで設定する（NOLOAD に置くため）。
    void init(PulseBox* boxes, uint32_t depth, int32_t stop_decel) noexcept {
        boxes_      = boxes;
        depth_      = depth;
        stop_decel_ = stop_decel;
        reset_rings();
        state_.pos = 0;
        state_.vel = 0;
        mode_.store(kRun, std::memory_order_release);
    }

    // ================= ISR =================
    void isr_step(bool estop) noexcept {
        uint8_t m = mode_.load(std::memory_order_relaxed);
        if (m == kStopped) return;
        if (m == kRun && estop) m = begin_stop();
        if (m == kRun)          m = run_boxes();
        if (m == kStopping)     run_stop();
    }

    // ================= 補充側（1か所からだけ呼ぶ） =================
    // 空いている箱に次のオブジェクトを作る。最大 max_count 個。作った個数を返す。
    uint32_t refill(uint32_t max_count) noexcept {
        if (mode_.load(std::memory_order_acquire) != kRun) return 0;

        // メインループから新しい列が届いていれば受け取る
        const PulseSequence* p = pending_.load(std::memory_order_acquire);
        if (p != nullptr) {
            if (pending_immediate_) {
                if (!take_immediately(p)) return 0;      // 前の差し替えがまだ。次の呼び出しで
            } else if (seq_ == nullptr || next_ >= seq_->count) {
                seq_  = p;                               // 今の列を作り終えたので、続けてつなぐ
                next_ = 0;
                pending_.store(nullptr, std::memory_order_release);
            }
        }

        uint32_t made = 0;
        while (made < max_count && seq_ != nullptr && next_ < seq_->count) {
            const uint32_t t = tail_.load(std::memory_order_relaxed);
            // 1つは差し替え用に空けておく（depth-1 個まで）
            if (used(head_.load(std::memory_order_acquire), t) >= depth_ - 1) break;
            const PulseStep& st = seq_->steps[next_++];
            st.build(box(t), st.params);
            tail_.store(next(t), std::memory_order_release);   // ここで ISR に渡る
            ++made;
        }
        return made;
    }

    // ================= メインループ =================
    // 新しい列を渡す。前に渡した列がまだ受け取られていなければ false（あとで再試行）。
    // 渡した列は、次の列が taken() になるまで書き換えないこと。
    bool post(const PulseSequence* seq, bool immediate) noexcept {
        if (seq == nullptr || seq->count == 0) return false;
        if (pending_.load(std::memory_order_acquire) != nullptr) return false;
        pending_immediate_ = immediate;                         // pending_ の release で一緒に渡る
        pending_.store(seq, std::memory_order_release);
        return true;
    }

    // post() した列を補充側が受け取ったか。true なら、その前の列はもう読まれない。
    bool taken() const noexcept {
        return pending_.load(std::memory_order_acquire) == nullptr;
    }

    // 停止（kStopped）した後、リングを空にして通常に戻す。非常停止が解除されてから呼ぶ。
    // 補充側はメインループより優先度が高いので、ここが補充の途中に割り込むことはない。
    bool reset_after_stop() noexcept {
        if (mode_.load(std::memory_order_acquire) != kStopped) return false;
        reset_rings();
        mode_.store(kRun, std::memory_order_release);
        return true;
    }

    Mode             mode()     const noexcept { return static_cast<Mode>(mode_.load(std::memory_order_acquire)); }
    bool             underrun() const noexcept { return underrun_.load(std::memory_order_acquire); }
    const AxisState& state()    const noexcept { return state_; }   // 表示用（ISR と同時に読むと途中の値もありうる）
    uint32_t         used_boxes() const noexcept {
        return used(head_.load(std::memory_order_acquire), tail_.load(std::memory_order_acquire));
    }

private:
    // head/tail は 0..2*depth-1 を回る数。箱の番号は depth で割った余り。
    // 2*depth で回すので「空（head==tail）」と「満杯（used==depth）」を区別できる。
    uint32_t next(uint32_t c) const noexcept { return (c + 1 == 2 * depth_) ? 0 : c + 1; }
    uint32_t used(uint32_t h, uint32_t t) const noexcept { return (t + 2 * depth_ - h) % (2 * depth_); }
    PulseBox& box(uint32_t c) const noexcept { return boxes_[c < depth_ ? c : c - depth_]; }

    void reset_rings() noexcept {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
        switch_at_ = 0;
        switch_req_.store(false, std::memory_order_relaxed);
        pending_immediate_ = false;
        pending_.store(nullptr, std::memory_order_relaxed);
        seq_      = nullptr;
        next_     = 0;
        started_  = false;
        underrun_.store(false, std::memory_order_relaxed);
    }

    // ---- 補充側：今の列を打ち切って p に飛び移る準備 ----
    bool take_immediately(const PulseSequence* p) noexcept {
        if (switch_req_.load(std::memory_order_acquire)) return false;
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        if (used(head_.load(std::memory_order_acquire), t) >= depth_) return false;   // 通常は起きない
        p->steps[0].build(box(t), p->steps[0].params);   // 空いている箱に新しい列の最初の1個
        seq_       = p;
        next_      = 1;
        switch_at_ = t;
        tail_.store(next(t), std::memory_order_release);
        switch_req_.store(true, std::memory_order_release);   // 次の周期の頭で ISR が飛び移る
        pending_.store(nullptr, std::memory_order_release);
        return true;
    }

    // ---- ISR：リングの箱を実行する ----
    uint8_t run_boxes() noexcept {
        if (switch_req_.load(std::memory_order_acquire)) {
            const uint32_t h  = head_.load(std::memory_order_relaxed);
            const uint32_t to = switch_at_;
            // to が head より先にあるときだけ飛ぶ（もう自然にそこまで来ていたら何もしない）
            const uint32_t d  = used(h, to);
            if (d != 0 && d <= used(h, tail_.load(std::memory_order_acquire))) {
                head_.store(to, std::memory_order_release);   // 古い先読みの箱は追い越されて空きになる
                started_ = false;
            }
            switch_req_.store(false, std::memory_order_release);
        }

        for (uint32_t h = head_.load(std::memory_order_relaxed);
             h != tail_.load(std::memory_order_acquire);
             h = head_.load(std::memory_order_relaxed)) {
            PulseGen* g = box(h).gen;
            if (!started_) { g->begin(state_); started_ = true; }
            if (g->step(state_)) return kRun;
            head_.store(next(h), std::memory_order_release);   // 使い終わった箱を補充側に返す
            started_ = false;
        }

        // 箱がない。止まっていれば待機、動いていれば補充が間に合わなかった
        if (state_.vel != 0) {
            underrun_.store(true, std::memory_order_release);
            return begin_stop();
        }
        return kRun;
    }

    // ---- ISR：減速停止（非常停止・アンダーラン） ----
    uint8_t begin_stop() noexcept {
        mode_.store(kStopping, std::memory_order_release);
        return kStopping;
    }
    void run_stop() noexcept {
        state_.vel = approach(state_.vel, 0, stop_decel_);
        state_.pos += state_.vel;
        if (state_.vel == 0) mode_.store(kStopped, std::memory_order_release);
    }

    // ISR が使う（ATCM）
    PulseBox*             boxes_;
    uint32_t              depth_;
    int32_t               stop_decel_;
    AxisState             state_;
    bool                  started_;
    std::atomic<uint8_t>  mode_;
    std::atomic<uint32_t> head_;        // ISR だけが書く
    std::atomic<uint32_t> tail_;        // 補充側だけが書く
    uint32_t              switch_at_;   // switch_req_ の release で ISR に渡る
    std::atomic<bool>     switch_req_;
    std::atomic<bool>     underrun_;

    // 補充側とメインループが使う
    const PulseSequence*              seq_;
    uint32_t                          next_;
    bool                              pending_immediate_;
    std::atomic<const PulseSequence*> pending_;
};

// 箱の配列と軸。丸ごと ATCM の .atcm_noinit に置く。
template <uint32_t kBoxes, uint32_t kMaxAxes>
struct PulsePool {
    PulseBox  boxes[kBoxes];
    PulseAxis axes[kMaxAxes];
    uint32_t  axis_count;
    uint32_t  depth;

    // 起動時に1回。箱を axis_count 軸で等分し、各軸に連続した区画を渡す。
    // 1軸あたりの深さを返す（2未満になるなら 0 で失敗）。
    uint32_t init(uint32_t n, uint32_t max_depth, int32_t stop_decel) noexcept {
        if (n == 0 || n > kMaxAxes) return 0;
        uint32_t d = kBoxes / n;
        if (d > max_depth) d = max_depth;
        if (d < 2) return 0;
        for (uint32_t i = 0; i < n; ++i) axes[i].init(&boxes[i * d], d, stop_decel);
        axis_count = n;
        depth      = d;
        return d;
    }
};
