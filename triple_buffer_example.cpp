// SwapBuffer<T, 3>（トリプルバッファ）のサンプル兼テスト（PC で動く。割り込みは関数呼び出しで真似る）。
//
//   main と緊急の割り込みが、それぞれ Writer で自分のコンテナに列を組み立て、commit() で active にする。
//   パルス ISR は active() の列だけを読み、アリーナに1つずつ作って動かす。
//
//   g++ -std=c++11 -Wall -Wextra -pedantic-errors triple_buffer_example.cpp -o tbe && ./tbe
//   最後に "all passed" が出れば成功。
#include "pulse_ring_virtual.hpp"
#include "swap_buffer.hpp"

#include <cstdio>

typedef container<PulseStep, 8> Steps;   // 列（最大8個）
typedef SwapBuffer<Steps, 3>    StepsBuffer;   // 0番 = active、1番 = main、2番 = 緊急
enum { MAIN = 1, ALARM = 2 };

// ---- ジェネレータ ----
// 目標速度まで加減速する
class RampGen : public PulseGen {
public:
    RampGen(int32_t target, int32_t accel, uint32_t cycles) : target_(target), accel_(accel), left_(cycles) {}
    void begin(const AxisState&, PulseWork&) override {}
    bool step(AxisState& s) override {
        if (left_ == 0) return false;
        --left_;
        s.vel = approach(s.vel, target_, accel_);
        s.pos += s.vel;
        return true;
    }
private:
    int32_t  target_;
    int32_t  accel_;
    uint32_t left_;
};
typedef StepArgsOf<RampGen, int32_t, int32_t, uint32_t> RampStep;

// ---- 1軸 ----
class Axis {
public:
    Axis() : raw_(), a_(raw_[0]), b_(raw_[1]), c_(raw_[2]), buf_(&a_, &b_, &c_),
             work_(), cur_(nullptr), next_(0), started_(false),
             switched_(false), alarm_(false), alarm_count_(0) {
        state_.pos = 0;
        state_.vel = 0;
    }

    // -- main 側 --
    // main が列を組み立てて渡す。現在の位置や速度を読む前に作ること
    // （作ったときから緊急の回数を見張り、途中で緊急があれば commit() を断る）。
    class MainWriter {
    public:
        explicit MainWriter(Axis& ax) : ax_(ax), alarm_count_(ax.alarm_count_), w_(ax.buf_, MAIN) { w_->clear(); }
        StepsBuffer::Writer& operator->() { return w_; }

        // 組み立てた列を動かす。作ってから緊急があれば false（列は自動で捨てられる。やり直さないこと）
        bool commit() {
            const uint32_t irq = pulse_irq_save();   // 調べてから commit するまでの間に緊急を入れない
            const bool ok = !ax_.alarm_ && alarm_count_ == ax_.alarm_count_;
            if (ok) {
                w_.commit();
                ax_.switched_ = true;
            }
            pulse_irq_restore(irq);
            return ok;
        }
    private:
        Axis&               ax_;
        uint32_t            alarm_count_;
        StepsBuffer::Writer w_;
    };
    // 緊急を解除する。緊急の列が終わるまでは false。解除しただけでは何も動かない
    bool reset_alarm() {
        const uint32_t irq = pulse_irq_save();
        const bool ok = finished();
        if (ok) alarm_ = false;
        pulse_irq_restore(irq);
        return ok;
    }

    // -- 緊急の割り込み側（パルス ISR と同じ優先度） --
    class AlarmWriter {
    public:
        explicit AlarmWriter(Axis& ax) : ax_(ax), w_(ax.buf_, ALARM) { w_->clear(); }
        StepsBuffer::Writer& operator->() { return w_; }
        void commit() {
            ax_.alarm_ = true;
            ax_.alarm_count_ = ax_.alarm_count_ + 1;
            w_.commit();
            ax_.switched_ = true;
        }
    private:
        Axis&               ax_;
        StepsBuffer::Writer w_;
    };

    // -- パルス ISR --
    void isr_step() {
        if (switched_) {          // 新しい列。今のジェネレータは途中でも捨てる
            switched_ = false;
            next_ = 0;
            cur_  = nullptr;
        }
        const Steps& steps = *buf_.active();   // 読むのは active() だけ

        for (int made = 0;;) {
            if (cur_ == nullptr) {
                if (made == 1 || next_ > steps.last_index()) break;   // 作るのは1周期に1つまで
                cur_ = steps[static_cast<std::size_t>(next_)].make(arena_, sizeof(arena_));
                assert(cur_ != nullptr);                              // アリーナに入らない
                ++next_;
                ++made;
                started_ = false;
            }
            if (!started_) {
                work_.reset();
                cur_->begin(state_, work_);
                started_ = true;
            }
            if (cur_->step(state_)) return;
            cur_ = nullptr;
        }
        state_.vel = 0;
    }

    const AxisState& state() const { return state_; }
    bool finished() const { return !switched_ && cur_ == nullptr && next_ > buf_.active()->last_index(); }

private:
    alignas(8) unsigned char raw_[3][256];
    Steps       a_, b_, c_;
    StepsBuffer buf_;

    alignas(8) unsigned char arena_[64];   // 実機では TCM に置く
    PulseWork   work_;
    PulseGen*   cur_;
    int         next_;
    bool        started_;
    AxisState   state_;

    volatile bool     switched_;
    volatile bool     alarm_;
    volatile uint32_t alarm_count_;
};

// ---- テスト ----
static int g_fail = 0;
static void check(bool ok, const char* what) {
    if (!ok) { ++g_fail; std::printf("FAIL: %s\n", what); }
}

// 緊急の割り込み：0 まで減速し、-2 で退避して止まる。普通のジェネレータだけで組む
static void alarm_isr(Axis& ax) {
    Axis::AlarmWriter w(ax);
    w->emplace_back<RampStep>(0, 1, 5u);
    w->emplace_back<RampStep>(-2, 1, 4u);
    w->emplace_back<RampStep>(0, 1, 2u);
    w.commit();
}

// main：速度5で8区間走る列を組み立てる。irq_at 個目を作る前に緊急の割り込みを入れる（-1 なら入れない）
static bool main_command(Axis& ax, int irq_at) {
    Axis::MainWriter w(ax);
    for (int i = 0; i <= 8; ++i) {
        if (i == irq_at) { alarm_isr(ax); ax.isr_step(); }
        if (i < 8) w->emplace_back<RampStep>(5, 1, 10u);
    }
    return w.commit();
}

// 退避が最後まで正しく動くか。already は、もう動かした周期数
static void check_retreat(Axis& ax, int already) {
    static const int kFrom5[] = {4, 3, 2, 1, 0, -1, -2, -2, -2, -1, 0, 0, 0};
    for (int i = already; i < 13; ++i) {
        ax.isr_step();
        check(ax.state().vel == kFrom5[i], "retreat runs exactly as built");
    }
    check(ax.finished(), "retreat finished");
}

int main() {
    // 組み立ての途中のどこで緊急が入っても、退避は壊れず、main の古い列は断られる
    for (int at = 0; at <= 8; ++at) {
        Axis ax;
        check(main_command(ax, -1), "first command accepted");
        for (int i = 0; i < 20; ++i) ax.isr_step();
        check(ax.state().vel == 5, "running at 5");

        check(!main_command(ax, at), "a plan interrupted by an alarm is refused");
        check(!ax.reset_alarm(), "no reset while retreating");
        check_retreat(ax, 1);

        int32_t pos = ax.state().pos;
        check(!main_command(ax, -1), "refused until the alarm is reset");
        check(ax.reset_alarm(), "reset after the retreat");
        for (int i = 0; i < 20; ++i) ax.isr_step();
        check(ax.state().pos == pos, "reset alone moves nothing");

        {   // 計画中に緊急が入り、退避も解除も終わった後で渡しても、古い計画なので断られる
            Axis::MainWriter w(ax);
            w->emplace_back<RampStep>(5, 1, 10u);
            alarm_isr(ax);
            for (int i = 0; i < 20; ++i) ax.isr_step();
            check(ax.reset_alarm(), "second alarm reset");
            pos = ax.state().pos;
            check(!w.commit(), "a plan from before the alarm is refused even after the reset");
        }
        {   // commit() せずにやめたら、何も動かない
            Axis::MainWriter w(ax);
            w->emplace_back<RampStep>(5, 1, 10u);
        }
        for (int i = 0; i < 20; ++i) ax.isr_step();
        check(ax.state().pos == pos, "still not moving");

        check(main_command(ax, -1), "a new command is accepted");
        for (int i = 0; i < 5; ++i) ax.isr_step();
        check(ax.state().vel == 5, "running again");
    }

    // 渡した直後、パルス ISR が動く前に緊急が入ったら、通常の列は1周期も動かない
    {
        Axis ax;
        check(main_command(ax, -1), "command accepted");
        alarm_isr(ax);
        ax.isr_step();
        check(ax.state().vel == 0, "the alarm replaces a command that has not started");
    }

    // 退避の途中で、もう一度緊急が入っても壊れない
    {
        Axis ax;
        main_command(ax, -1);
        for (int i = 0; i < 20; ++i) ax.isr_step();
        alarm_isr(ax);
        ax.isr_step();                       // 4
        alarm_isr(ax);
        ax.isr_step();                       // 3
        check(ax.state().vel == 3, "a second alarm restarts the retreat");
        for (int i = 0; i < 20; ++i) ax.isr_step();
        check(ax.finished() && ax.state().vel == 0, "the second retreat finished");
    }

    if (g_fail == 0) std::printf("all passed\n");
    else             std::printf("%d check(s) failed\n", g_fail);
    return g_fail != 0;
}
