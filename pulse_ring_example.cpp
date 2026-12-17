// pulse_ring.hpp の使い方のサンプル（PC 上で周期をまねて動かす）
//
//  ビルドと実行（リポジトリの一番上で）:
//    g++ -std=c++11 -Wall -Wextra -I. pulse_ring_example.cpp -o pr.exe && ./pr.exe
//    cl /std:c++14 /EHsc /W4 /nologo pulse_ring_example.cpp /Fe:pr.exe && pr.exe
//  最後に "all passed"、終了コード 0 が期待値。
//
//  軸0: 列A を流し、途中で列B に即時差し替え（速度は加減速でつながる）。
//        列B は RampGen と TableGen が混ざっている
//  軸1: 列C を流し、途中で非常停止 → 減速停止 → 解除して復帰 → 列D
//  （非常停止は全軸に効く。軸0 はそのとき止まっているので、すぐ STOPPED になる）
#include "pulse_ring.hpp"
#include <cstdio>
#include <cstdlib>

// ---- ATCM ----
// 実機では PulsePool<256, 32>（箱512B×256個 = 128KB）。ここでは動きが見えるよう小さくする。
PULSE_ATCM_NOINIT static PulsePool<8, 4> g_pool;

// 非常停止の入力（実機では最優先の GPIO 割り込みで true にする）
static std::atomic<bool> g_estop(false);

// ---- 派生クラス（大きさは違ってよい） ----

// 派生1: 今の速度から目標速度まで加減速し、決めた周期数だけ進む。どこから引き継いでもつながる。
class RampGen : public PulseGen {
public:
    struct Params {
        int32_t  target_vel;   // 目指す速度
        int32_t  accel;        // 1周期あたりの速度変化の上限
        uint32_t cycles;       // この区間の長さ（周期数）
    };
    explicit RampGen(const Params& p) noexcept : p_(p), left_(p.cycles) {}

    void begin(const AxisState&) noexcept override {}
    bool step(AxisState& s) noexcept override {
        if (left_ == 0) return false;
        --left_;
        s.vel = approach(s.vel, p_.target_vel, p_.accel);
        s.pos += s.vel;
        return true;
    }

private:
    Params   p_;
    uint32_t left_;
};

// 派生2: 速度の表を1周期に1つずつそのまま出す。表を持つので RampGen より大きい。
// （試しに vel[32] を vel[200] にすると、箱の 512B に入らずビルドエラーになる）
class TableGen : public PulseGen {
public:
    struct Params {
        int32_t  vel[32];
        uint32_t count;
    };
    explicit TableGen(const Params& p) noexcept : p_(p), i_(0) {}

    void begin(const AxisState&) noexcept override {}
    bool step(AxisState& s) noexcept override {
        if (i_ >= p_.count) return false;
        s.vel = p_.vel[i_++];
        s.pos += s.vel;
        return true;
    }

private:
    Params   p_;
    uint32_t i_;
};

// ---- SYSTEM_RAM（ふつうのグローバル）に置く列 ----
//                           目標速度 加速度 周期数
static const RampGen::Params  kRampTo5a = {  5, 1, 10 };
static const RampGen::Params  kRampTo5b = {  5, 1, 8 };
static const RampGen::Params  kRampTo2a = {  2, 1, 6 };
static const TableGen::Params kBackOff  = { { -2, -1, -1, -1, 0, 0 }, 6 };   // 速度の表
static const RampGen::Params  kRampTo0  = {  0, 1, 6 };
static const RampGen::Params  kRampToM3 = { -3, 1, 10 };
static const RampGen::Params  kRampTo4  = {  4, 1, 60 };
static const RampGen::Params  kRampTo2  = {  2, 1, 5 };
static const RampGen::Params  kRampTo0s = {  0, 1, 4 };

static const PulseStep kA[] = { step_of<RampGen>(kRampTo5a), step_of<RampGen>(kRampTo5b),
                                step_of<RampGen>(kRampTo2a), step_of<RampGen>(kRampTo0) };
static const PulseStep kB[] = { step_of<RampGen>(kRampToM3), step_of<TableGen>(kBackOff),
                                step_of<RampGen>(kRampTo0) };
static const PulseStep kC[] = { step_of<RampGen>(kRampTo4),  step_of<RampGen>(kRampTo0) };
static const PulseStep kD[] = { step_of<RampGen>(kRampTo2),  step_of<RampGen>(kRampTo0s) };
static const PulseSequence kSeqA = { kA, 4 };
static const PulseSequence kSeqB = { kB, 3 };
static const PulseSequence kSeqC = { kC, 2 };
static const PulseSequence kSeqD = { kD, 2 };

// ---- パルス ISR（周期ごと） ----
static void pulse_isr() {
    const bool estop = g_estop.load(std::memory_order_acquire);

    // 前半：時間が大事な処理。全軸を1周期進める
    for (uint32_t i = 0; i < g_pool.axis_count; ++i) g_pool.axes[i].isr_step(estop);

    // ここで各軸の出力（パルス数・方向）をタイマなどのハードウェアに設定する

    // 後半：空いた箱の補充（1軸1個まで。ISR の時間の上限が読める）
    for (uint32_t i = 0; i < g_pool.axis_count; ++i) g_pool.axes[i].refill(1);
}

static int g_fail = 0;
static void check(bool ok, const char* what) {
    if (!ok) { ++g_fail; std::printf("FAIL: %s\n", what); }
}

static const char* mode_name(PulseAxis::Mode m) {
    return m == PulseAxis::kRun ? "run" : (m == PulseAxis::kStopping ? "stopping" : "STOPPED");
}

int main() {
    // ---- 起動時：軸数で箱を区切る ----
    const uint32_t depth = g_pool.init(2, 16, 2);   // 2軸、深さ上限16、非常停止の減速 2/周期
    std::printf("box=%uB  RampGen=%uB  TableGen=%uB\n", (unsigned)kPulseBoxSize,
                (unsigned)sizeof(RampGen), (unsigned)sizeof(TableGen));
    std::printf("axes=%u depth=%u\n\n", (unsigned)g_pool.axis_count, (unsigned)depth);
    check(depth == 4, "8 boxes / 2 axes = depth 4");

    PulseAxis& ax0 = g_pool.axes[0];
    PulseAxis& ax1 = g_pool.axes[1];

    check(ax0.post(&kSeqA, false), "post A");
    check(ax1.post(&kSeqC, false), "post C");

    std::printf("cyc | ax0  pos vel box mode     | ax1  pos vel box mode\n");
    int32_t prev_vel0 = 0, prev_vel1 = 0;
    bool    d_posted  = false;
    for (int cyc = 0; cyc < 90; ++cyc) {
        // ---- メインループ側の出来事 ----
        if (cyc == 15) check(ax0.post(&kSeqB, true), "post B immediately");   // 指示変更
        if (cyc == 45) g_estop.store(true, std::memory_order_release);          // 非常停止
        if (cyc == 55) g_estop.store(false, std::memory_order_release);         // 解除
        if (cyc >= 55 && !d_posted && ax1.mode() == PulseAxis::kStopped) {
            check(ax0.reset_after_stop(), "reset ax0");
            check(ax1.reset_after_stop(), "reset ax1");
            d_posted = ax1.post(&kSeqD, false);
            check(d_posted, "post D");
        }

        pulse_isr();   // 実機では周期割り込み

        const AxisState s0 = ax0.state();
        const AxisState s1 = ax1.state();
        std::printf("%3d | %8d %3d %3u %-8s | %8d %3d %3u %s\n", cyc,
                    (int)s0.pos, (int)s0.vel, (unsigned)ax0.used_boxes(), mode_name(ax0.mode()),
                    (int)s1.pos, (int)s1.vel, (unsigned)ax1.used_boxes(), mode_name(ax1.mode()));

        // 速度の変化は、通常は加速度1、停止中は減速2を超えない（差し替えでも跳ばない）
        check(std::abs(s0.vel - prev_vel0) <= 1, "ax0 velocity changes smoothly");
        check(std::abs(s1.vel - prev_vel1) <= 2, "ax1 velocity changes smoothly");
        check(ax0.used_boxes() <= depth && ax1.used_boxes() <= depth, "ring never overflows");
        if (cyc >= 17 && cyc <= 24) check(s0.vel < prev_vel0 || s0.vel == -3, "ax0 heads for B (-3) after the switch");
        if (cyc == 44) check(ax0.state().vel == 0 && ax1.state().vel == 4, "before e-stop: ax0 idle, ax1 moving");
        if (cyc > 45 && cyc < 55) check(ax0.mode() == PulseAxis::kStopped && ax1.mode() != PulseAxis::kRun, "no axis runs during e-stop");
        prev_vel0 = s0.vel;
        prev_vel1 = s1.vel;
    }

    check(ax0.state().vel == 0 && ax0.mode() == PulseAxis::kRun && !ax0.underrun(), "ax0 ends idle");
    check(ax1.state().vel == 0 && ax1.mode() == PulseAxis::kRun && !ax1.underrun(), "ax1 ends idle after D");
    check(ax0.used_boxes() == 0 && ax1.used_boxes() == 0, "rings are empty at the end");

    if (g_fail == 0) { std::printf("\nall passed\n"); return 0; }
    std::printf("\n%d check(s) failed\n", g_fail);
    return 1;
}
