// pulse_ring.hpp の使い方のサンプル（PC 上で周期をまねて動かす）
//
//  ビルドと実行（リポジトリの一番上で）:
//    g++ -std=c++11 -Wall -Wextra -I. pulse_ring_example.cpp -o pr.exe && ./pr.exe
//    cl /utf-8 /std:c++14 /EHsc /W4 /nologo pulse_ring_example.cpp /Fe:pr.exe && pr.exe
//  最後に "all passed"、終了コード 0 が期待値。
//
//  軸0: 列A を流し、途中で列B に即時差し替え。
//        cyc 15 で状態を読んで計画 → その間に ISR が入ったので cyc 16 の post_immediate は失敗
//        → 読み直してもう一度 → 次の ISR（cyc 16）の頭で、読んだ状態のまま列B に切り替わる。
//        列B は RampGen と TableGen が混ざっていて、リングの中で大きさが違う
//  軸1: 列C を流し、途中で非常停止 → 減速停止 → 解除して復帰 → 列D
//  （非常停止は全軸に効く。軸0 はそのとき止まっているので、すぐ STOPPED になる）
#include "pulse_ring.hpp"
#include <cstdio>
#include <cstdlib>

// ---- ATCM ----
// 実機では PulsePool<128 * 1024, 32> など。ここでは動きが見えるよう小さくする（1軸200バイト）。
PULSE_ATCM_NOINIT static PulsePool<400, 4> g_pool;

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
// （試しに vel[32] を vel[200] にすると、1軸のリングに入らないので post() が false を返す。
//   デバッグビルドでは assert で止まる）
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
    // ---- 起動時：バイト列を軸数で分ける ----
    const uint32_t per = g_pool.init(2, 2);   // 2軸、非常停止の減速 2/周期
    std::printf("bytes/axis=%u  RampGen=%uB  TableGen=%uB\n\n", (unsigned)per,
                (unsigned)sizeof(RampGen), (unsigned)sizeof(TableGen));
    check(per == 200, "400 bytes / 2 axes = 200");

    PulseAxis& ax0 = g_pool.axes[0];
    PulseAxis& ax1 = g_pool.axes[1];

    check(ax0.post(&kSeqA), "post A");
    check(ax1.post(&kSeqC), "post C");

    std::printf("cyc | ax0  pos vel  n bytes mode     | ax1  pos vel  n bytes mode\n");
    int32_t   prev_vel0 = 0, prev_vel1 = 0;
    bool      d_posted  = false;
    AxisState planned   = { 0, 0 };
    uint32_t  tick      = 0;
    for (int cyc = 0; cyc < 90; ++cyc) {
        // ---- メインループ側の出来事 ----
        if (cyc == 15) {
            tick = ax0.snapshot(planned);   // 状態を読んで、ここから列B を計画しはじめる
        }
        if (cyc == 16) {
            // 計画している間に ISR（cyc 15）が入ったので、前提が古い → 失敗する
            check(!ax0.post_immediate(&kSeqB, tick), "post_immediate fails: ISR ran after the snapshot");
            // 今の状態から計算し直して、もう一度
            tick = ax0.snapshot(planned);
            check(ax0.post_immediate(&kSeqB, tick), "post_immediate succeeds after re-planning");
        }
        if (cyc == 45) g_estop.store(true, std::memory_order_release);          // 非常停止
        if (cyc == 55) g_estop.store(false, std::memory_order_release);         // 解除
        if (cyc >= 55 && !d_posted && ax1.mode() == PulseAxis::kStopped) {
            check(ax0.reset_after_stop(), "reset ax0");
            check(ax1.reset_after_stop(), "reset ax1");
            d_posted = ax1.post(&kSeqD);
            check(d_posted, "post D");
        }

        pulse_isr();   // 実機では周期割り込み

        const AxisState s0 = ax0.state();
        const AxisState s1 = ax1.state();
        std::printf("%3d | %8d %3d %2u %5u %-8s | %8d %3d %2u %5u %s\n", cyc,
                    (int)s0.pos, (int)s0.vel, (unsigned)ax0.count(), (unsigned)ax0.used_bytes(), mode_name(ax0.mode()),
                    (int)s1.pos, (int)s1.vel, (unsigned)ax1.count(), (unsigned)ax1.used_bytes(), mode_name(ax1.mode()));

        // post_immediate の直後の ISR で、計画に使った状態から列B の最初（-3 へ加減速）が動いた
        if (cyc == 16) check(s0.vel == approach(planned.vel, -3, 1) && s0.pos == planned.pos + s0.vel,
                             "the very next ISR runs B from the planned state");
        // 速度の変化は、通常は加速度1、停止中は減速2を超えない（差し替えでも跳ばない）
        check(std::abs(s0.vel - prev_vel0) <= 1, "ax0 velocity changes smoothly");
        check(std::abs(s1.vel - prev_vel1) <= 2, "ax1 velocity changes smoothly");
        check(ax0.used_bytes() <= per && ax1.used_bytes() <= per, "ring never overflows");
        if (cyc >= 17 && cyc <= 24) check(s0.vel < prev_vel0 || s0.vel == -3, "ax0 heads for B (-3) after the switch");
        if (cyc == 44) check(ax0.state().vel == 0 && ax1.state().vel == 4, "before e-stop: ax0 idle, ax1 moving");
        if (cyc > 45 && cyc < 55) check(ax0.mode() == PulseAxis::kStopped && ax1.mode() != PulseAxis::kRun, "no axis runs during e-stop");
        prev_vel0 = s0.vel;
        prev_vel1 = s1.vel;
    }

    check(ax0.state().vel == 0 && ax0.mode() == PulseAxis::kRun && !ax0.underrun(), "ax0 ends idle");
    check(ax1.state().vel == 0 && ax1.mode() == PulseAxis::kRun && !ax1.underrun(), "ax1 ends idle after D");
    check(ax0.count() == 0 && ax1.count() == 0, "rings are empty at the end");
    check(!ax0.oversize() && !ax1.oversize(), "nothing was too big");

    if (g_fail == 0) { std::printf("\nall passed\n"); return 0; }
    std::printf("\n%d check(s) failed\n", g_fail);
    return 1;
}
