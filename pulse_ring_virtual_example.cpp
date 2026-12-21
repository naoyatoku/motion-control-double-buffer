// pulse_ring_virtual.hpp の使い方のサンプル（PC 上で周期をまねて動かす）
//
//  ビルドと実行（リポジトリの一番上で）:
//    g++ -std=c++11 -Wall -Wextra -I. pulse_ring_virtual_example.cpp -o pr.exe && ./pr.exe
//    cl /utf-8 /std:c++14 /EHsc /W4 /nologo pulse_ring_virtual_example.cpp /Fe:pr.exe && pr.exe
//  最後に "all passed"、終了コード 0 が期待値。
//
//  軸0: 列A を流し、途中で列B に即時差し替え。
//        cyc 15 で状態を読んで計画 → その間に ISR が入ったので cyc 16 の post_immediate は失敗
//        → 読み直してもう一度 → 次の ISR（cyc 16）の頭で、読んだ状態のまま列B に切り替わる。
//        列B は RampGen と TableGen が混ざっていて、大きさが違う（どちらも同じ箱に作る）
//  軸1: 列C を流し、途中で非常停止 → 非常停止用の列（減速して止まる）を全軸に post_immediate
//        → 止まった後、列D を流す。止めるための特別なモードはない
//        列D は作り方を混ぜている: 完成品のコピー（StepCopyOf）、SYSTEM_RAM の表を指す
//        ジェネレータ（RefTableGen）、作業領域に表を計算するジェネレータ（ProfileGen）
//  動き始めも、差し替えも、非常停止も、すべて snapshot() → post_immediate() の同じ手順
//  その後: 命令を受けてから PulsePlan に列を組み立てて切り替える（軸0）
//          1周期で終わるジェネレータを並べても途切れない（軸1。add_args で引数から作る）
#include "pulse_ring_virtual.hpp"   // 比較用：PulseStep を仮想関数にした版
#include <cstdio>
#include <cstdlib>

// ---- ATCM ----
// 実機では PulsePool<128 * 1024, 32> など。ここでは動きが見えるよう小さくする（1軸200バイト）。
PULSE_ATCM_NOINIT static PulsePool<400, 4> g_pool;

// 各軸の作業領域（どのメモリでもよい。ここではふつうのグローバル = SYSTEM_RAM）
alignas(8) static unsigned char g_work[2 * 128];

// 32軸で最悪の場合を測るためだけのプール（1軸512バイト）
PULSE_ATCM_NOINIT static PulsePool<32 * 512, 32> g_pool32;

// ISR の周期。pulse_now() の単位で書く（PC では ns。実機では CPU のクロック / 1000）
static const uint32_t kPeriod1ms = 1000000;

// ---- 派生クラス（大きさは違ってよい） ----

// 派生1: 今の速度から目標速度まで加減速し、決めた周期数だけ進む。どこから引き継いでもつながる。
class RampGen : public PulseGen {
public:
    struct Params {
        int32_t  target_vel;   // 目指す速度
        int32_t  accel;        // 1周期あたりの速度変化の上限
        uint32_t cycles;       // この区間の長さ（周期数）
    };
    explicit RampGen(const Params& p) : p_(p), left_(p.cycles) {}
    // 引数を並べて作るコンストラクタ（add_args<RampGen>(...) で使う）
    RampGen(int32_t target_vel, int32_t accel, uint32_t cycles) : left_(cycles) {
        p_.target_vel = target_vel; p_.accel = accel; p_.cycles = cycles;
    }

    void begin(const AxisState&, PulseWork&) override {}
    bool step(AxisState& s) override {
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
// （試しに vel[32] を vel[200] にすると、1軸の箱に入らないので post_immediate() が false を返す。
//   デバッグビルドでは assert で止まる）
class TableGen : public PulseGen {
public:
    struct Params {
        int32_t  vel[32];
        uint32_t count;
    };
    explicit TableGen(const Params& p) : p_(p), i_(0) {}

    void begin(const AxisState&, PulseWork&) override {}
    bool step(AxisState& s) override {
        if (i_ >= p_.count) return false;
        s.vel = p_.vel[i_++];
        s.pos += s.vel;
        return true;
    }

private:
    Params   p_;
    uint32_t i_;
};

// 派生3: 大きな速度の表を、自分の中には持たずに外（SYSTEM_RAM など）を指す。
// オブジェクトは小さいままなので、箱（TCM）を圧迫しない。表は使い終わるまで残しておくこと。
class RefTableGen : public PulseGen {
public:
    struct Params {
        const int32_t* vel;     // 表の先頭（好きなメモリに置いてよい）
        uint32_t       count;
    };
    explicit RefTableGen(const Params& p) : p_(p), i_(0) {}

    void begin(const AxisState&, PulseWork&) override {}
    bool step(AxisState& s) override {
        if (i_ >= p_.count) return false;
        s.vel = p_.vel[i_++];
        s.pos += s.vel;
        return true;
    }

private:
    Params   p_;
    uint32_t i_;
};

// 派生4: begin() で、今の速度から目標速度までの速度の表を、軸の作業領域に計算して、
// それを1周期ずつ出す。計算に使うメモリは作業領域から取るので、オブジェクトは小さいまま。
class ProfileGen : public PulseGen {
public:
    struct Params {
        int32_t  target_vel;
        int32_t  accel;
        uint32_t cycles;
    };
    explicit ProfileGen(const Params& p) : p_(p), table_(nullptr), i_(0) {}

    void begin(const AxisState& s, PulseWork& work) override {
        table_ = work.alloc_array<int32_t>(p_.cycles);   // 足りなければ nullptr（すぐ終わる）
        if (table_ == nullptr) return;
        int32_t v = s.vel;
        for (uint32_t k = 0; k < p_.cycles; ++k) table_[k] = v = approach(v, p_.target_vel, p_.accel);
    }
    bool step(AxisState& s) override {
        if (table_ == nullptr || i_ >= p_.cycles) return false;
        s.vel = table_[i_++];
        s.pos += s.vel;
        return true;
    }

private:
    Params   p_;
    int32_t* table_;   // 作業領域の中（自分の中ではないので、コピーしても大丈夫）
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
static const ProfileGen::Params kProfTo0 = { 0, 1, 4 };   // 作業領域に表を計算して減速

// 完成品：メインループ（ここでは起動時）に SYSTEM_RAM 上で作っておき、ISR はコピーするだけ
static const RampGen kPreRampTo2(kRampTo2);

// SYSTEM_RAM に置いた大きな表（ここでは短いが、何KBあっても箱は使わない）
static const int32_t kLongTable[] = { 2, 2, 2, 2, 1, 1, 1, 0 };
static const RefTableGen::Params kLong = { kLongTable, sizeof(kLongTable) / sizeof(kLongTable[0]) };
static const RampGen::Params  kEstop    = {  0, 2, 5 };   // 非常停止：2/周期で速度0まで減速

// 列の1個ずつを名前付きで作り、列はそのポインタを並べる
static const StepOf<RampGen>     kA0(kRampTo5a), kA1(kRampTo5b), kA2(kRampTo2a), kA3(kRampTo0);
static const StepOf<RampGen>     kB0(kRampToM3);
static const StepOf<TableGen>    kB1(kBackOff);
static const StepOf<RampGen>     kB2(kRampTo0);
static const StepOf<RampGen>     kC0(kRampTo4), kC1(kRampTo0);
static const StepCopyOf<RampGen> kD0(kPreRampTo2);   // 完成品のコピー
static const StepOf<RefTableGen> kD1(kLong);         // 外の表を指す
static const StepOf<ProfileGen>  kD2(kProfTo0);      // Params から作り、作業領域を使う

static const PulseStep* const kA[] = { &kA0, &kA1, &kA2, &kA3 };
static const PulseStep* const kB[] = { &kB0, &kB1, &kB2 };
static const PulseStep* const kC[] = { &kC0, &kC1 };
static const PulseStep* const kD[] = { &kD0, &kD1, &kD2 };
static const PulseSequence kSeqA = { kA, 4 };
static const PulseSequence kSeqB = { kB, 3 };
static const PulseSequence kSeqC = { kC, 2 };
static const PulseSequence kSeqD = { kD, 3 };

static const StepOf<RampGen>  kE0(kEstop);
static const PulseStep* const kE[]      = { &kE0 };
static const PulseSequence    kSeqEstop = { kE, 1 };

// 起動時の最悪ケースの測定用：標準でいちばん重いジェネレータ（ここでは TableGen）を2個
static const StepOf<TableGen> kH0(kBackOff);
static const PulseStep* const kH[]      = { &kH0, &kH0 };
static const PulseSequence    kSeqHeavy = { kH, 2 };

// ---- パルス ISR（周期ごと） ----
static void pulse_isr() {
    // 全軸を1周期進める（必要なら切り替え、終わったら次を作る）。時間も記録する
    g_pool.step_all();

    // ここで各軸の出力（パルス数・方向）をタイマのバッファレジスタに書く。
    // 次の 1ms の境目でハードウェアが反映する
}

// 起動時に、最悪の場合が周期の warn_percent % に収まるかを確かめる
template <class Pool>
static bool check_worst_case(Pool& pool, const char* name) {
    const uint32_t worst = pool.measure_worst_case(&kSeqHeavy);
    std::printf("%s: worst ISR = %u (%.2f%% of the period, warn at %u)\n", name, (unsigned)worst,
                100.0 * worst / pool.period, (unsigned)pool.warn);
    return worst <= pool.warn;
}

static int g_fail = 0;
static void check(bool ok, const char* what) {
    if (!ok) { ++g_fail; std::printf("FAIL: %s\n", what); }
}

// 列を渡す（メインループから）。成功したら true。
// post_immediate は間に ISR が入ると false なので、状態を読み直してやり直す。
// ただし、やり直しても無駄なとき（列が空、箱に入らない）や、何度やっても
// ISR に割り込まれるとき（計画に時間がかかりすぎ）は、黙って回り続けずに false を返す。
static bool switch_to(PulseAxis& ax, const PulseSequence* seq) {
    if (seq == nullptr || seq->count == 0) return false;
    for (int retry = 0; retry < 10; ++retry) {
        AxisState s;
        const uint32_t t = ax.snapshot(s);
        // 実際はここで s から列を計画する
        if (ax.post_immediate(seq, t)) return true;
        if (ax.oversize()) return false;   // 箱に入らない列。何度やっても同じ
    }
    return false;
}

// 非常停止：全軸に非常停止用の列を渡す。1軸でも渡せなかったら false。
static bool estop_all() {
    bool ok = true;
    for (uint32_t i = 0; i < g_pool.axis_count; ++i) ok = switch_to(g_pool.axes[i], &kSeqEstop) && ok;
    return ok;
}

// ---- 命令を受けてから列を組み立てて切り替える ----
// 軸ごとに PulsePlan を2つ（今動いている列と、次に組み立てる列）。SYSTEM_RAM に置く。
typedef PulsePlan<8, 512> Plan;
static Plan g_plans[2][2];

// その軸が使っていない方の PulsePlan（両方使用中なら nullptr）
static Plan* free_plan(uint32_t axis) {
    for (Plan& p : g_plans[axis]) {
        if (!g_pool.axes[axis].in_use(p.sequence())) return &p;
    }
    return nullptr;
}

// ISR が1回終わるのを待つ。実機ではティックが変わるのを待つ。PC ではここで1周期進める。
static void wait_one_isr() { pulse_isr(); }

// 命令の例：「速度 vel まで加速して hold 周期走り、止まる」。
// 計画はローカル変数で立て、PulsePlan に add() するとコピーされる。関数を抜けても大丈夫。
static uint32_t g_waits = 0;   // 待った回数（試験用）
static bool move_command(uint32_t axis, int32_t vel, uint32_t hold) {
    PulseAxis& ax = g_pool.axes[axis];
    for (int retry = 0; retry < 10; ++retry) {
        Plan* plan = free_plan(axis);
        if (plan != nullptr) {
            AxisState s;
            const uint32_t t = ax.snapshot(s);

            // ---- 今の状態 s から計画する（ここはふつうのローカル変数） ----
            const uint32_t        reach = static_cast<uint32_t>(std::abs(vel - s.vel));   // 加速度1で届く周期数
            const RampGen::Params run   = { vel, 1, reach + hold };
            const RampGen::Params stop  = { 0, 1, static_cast<uint32_t>(std::abs(vel)) };

            plan->clear();
            if (!plan->add<RampGen>(run) || !plan->add<RampGen>(stop)) return false;   // 入りきらない
            if (ax.post_immediate(plan->sequence(), t)) return true;
            // 計画している間に ISR が入った → 待ってからやり直し
        }
        // 空いている PulsePlan がない（今の列と、切り替え待ちの列） → ISR を待つ
        ++g_waits;
        wait_one_isr();
    }
    return false;
}

int main() {
    // ---- 起動時：バイト列を軸数で分ける ----
    pulse_cycle_counter_init();
    const uint32_t per = g_pool.init(2, kPeriod1ms);   // 2軸、1ms、周期の50%を超えたら注意
    std::printf("bytes/axis=%u  RampGen=%uB  TableGen=%uB  RefTableGen=%uB\n", (unsigned)per,
                (unsigned)sizeof(RampGen), (unsigned)sizeof(TableGen), (unsigned)sizeof(RefTableGen));
    check(per == 200, "400 bytes / 2 axes = 200");
    check(g_pool.set_work(g_work, sizeof(g_work)) == 128, "work area: 128 bytes per axis");

    // ---- 起動時：最悪の場合を測る（ISR を動かす前） ----
    // 実機ではここで、32軸・本番のジェネレータで測り、warn を超えたら起動を止めるなどする。
    // PC の値は参考（OS に割り込まれると大きく出ることがある）
    g_pool32.init(32, kPeriod1ms);
    check(check_worst_case(g_pool32, "32 axes"), "32 axes: worst case within 50% of 1ms");
    check(check_worst_case(g_pool,   " 2 axes"), "2 axes: worst case within 50% of 1ms");
    std::printf("\n");

    PulseAxis& ax0 = g_pool.axes[0];
    PulseAxis& ax1 = g_pool.axes[1];

    check(!switch_to(ax0, nullptr), "switch_to returns false instead of spinning");
    check(switch_to(ax0, &kSeqA), "start A");   // 動き始めも同じ手順
    check(switch_to(ax1, &kSeqC), "start C");

    std::printf("cyc | ax0  pos vel run bytes | ax1  pos vel run bytes\n");
    int32_t   prev_vel0 = 0, prev_vel1 = 0;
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
        if (cyc == 45) check(estop_all(), "e-stop");                  // 非常停止：次の ISR から全軸が減速
        if (cyc == 55) check(switch_to(ax1, &kSeqD), "start D");      // 止まった後、次の動作

        pulse_isr();   // 実機では周期割り込み

        const AxisState s0 = ax0.state();
        const AxisState s1 = ax1.state();
        std::printf("%3d | %8d %3d %2u %5u | %8d %3d %2u %5u\n", cyc,
                    (int)s0.pos, (int)s0.vel, (unsigned)ax0.running(), (unsigned)ax0.used_bytes(),
                    (int)s1.pos, (int)s1.vel, (unsigned)ax1.running(), (unsigned)ax1.used_bytes());

        // post_immediate の直後の ISR で、計画に使った状態から列B の最初（-3 へ加減速）が動いた
        if (cyc == 16) check(s0.vel == approach(planned.vel, -3, 1) && s0.pos == planned.pos + s0.vel,
                             "the very next ISR runs B from the planned state");
        // 速度の変化は、通常は加速度1、停止中は減速2を超えない（差し替えでも跳ばない）
        check(std::abs(s0.vel - prev_vel0) <= 1, "ax0 velocity changes smoothly");
        check(std::abs(s1.vel - prev_vel1) <= 2, "ax1 velocity changes smoothly");
        check(ax0.used_bytes() <= per && ax1.used_bytes() <= per, "box never overflows");
        if (cyc >= 17 && cyc <= 24) check(s0.vel < prev_vel0 || s0.vel == -3, "ax0 heads for B (-3) after the switch");
        if (cyc == 44) check(ax0.state().vel == 0 && ax1.state().vel == 4, "before e-stop: ax0 idle, ax1 moving");
        if (cyc == 45) check(s1.vel == 2, "e-stop: ax1 decelerates from the very next ISR");
        if (cyc > 45 && cyc < 55) check(s0.vel == 0 && s1.vel == 0, "both axes stay stopped after the e-stop");
        prev_vel0 = s0.vel;
        prev_vel1 = s1.vel;
    }

    check(ax0.state().vel == 0 && !ax0.underrun(), "ax0 ends idle");
    check(ax1.state().vel == 0 && !ax1.underrun(), "ax1 ends idle after D");
    check(ax0.finished() && ax1.finished(), "both axes finished their sequences");
    check(!ax0.oversize() && !ax1.oversize(), "nothing was too big");
    check(ax1.work().peak() == 16 && !ax1.work().overflow(), "ProfileGen used 16 bytes of the work area");
    std::printf("work area: ax1 peak=%u of %u bytes\n", (unsigned)ax1.work().peak(), (unsigned)ax1.work().capacity());

    // ---- 命令を受けてから組み立てる列 ----
    std::printf("\ncommands built at run time (ax0):\n");
    int32_t prev = ax0.state().vel;
    for (int cyc = 0; cyc < 40; ++cyc) {
        if (cyc == 0) check(move_command(0, 3, 5), "command 1: run at 3");
        if (cyc == 6) {
            // 動いている途中で次の命令。空いている方の PulsePlan に組み立てる（待たない）
            const uint32_t w = g_waits;
            check(move_command(0, -2, 3), "command 2: run at -2 (from the current speed)");
            check(g_waits == w, "command 2 did not wait: the other plan was free");
            // すぐにもう1つ。今の列と切り替え待ちの列で両方使用中なので、ISR を1回待ってから組み立てる
            check(move_command(0, 1, 2), "command 3: run at 1");
            check(g_waits == w + 1, "command 3 waited for one ISR");
            prev = ax0.state().vel;   // 待った間の ISR の分
        }
        pulse_isr();
        const AxisState s0 = ax0.state();
        std::printf("%3d | %8d %3d\n", cyc, (int)s0.pos, (int)s0.vel);
        check(std::abs(s0.vel - prev) <= 1, "run-time commands: velocity changes smoothly");
        if (cyc == 3) check(s0.vel == 3, "command 1 reached 3");
        prev = s0.vel;
    }
    check(ax0.state().vel == 0 && ax0.finished() && !ax0.underrun(), "ax0 stops after command 3");

    // ---- 1周期で終わるジェネレータを並べる ----
    // 終わった周期の中で次を箱に作って続けるので、先読みがなくても途切れない
    std::printf("\none-cycle generators (ax1):");
    {
        Plan* plan = free_plan(1);
        check(plan != nullptr, "ax1 has a free plan");
        static const int32_t kVel[] = { 1, 2, 3, 2, 1, 0 };
        AxisState s;
        const uint32_t t = ax1.snapshot(s);
        plan->clear();
        for (int32_t v : kVel) {
            check(plan->add_args<RampGen>(v, 1, 1u), "add_args: built from constructor arguments");   // 1周期だけ
        }
        check(ax1.post_immediate(plan->sequence(), t), "post the one-cycle sequence");
        for (int32_t v : kVel) {
            pulse_isr();
            std::printf(" %d", (int)ax1.state().vel);
            check(ax1.state().vel == v, "one-cycle generators: one per cycle, no gap");
        }
        std::printf("\n");
        // 最後のジェネレータは、次の周期の step() で false を返して終わる
        check(!ax1.finished(), "the last generator is still in the box");
        pulse_isr();
        check(ax1.state().vel == 0 && ax1.finished() && !ax1.underrun(), "one-cycle generators: finished without underrun");
    }

    // 開発中に見るもの：ISR の時間の最大と、ぎりぎり（50%超え）・間に合わない（周期超え）の回数
    std::printf("\nISR time: max=%u near_limit=%u over=%u (period %u)\n", (unsigned)g_pool.max_time,
                (unsigned)g_pool.near_count, (unsigned)g_pool.over_count, (unsigned)g_pool.period);

    if (g_fail == 0) { std::printf("\nall passed\n"); return 0; }
    std::printf("\n%d check(s) failed\n", g_fail);
    return 1;
}
