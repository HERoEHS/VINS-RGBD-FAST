// [SW1-2155 E-4] 밀림 상한 — 순수부(lag_cap.h) 시험: 사유 진리표(우선순위·NaN·간격 경계·끔 = 그림자 1.0·0.3 미만),
//   줄 도우미(가짜 줄: 앞쪽만 잘림·가장 새 프레임 남음·INITIAL 안 자름·끈 채 순서·개수 같음·재시작 엇갈림),
//   60 s 창 셈(over_cap = keep_* 합·in = done + skipped·창 경계·시각 역행), 줄 글자 고정.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <queue>
#include <string>
#include <vector>

#include "../src/utility/lag_cap.h"

namespace
{

using lag_cap::Reason;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// 가짜 줄의 프레임 — 헤더 시각과 이름표(순서 확인용)
struct Fake
{
    double t;
    int    id;
};
using FakeQueue = std::queue<Fake>;

// latest_imu − (t + td) 로 L_pop 을 내는 가짜 시계
struct FakeClock
{
    double latest_imu;
    double td;
    double operator()(double t) const { return lag_cap::lagPop(latest_imu, t, td); }
};

double HeaderOf(const Fake &f) { return f.t; }

FakeQueue MakeQueue(const std::vector<double> &ts, int first_id)
{
    FakeQueue q;
    int       id = first_id;
    for (double t : ts)
        q.push(Fake{t, id++});
    return q;
}

// 뒷단 한 바퀴 흉내: 맨 앞을 꺼내 takeFreshest → 처리한 프레임을 돌려준다
struct Round
{
    Fake                            processed;
    long                            skipped;
    std::vector<lag_cap::FrameInfo> infos;
};

Round OneRound(FakeQueue &q, const lag_cap::TakeContext &ctx, const FakeClock &clk)
{
    Round r{};
    const long q_at = static_cast<long>(q.size());
    Fake       f    = q.front();
    q.pop();
    r.skipped   = lag_cap::takeFreshest(q, f, q_at, ctx, HeaderOf, clk,
                                        [&r](const lag_cap::FrameInfo &fi) { r.infos.push_back(fi); });
    r.processed = f;
    return r;
}

}  // namespace

// ---- 설정값 ----

TEST(LagCap, EffectiveCapAndWarn)
{
    EXPECT_EQ(lag_cap::effectiveCapS(0.0), 0.0);
    EXPECT_EQ(lag_cap::effectiveCapS(0.29), 0.0);
    EXPECT_EQ(lag_cap::effectiveCapS(0.3), 0.3);
    EXPECT_EQ(lag_cap::effectiveCapS(1.0), 1.0);
    EXPECT_EQ(lag_cap::effectiveCapS(-1.0), 0.0);
    EXPECT_EQ(lag_cap::effectiveCapS(kNaN), 0.0);

    EXPECT_FALSE(lag_cap::cfgNeedsWarn(0.0)) << "0 은 그냥 끔(경고 없음)";
    EXPECT_TRUE(lag_cap::cfgNeedsWarn(0.2));
    EXPECT_TRUE(lag_cap::cfgNeedsWarn(0.299));
    EXPECT_TRUE(lag_cap::cfgNeedsWarn(-1.0));
    EXPECT_TRUE(lag_cap::cfgNeedsWarn(kNaN));
    EXPECT_FALSE(lag_cap::cfgNeedsWarn(0.3));
    EXPECT_FALSE(lag_cap::cfgNeedsWarn(1.0));

    EXPECT_DOUBLE_EQ(lag_cap::kMinCapS, 0.3);
    EXPECT_DOUBLE_EQ(lag_cap::kShadowCapS, 1.0);
    EXPECT_DOUBLE_EQ(lag_cap::kGapKeepS, 1.0);
    EXPECT_DOUBLE_EQ(lag_cap::kWindowS, 60.0);
    EXPECT_DOUBLE_EQ(lag_cap::kRunEndQuietS, 5.0);
}

TEST(LagCap, LagPopUsesHeaderPlusTd)
{
    EXPECT_DOUBLE_EQ(lag_cap::lagPop(10.0, 8.0, 0.25), 1.75);
    EXPECT_TRUE(std::isnan(lag_cap::lagPop(kNaN, 8.0, 0.0))) << "IMU 없음 → NaN";
}

// ---- 사유 진리표 ----

// 각 줄은 '더 낮은 우선순위 조건을 모두 켠 채' 높은 조건 하나를 켜, 순서가 그대로인지 본다.
TEST(LagCap, DecidePriorityTable)
{
    struct Row
    {
        double      cap, L;
        bool        nonlinear, resetting, newer;
        double      gap;
        Reason      want;
        const char *why;
    };
    const Row rows[] = {
        // 1. 끔: 다른 모든 조건이 '건너뜀' 쪽이어도 kOff
        {0.0, 5.0, true, false, true, 0.1, Reason::kOff, "cap 0"},
        {0.2, 5.0, true, false, true, 0.1, Reason::kOff, "0.3 미만 = 끔"},
        {-1.0, 5.0, true, false, true, 0.1, Reason::kOff, "음수 = 끔"},
        // 2. 상한 아래·NaN: 초기화 중·재시작·가장 새·간격 넘김이 같이 있어도 kUnderCap
        {1.0, 0.5, false, true, false, 5.0, Reason::kUnderCap, "L < cap"},
        {1.0, 1.0, false, true, false, 5.0, Reason::kUnderCap, "L == cap 은 처리(넘을 때만)"},
        {1.0, kNaN, false, true, false, 5.0, Reason::kUnderCap, "NaN = IMU 없음 → 늘 처리"},
        {1.0, kNaN, true, false, true, 0.1, Reason::kUnderCap, "NaN 은 다른 조건이 다 건너뜀이어도 처리"},
        // 3. 초기화 중
        {1.0, 5.0, false, true, false, 5.0, Reason::kKeepInit, "INITIAL 이 재시작보다 먼저"},
        {1.0, 5.0, false, false, true, 0.1, Reason::kKeepInit, "INITIAL 만"},
        // 4. 재시작 요청 중
        {1.0, 5.0, true, true, false, 5.0, Reason::kKeepReset, "재시작이 가장 새보다 먼저"},
        {1.0, 5.0, true, true, true, 0.1, Reason::kKeepReset, "재시작만"},
        // 5. 가장 새 프레임
        {1.0, 5.0, true, false, false, 5.0, Reason::kKeepLast, "가장 새가 간격보다 먼저"},
        {1.0, 5.0, true, false, false, kNaN, Reason::kKeepLast, "가장 새(다음 없음)"},
        // 6. 간격 지킴(경계 1.0 s: 넘을 때만 지킴)
        {1.0, 5.0, true, false, true, 1.0000001, Reason::kKeepGap, "간격 1.0 s 넘김"},
        {1.0, 5.0, true, false, true, kNaN, Reason::kKeepGap, "마지막 처리 모름 → 지킴"},
        {1.0, 5.0, true, false, true, 1.0, Reason::kSkip, "간격 정확히 1.0 s 는 건너뜀 허용"},
        // 7. 건너뜀
        {1.0, 1.0000001, true, false, true, 0.1, Reason::kSkip, "L 이 상한을 조금 넘음"},
        {0.3, 0.31, true, false, true, 0.1, Reason::kSkip, "하한 0.3 은 켬"},
        {0.5, 0.6, true, false, true, 0.9, Reason::kSkip, "0.5 상한"},
    };
    for (const Row &r : rows)
        EXPECT_EQ(lag_cap::decide(r.cap, r.L, r.nonlinear, r.resetting, r.newer, r.gap), r.want)
            << r.why << " → " << lag_cap::reasonName(lag_cap::decide(r.cap, r.L, r.nonlinear, r.resetting, r.newer, r.gap));
}

TEST(LagCap, ShadowCapWhenOff)
{
    // 끔: 실제는 kOff, 기록용은 그림자 상한 1.0 으로 판단
    lag_cap::Decision d = lag_cap::decideWithShadow(0.0, 1.5, true, false, true, 0.1);
    EXPECT_EQ(d.actual, Reason::kOff);
    EXPECT_EQ(d.counted, Reason::kSkip);
    EXPECT_DOUBLE_EQ(d.counted_cap, 1.0);
    EXPECT_FALSE(d.skip()) << "끔이면 실제로는 건너뛰지 않는다";

    d = lag_cap::decideWithShadow(0.0, 0.9, true, false, true, 0.1);
    EXPECT_EQ(d.counted, Reason::kUnderCap) << "그림자 상한은 1.0 — 0.9 는 아래";
    d = lag_cap::decideWithShadow(0.2, 1.5, true, false, false, 0.1);
    EXPECT_EQ(d.actual, Reason::kOff) << "0.3 미만 = 끔";
    EXPECT_EQ(d.counted, Reason::kKeepLast);

    // 켬: 기록용 = 실제
    d = lag_cap::decideWithShadow(0.5, 0.7, true, false, true, 0.1);
    EXPECT_EQ(d.actual, Reason::kSkip);
    EXPECT_EQ(d.counted, Reason::kSkip);
    EXPECT_DOUBLE_EQ(d.counted_cap, 0.5);
    EXPECT_TRUE(d.skip());
}

// ---- 줄 도우미(가짜 줄) ----

// 상한 넘는 앞쪽만 잘리고, 상한 안의 첫 프레임부터 남는다
TEST(LagCapTake, TrimsOnlyStaleFront)
{
    FakeQueue q = MakeQueue({8.6, 8.7, 8.8, 8.9, 9.0, 9.1, 9.2}, 0);
    lag_cap::TakeContext ctx;
    ctx.cap_cfg          = 1.0;
    ctx.nonlinear        = true;
    ctx.last_processed_t = 8.5;
    const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
    EXPECT_EQ(r.skipped, 4);
    EXPECT_EQ(r.processed.id, 4);
    EXPECT_DOUBLE_EQ(r.processed.t, 9.0);
    ASSERT_EQ(q.size(), 2u) << "상한 안 프레임은 줄에 그대로";
    EXPECT_EQ(q.front().id, 5);
    ASSERT_EQ(r.infos.size(), 5u);
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(r.infos[i].d.actual, Reason::kSkip) << i;
    EXPECT_EQ(r.infos[4].d.actual, Reason::kUnderCap);
    EXPECT_EQ(r.infos[0].q, 7) << "꺼낼 때 줄 길이(이 프레임 포함)";
    EXPECT_EQ(r.infos[1].q, 6);
    EXPECT_EQ(r.infos[4].q, 3);
    EXPECT_NEAR(r.infos[0].L_pop, 1.4, 1e-9);
}

// 모두 상한을 넘어도 가장 새 프레임은 처리한다 — 멈추지 않는다
TEST(LagCapTake, NewestFrameAlwaysKept)
{
    FakeQueue q = MakeQueue({5.0, 5.1, 5.2}, 0);
    lag_cap::TakeContext ctx;
    ctx.cap_cfg          = 1.0;
    ctx.nonlinear        = true;
    ctx.last_processed_t = 4.95;
    const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
    EXPECT_EQ(r.skipped, 2);
    EXPECT_EQ(r.processed.id, 2);
    EXPECT_TRUE(q.empty());
    EXPECT_EQ(r.infos.back().d.actual, Reason::kKeepLast);
}

// 초기화 중(INITIAL)엔 하나도 자르지 않는다
TEST(LagCapTake, InitialNeverTrims)
{
    FakeQueue q = MakeQueue({5.0, 5.1, 5.2}, 0);
    lag_cap::TakeContext ctx;
    ctx.cap_cfg          = 1.0;
    ctx.nonlinear        = false;
    ctx.last_processed_t = 4.95;
    const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
    EXPECT_EQ(r.skipped, 0);
    EXPECT_EQ(r.processed.id, 0);
    EXPECT_EQ(q.size(), 2u);
    ASSERT_EQ(r.infos.size(), 1u);
    EXPECT_EQ(r.infos[0].d.actual, Reason::kKeepInit);
}

// 간격 지킴 — 건너뛰면 처리 간격이 1.0 s 를 넘을 때 멈추고, 정확히 1.0 s 면 건너뛴다
TEST(LagCapTake, GapKeepStopsSkipping)
{
    {
        FakeQueue q = MakeQueue({6.5, 7.25, 7.5}, 0);
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = 1.0;
        ctx.nonlinear        = true;
        ctx.last_processed_t = 6.0;
        const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
        EXPECT_EQ(r.skipped, 0) << "다음 7.25 − 마지막 6.0 = 1.25 > 1.0";
        EXPECT_EQ(r.processed.id, 0);
        EXPECT_EQ(r.infos[0].d.actual, Reason::kKeepGap);
    }
    {
        FakeQueue q = MakeQueue({6.5, 7.0, 7.5}, 0);
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = 1.0;
        ctx.nonlinear        = true;
        ctx.last_processed_t = 6.0;
        const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
        EXPECT_EQ(r.skipped, 1) << "7.0 − 6.0 = 1.0 은 허용, 그다음 7.5 − 6.0 > 1.0 이라 7.0 에서 멈춤";
        EXPECT_EQ(r.processed.id, 1);
        EXPECT_EQ(r.infos[1].d.actual, Reason::kKeepGap);
    }
}

// 끈 채면 줄의 모든 프레임을 순서·개수 그대로 처리한다(그림자 셈만)
TEST(LagCapTake, OffKeepsOrderAndCount)
{
    std::vector<double> ts;
    for (int i = 0; i < 50; ++i)
        ts.push_back(1.0 + 0.1 * i);
    FakeQueue        q = MakeQueue(ts, 0);
    std::vector<int> processed;
    double           last = kNaN;
    long             shadow_skips = 0;
    while (!q.empty())
    {
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = 0.0;
        ctx.nonlinear        = true;
        ctx.last_processed_t = last;
        const Round r        = OneRound(q, ctx, FakeClock{10.0, 0.0});
        EXPECT_EQ(r.skipped, 0);
        ASSERT_EQ(r.infos.size(), 1u);
        EXPECT_EQ(r.infos[0].d.actual, Reason::kOff);
        if (r.infos[0].d.counted == Reason::kSkip)
            ++shadow_skips;
        processed.push_back(r.processed.id);
        last = r.processed.t;
    }
    ASSERT_EQ(processed.size(), ts.size());
    for (size_t i = 0; i < processed.size(); ++i)
        EXPECT_EQ(processed[i], static_cast<int>(i));
    EXPECT_GT(shadow_skips, 0) << "그림자 상한 1.0 으로는 오래된 앞쪽을 '건너뛰었을 것'으로 센다";
}

// 건너뛰기와 재시작이 엇갈리는 순서 — 꺼낸 직후 트래커가 줄을 비우면(영상 불연속) 엿볼 게 없어 f 를 처리한다
TEST(LagCapTake, TrackerClearedQueueRightBeforePeek)
{
    FakeQueue  q    = MakeQueue({5.0, 5.1, 5.2}, 0);
    const long q_at = static_cast<long>(q.size());
    Fake       f    = q.front();
    q.pop();
    while (!q.empty())  // 트래커 :443-445 흉내
        q.pop();
    lag_cap::TakeContext ctx;
    ctx.cap_cfg          = 1.0;
    ctx.nonlinear        = true;
    ctx.last_processed_t = 4.95;
    std::vector<lag_cap::FrameInfo> infos;
    const long skipped = lag_cap::takeFreshest(q, f, q_at, ctx, HeaderOf, FakeClock{10.0, 0.0},
                                               [&infos](const lag_cap::FrameInfo &fi) { infos.push_back(fi); });
    EXPECT_EQ(skipped, 0);
    EXPECT_EQ(f.id, 0);
    ASSERT_EQ(infos.size(), 1u);
    EXPECT_EQ(infos[0].d.actual, Reason::kKeepLast);

    // 재시작 요청이 선 채(consumeResetRequest 뒤 엇갈려 들어옴)면 자르지 않고 처리 — 다음 바퀴가 정리한다
    FakeQueue q2 = MakeQueue({5.0, 5.1, 5.2}, 0);
    ctx.resetting = true;
    const Round r = OneRound(q2, ctx, FakeClock{10.0, 0.0});
    EXPECT_EQ(r.skipped, 0);
    EXPECT_EQ(r.infos[0].d.actual, Reason::kKeepReset);
    EXPECT_EQ(q2.size(), 2u);
}

// IMU 가 아직 없으면(NaN) 늘 처리
TEST(LagCapTake, NoImuMeansProcess)
{
    FakeQueue q = MakeQueue({5.0, 5.1}, 0);
    lag_cap::TakeContext ctx;
    ctx.cap_cfg          = 1.0;
    ctx.nonlinear        = true;
    ctx.last_processed_t = 4.95;
    const Round r        = OneRound(q, ctx, FakeClock{kNaN, 0.0});
    EXPECT_EQ(r.skipped, 0);
    EXPECT_EQ(r.infos[0].d.actual, Reason::kUnderCap);
}

// 긴 멈춤 뒤 따라잡기: 처리 간격은 1.0 s 를 넘지 않고, 마지막엔 가장 새 프레임을 처리하며, 건너뛴 것은 모두 상한 위
TEST(LagCapTake, CatchUpAfterLongStall)
{
    std::vector<double> ts;
    for (int i = 1; i <= 200; ++i)
        ts.push_back(0.1 * i);  // 0.1 ~ 20.0
    FakeQueue        q = MakeQueue(ts, 0);
    lag_cap::Monitor mon;
    double           last   = 0.0;
    long             rounds = 0, skipped_total = 0;
    double           gap_max = 0.0;
    while (!q.empty())
    {
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = 1.0;
        ctx.nonlinear        = true;
        ctx.last_processed_t = last;
        const Round r        = OneRound(q, ctx, FakeClock{20.0, 0.0});
        for (const lag_cap::FrameInfo &fi : r.infos)
        {
            mon.onDecision(fi, 1.0);
            if (fi.d.skip())
            {
                EXPECT_GT(fi.L_pop, 1.0);
            }
        }
        gap_max = std::max(gap_max, r.processed.t - last);
        last    = r.processed.t;
        skipped_total += r.skipped;
        ++rounds;
    }
    EXPECT_LE(gap_max, 1.0 + 1e-9);
    EXPECT_NEAR(last, 20.0, 1e-9) << "가장 새 프레임이 마지막으로 처리된다";
    EXPECT_EQ(rounds + skipped_total, 200);
    EXPECT_GT(skipped_total, 150) << "긴 멈춤 뒤엔 대부분 건너뛴다";
}

// ---- 60 s 창 셈 ----

namespace
{
lag_cap::FrameInfo Info(double t, double L, long q, Reason actual, Reason counted, double counted_cap)
{
    lag_cap::FrameInfo fi;
    fi.t               = t;
    fi.L_pop           = L;
    fi.q               = q;
    fi.d.actual        = actual;
    fi.d.counted       = counted;
    fi.d.counted_cap   = counted_cap;
    return fi;
}
}  // namespace

TEST(LagCapMonitor, CountsAndWindowBoundaryOn)
{
    lag_cap::Monitor m;
    // 창 [100, 160): 처리 3(그중 상한 넘김 keep_last 1·keep_gap 1), 건너뜀 2
    EXPECT_FALSE(m.onDecision(Info(100.0, 0.5, 2, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0).window_done);
    m.onProcessed(kNaN, 0.010);
    m.onDecision(Info(110.0, 1.6, 4, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    m.onDecision(Info(110.1, 1.4, 3, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    m.onDecision(Info(110.2, 1.3, 2, Reason::kKeepGap, Reason::kKeepGap, 1.0), 1.0);
    m.onProcessed(0.9, 0.030);
    m.onDecision(Info(120.0, 2.0, 1, Reason::kKeepLast, Reason::kKeepLast, 1.0), 1.0);
    m.onProcessed(0.2, 0.020);
    // 160.0 에서 앞 창을 내놓고 이 프레임은 새 창에
    const lag_cap::Monitor::Output out =
        m.onDecision(Info(160.0, 0.1, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    ASSERT_TRUE(out.window_done);
    const lag_cap::WindowStats &w = out.window;
    EXPECT_DOUBLE_EQ(w.t_end, 160.0);
    EXPECT_DOUBLE_EQ(w.cap, 1.0);
    EXPECT_EQ(w.in, 5);
    EXPECT_EQ(w.done, 3);
    EXPECT_EQ(w.skipped, 2);
    EXPECT_EQ(w.in, w.done + w.skipped);
    EXPECT_EQ(w.would_skip, 0);
    EXPECT_DOUBLE_EQ(w.done_L_max, 2.0);
    EXPECT_DOUBLE_EQ(w.skip_L_min, 1.4);
    EXPECT_EQ(w.over_cap, 2);
    EXPECT_EQ(w.keep_last, 1);
    EXPECT_EQ(w.keep_gap, 1);
    EXPECT_EQ(w.over_cap, w.keep_init + w.keep_reset + w.keep_last + w.keep_gap);
    EXPECT_DOUBLE_EQ(w.gap_max, 0.9);
    EXPECT_EQ(w.proc_n, 3);
    EXPECT_DOUBLE_EQ(w.proc_p90, 0.030) << "3개 중 ceil(2.7)=3 번째";
    EXPECT_EQ(w.q_max, 4);
    EXPECT_EQ(lag_cap::windowLine(w),
              "[LAG-CAP] 60s t=160.000 cap=1.000 in=5 done=3 skipped=2 would_skip=- done_L_max=2.000000 "
              "skip_L_min=1.400000 over_cap=2 keep_init=0 keep_reset=0 keep_last=1 keep_gap=1 gap_max=0.900 "
              "proc_p90=0.030 q_max=4");
}

TEST(LagCapMonitor, ShadowCountsWhenOff)
{
    lag_cap::Monitor m;
    m.onDecision(Info(0.0, 0.4, 1, Reason::kOff, Reason::kUnderCap, 1.0), 0.0);
    m.onDecision(Info(1.0, 1.5, 3, Reason::kOff, Reason::kSkip, 1.0), 0.0);
    m.onDecision(Info(2.0, 1.2, 2, Reason::kOff, Reason::kKeepInit, 1.0), 0.0);
    m.onDecision(Info(3.0, 1.1, 1, Reason::kOff, Reason::kKeepReset, 1.0), 0.0);
    const lag_cap::Monitor::Output out = m.onDecision(Info(61.0, 0.2, 1, Reason::kOff, Reason::kUnderCap, 1.0), 0.0);
    ASSERT_TRUE(out.window_done);
    const lag_cap::WindowStats &w = out.window;
    EXPECT_EQ(w.in, 4);
    EXPECT_EQ(w.done, 4) << "끄면 모두 처리";
    EXPECT_EQ(w.skipped, 0);
    EXPECT_EQ(w.would_skip, 1);
    EXPECT_DOUBLE_EQ(w.done_L_max, 1.5) << "끄면 그림자로 건너뛰었을 프레임도 실제론 처리 — done 에 든다";
    EXPECT_DOUBLE_EQ(w.skip_L_min, 1.5);
    EXPECT_EQ(w.over_cap, 2);
    EXPECT_EQ(w.over_cap, w.keep_init + w.keep_reset + w.keep_last + w.keep_gap);
    EXPECT_EQ(lag_cap::windowLine(w),
              "[LAG-CAP] 60s t=61.000 cap=0.000 in=4 done=4 skipped=0 would_skip=1 done_L_max=1.500000 "
              "skip_L_min=1.500000 over_cap=2 keep_init=1 keep_reset=1 keep_last=0 keep_gap=0 gap_max=- "
              "proc_p90=- q_max=3");
}

// 값 없는 칸은 '-'
TEST(LagCapMonitor, EmptyFieldsPrintDash)
{
    lag_cap::WindowStats w;
    w.t_end = 5.0;
    EXPECT_EQ(lag_cap::windowLine(w),
              "[LAG-CAP] 60s t=5.000 cap=0.000 in=0 done=0 skipped=0 would_skip=0 done_L_max=- skip_L_min=- "
              "over_cap=0 keep_init=0 keep_reset=0 keep_last=0 keep_gap=0 gap_max=- proc_p90=- q_max=-");
    // NaN L(IMU 없음)만 있으면 L 칸은 '-'
    lag_cap::Monitor m;
    m.onDecision(Info(0.0, kNaN, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    const lag_cap::Monitor::Output out = m.onDecision(Info(60.0, kNaN, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    ASSERT_TRUE(out.window_done);
    EXPECT_EQ(lag_cap::windowLine(out.window),
              "[LAG-CAP] 60s t=60.000 cap=1.000 in=1 done=1 skipped=0 would_skip=- done_L_max=- skip_L_min=- "
              "over_cap=0 keep_init=0 keep_reset=0 keep_last=0 keep_gap=0 gap_max=- proc_p90=- q_max=1");
}

// 시각이 창 시작보다(또는 직전보다) 뒤로 가면 창을 새로 연다 — 버린 창은 찍지 않는다
TEST(LagCapMonitor, TimeGoingBackResetsWindow)
{
    lag_cap::Monitor m;
    m.onDecision(Info(100.0, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    m.onDecision(Info(130.0, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    // 되감기: 10.0 → 새 창 [10, 70)
    EXPECT_FALSE(m.onDecision(Info(10.0, 0.5, 7, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0).window_done);
    EXPECT_FALSE(m.onDecision(Info(69.0, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0).window_done)
        << "옛 창 시작(100) 기준이면 안 된다";
    const lag_cap::Monitor::Output out = m.onDecision(Info(70.0, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    ASSERT_TRUE(out.window_done);
    EXPECT_EQ(out.window.in, 2) << "되감기 뒤 프레임만";
    EXPECT_EQ(out.window.q_max, 7);
}

// 임의 순서의 사유를 넣어도 over_cap = keep_* 합, in = done + skipped
TEST(LagCapMonitor, InvariantsHoldForMixedReasons)
{
    const Reason reasons[] = {Reason::kUnderCap, Reason::kKeepInit, Reason::kKeepReset, Reason::kKeepLast,
                              Reason::kKeepGap,  Reason::kSkip,     Reason::kUnderCap, Reason::kSkip};
    for (double cap : {0.0, 1.0})
    {
        lag_cap::Monitor m;
        unsigned         seed = 12345;
        for (int i = 0; i < 2000; ++i)
        {
            seed            = seed * 1103515245u + 12345u;
            const Reason r  = reasons[(seed >> 16) % 8];
            const bool   on = cap > 0.0;
            const lag_cap::Monitor::Output out =
                m.onDecision(Info(0.1 * i, 0.5 + 0.001 * (i % 700), 1 + i % 9, on ? r : Reason::kOff, r, 1.0), cap);
            if (!out.window_done)
                continue;
            const lag_cap::WindowStats &w = out.window;
            EXPECT_EQ(w.over_cap, w.keep_init + w.keep_reset + w.keep_last + w.keep_gap);
            EXPECT_EQ(w.in, w.done + w.skipped);
            if (on)
            {
                EXPECT_EQ(w.would_skip, 0);
            }
            else
            {
                EXPECT_EQ(w.skipped, 0);
            }
        }
    }
}

// ---- 건너뛰기 구간 줄 ----

TEST(LagCapMonitor, SkipRunStartAndEnd)
{
    lag_cap::Monitor m;
    lag_cap::Monitor::Output o = m.onDecision(Info(10.0, 1.7, 5, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    ASSERT_TRUE(o.run.started);
    EXPECT_FALSE(o.run.ended);
    EXPECT_EQ(lag_cap::runStartLine(o.run.start_t, o.run.start_L, o.run.start_q),
              "[LAG-CAP] 건너뛰기 시작 t=10.000 L_pop=1.700000 q=5");
    o = m.onDecision(Info(10.1, 1.0, 4, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    EXPECT_FALSE(o.run.started || o.run.ended);
    o = m.onDecision(Info(12.0, 1.2, 3, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    EXPECT_FALSE(o.run.started) << "5 s 안의 건너뜀은 같은 구간";
    o = m.onDecision(Info(16.9, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    EXPECT_FALSE(o.run.ended) << "마지막 건너뜀(12.0) 뒤 4.9 s";
    o = m.onDecision(Info(17.0, 0.5, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    ASSERT_TRUE(o.run.ended);
    EXPECT_EQ(lag_cap::runEndLine(o.run.end_t, o.run.len_s, o.run.count),
              "[LAG-CAP] 건너뛰기 끝 t=12.000 동안=2.00 건너뜀=2");
    // 끝난 뒤 새 건너뜀 = 새 시작, 끄고는(kOff) 구간 줄이 없다
    o = m.onDecision(Info(30.0, 1.5, 2, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    EXPECT_TRUE(o.run.started);
    lag_cap::Monitor off;
    o = off.onDecision(Info(1.0, 1.5, 2, Reason::kOff, Reason::kSkip, 1.0), 0.0);
    EXPECT_FALSE(o.run.started) << "그림자 건너뜀은 구간 줄을 내지 않는다";
}

// 끝날 때와 새로 시작할 때가 한 프레임에 겹칠 수 있다(5 s 넘게 쉬다 다시 건너뜀) — 시각이 뒤로 가도 구간을 닫는다
TEST(LagCapMonitor, SkipRunEndAndRestartSameFrame)
{
    lag_cap::Monitor m;
    m.onDecision(Info(10.0, 1.7, 5, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    lag_cap::Monitor::Output o = m.onDecision(Info(20.0, 1.3, 2, Reason::kSkip, Reason::kSkip, 1.0), 1.0);
    EXPECT_TRUE(o.run.ended);
    EXPECT_TRUE(o.run.started);
    EXPECT_EQ(o.run.count, 1);
    o = m.onDecision(Info(5.0, 0.2, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0), 1.0);
    EXPECT_TRUE(o.run.ended) << "되감기";
    EXPECT_DOUBLE_EQ(o.run.end_t, 20.0);
}

// [critic 코드 1차 MAJOR 1] 상한을 아주 조금(1e-4) 넘어 건너뛴 프레임 — 찍힌 skip_L_min 이 찍힌 cap 보다 커야 한다.
//   3자리로 찍던 때는 'skip_L_min=1.000 cap=1.00' 이 되어 재생 검사 'skip_L_min > cap' 이 헛 불합격했다.
TEST(LagCapMonitor, PrintedSkipLMinExceedsPrintedCap)
{
    for (double cap : {1.0, 0.5, 0.3})
    {
        // 실제 판단 길을 그대로: 상한 + 1e-4 인 프레임을 takeFreshest 로 건너뛰게 한다
        FakeQueue q = MakeQueue({5.0, 5.05}, 0);
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = cap;
        ctx.nonlinear        = true;
        ctx.last_processed_t = 4.95;
        lag_cap::Monitor m;
        // 5.0 의 L = cap + 1e-4(상한 위 → 건너뜀), 5.05 의 L = cap + 1e-4 − 0.05(상한 아래 → 처리)
        const Round r = OneRound(q, ctx, FakeClock{5.0 + cap + 1e-4, 0.0});
        ASSERT_EQ(r.skipped, 1) << cap;
        for (const lag_cap::FrameInfo &fi : r.infos)
            m.onDecision(fi, cap);
        const lag_cap::Monitor::Output out = m.onDecision(Info(70.0, 0.1, 1, Reason::kUnderCap, Reason::kUnderCap, cap), cap);
        ASSERT_TRUE(out.window_done);
        const std::string line = lag_cap::windowLine(out.window);
        // 줄에서 글자로 꺼내 비교한다(분석 도구가 하는 그대로)
        const auto field = [&line](const std::string &key) {
            const size_t at = line.find(" " + key + "=");
            EXPECT_NE(at, std::string::npos) << key;
            return std::stod(line.substr(at + key.size() + 2));
        };
        EXPECT_GT(field("skip_L_min"), field("cap")) << line;
        EXPECT_GT(field("done_L_max"), 0.0) << line;
        // 시작 줄의 L_pop 도 상한보다 크게 찍힌다
        ASSERT_TRUE(r.infos[0].d.skip());
        const std::string start = lag_cap::runStartLine(r.infos[0].t, r.infos[0].L_pop, r.infos[0].q);
        const size_t      at    = start.find("L_pop=");
        ASSERT_NE(at, std::string::npos);
        EXPECT_GT(std::stod(start.substr(at + 6)), cap) << start;
    }
}

// 판단 줄(DEBUG) — under_cap 이 아닌 판단만, 글자 고정
TEST(LagCapMonitor, DecisionLine)
{
    const lag_cap::FrameInfo skip = Info(10.25, 1.0004, 5, Reason::kSkip, Reason::kSkip, 1.0);
    EXPECT_TRUE(lag_cap::logsDecision(skip));
    EXPECT_EQ(lag_cap::decisionLine(skip), "[LAG-CAP] 판단 t=10.250000 L_pop=1.000400 사유=skip q=5 실제=skip");
    const lag_cap::FrameInfo shadow = Info(3.5, 1.5, 2, Reason::kOff, Reason::kKeepGap, 1.0);
    EXPECT_TRUE(lag_cap::logsDecision(shadow)) << "끔이어도 그림자 사유가 under_cap 이 아니면 남긴다";
    EXPECT_EQ(lag_cap::decisionLine(shadow), "[LAG-CAP] 판단 t=3.500000 L_pop=1.500000 사유=keep_gap q=2 실제=off");
    EXPECT_FALSE(lag_cap::logsDecision(Info(1.0, 0.2, 1, Reason::kUnderCap, Reason::kUnderCap, 1.0)));
    EXPECT_FALSE(lag_cap::logsDecision(Info(1.0, 0.2, 1, Reason::kOff, Reason::kUnderCap, 1.0)));
    EXPECT_EQ(lag_cap::decisionLine(Info(1.0, std::numeric_limits<double>::quiet_NaN(), 1, Reason::kKeepInit,
                                         Reason::kKeepInit, 1.0)),
              "[LAG-CAP] 판단 t=1.000000 L_pop=nan 사유=keep_init q=1 실제=keep_init");
}
