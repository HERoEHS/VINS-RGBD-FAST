// [SW1-2155 E-2] 밀림 문 순수 판정·그림자 문·60 s 창 셈·줄 형식(hf_lag_gate.h)
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "../src/utility/hf_lag_gate.h"

using hf_lag_gate::ClosureEnd;
using hf_lag_gate::Edge;
using hf_lag_gate::Gate;
using hf_lag_gate::Monitor;
using hf_lag_gate::PublishGate;
using hf_lag_gate::WindowStats;

namespace
{
const double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

// ---- 순수 판정 ----

TEST(HfLagGate, ZeroIsOff)
{
    Gate g(0.0);
    EXPECT_FALSE(g.enabled());
    EXPECT_EQ(g.update(0.0, 100.0), Edge::kNone);
    EXPECT_FALSE(g.closed());
    EXPECT_EQ(g.count(), 0);
}

TEST(HfLagGate, BelowOneIsOff)
{
    // 1.0 미만이면 복귀선(문턱 − 0.5)이 0.5 미만 — 0.5 이하면 L ≥ 0 이라 영원히 안 열린다. 그래서 끔.
    for (double cfg : {0.5, 0.99, -3.0, kNaN})
    {
        EXPECT_EQ(hf_lag_gate::effectiveMaxS(cfg), 0.0) << cfg;
        Gate g(cfg);
        EXPECT_FALSE(g.enabled()) << cfg;
        EXPECT_EQ(g.update(1.0, 50.0), Edge::kNone) << cfg;
        EXPECT_FALSE(g.closed()) << cfg;
    }
    EXPECT_EQ(hf_lag_gate::effectiveMaxS(1.0), 1.0);
    EXPECT_EQ(hf_lag_gate::effectiveMaxS(5.0), 5.0);
}

TEST(HfLagGate, ClosesOnlyAboveThreshold)
{
    Gate g(5.0);
    EXPECT_EQ(g.update(10.0, 5.0), Edge::kNone) << "문턱과 같으면 닫지 않는다(L > 문턱만)";
    EXPECT_EQ(g.update(10.1, 5.001), Edge::kClosed);
    EXPECT_TRUE(g.closed());
    EXPECT_DOUBLE_EQ(g.sinceT(), 10.1);
    EXPECT_DOUBLE_EQ(g.maxLag(), 5.001);
    EXPECT_EQ(g.count(), 1);
}

TEST(HfLagGate, ReleaseHysteresis)
{
    Gate g(5.0);
    ASSERT_EQ(g.update(0.0, 5.2), Edge::kClosed);
    EXPECT_EQ(g.update(0.1, 6.3), Edge::kNone);
    EXPECT_EQ(g.update(0.2, 4.9), Edge::kNone) << "문턱 아래여도 되튐(−0.5 s) 위면 닫힌 채";
    EXPECT_EQ(g.update(0.3, 4.501), Edge::kNone);
    EXPECT_EQ(g.update(0.4, 4.5), Edge::kOpened) << "L ≤ 문턱 − 0.5 에서 연다";
    EXPECT_FALSE(g.closed());
    EXPECT_DOUBLE_EQ(g.maxLag(), 6.3);
    EXPECT_DOUBLE_EQ(g.sinceT(), 0.0) << "끝난 닫힘의 시작 시각은 남는다";
    ASSERT_EQ(g.update(0.5, 5.1), Edge::kClosed);
    EXPECT_EQ(g.count(), 2);

    // 가장 낮은 문턱 1.0 → 복귀선 0.5
    Gate low(1.0);
    ASSERT_EQ(low.update(0.0, 1.01), Edge::kClosed);
    EXPECT_EQ(low.update(0.1, 0.51), Edge::kNone);
    EXPECT_EQ(low.update(0.2, 0.5), Edge::kOpened);
}

TEST(HfLagGate, NaNNeverCloses)
{
    Gate g(2.0);
    for (int i = 0; i < 100; ++i)
        EXPECT_EQ(g.update(i * 0.005, kNaN), Edge::kNone);
    EXPECT_FALSE(g.closed());
    // 닫힌 문에 NaN 이 와도 순수 판정은 그대로 둔다 — 처음으로 돌리기는 호출자(reset)
    ASSERT_EQ(g.update(1.0, 3.0), Edge::kClosed);
    EXPECT_EQ(g.update(1.1, kNaN), Edge::kNone);
    EXPECT_TRUE(g.closed());
    g.reset();
    EXPECT_FALSE(g.closed());
    EXPECT_EQ(g.count(), 1) << "reset 은 누적 횟수를 지우지 않는다";
    EXPECT_EQ(g.update(1.2, kNaN), Edge::kNone);
    EXPECT_FALSE(g.closed());
}

TEST(HfLagGate, SawtoothClosesOnce)
{
    // 실제 밀림 꼴: IMU 마다 0.005 s 씩 늘다가 해가 나오면 0.2 s 떨어진다 — 문턱 근처에서 0.2 s 폭으로 오르내림
    Gate   g(5.0);
    double lag    = 4.0;
    int    closes = 0, opens = 0;
    for (int i = 0; i < 20000; ++i)
    {
        lag += 0.005;
        if (lag > 5.1)
            lag -= 0.2;  // 4.9 ~ 5.1 사이 톱니
        const Edge e = g.update(i * 0.005, lag);
        closes += e == Edge::kClosed;
        opens += e == Edge::kOpened;
    }
    EXPECT_EQ(closes, 1);
    EXPECT_EQ(opens, 0);
    EXPECT_TRUE(g.closed());
}

TEST(HfLagGate, DisabledWhileClosedOpens)
{
    Gate g(5.0);
    ASSERT_EQ(g.update(0.0, 6.0), Edge::kClosed);
    g.setMaxS(0.0);
    EXPECT_EQ(g.update(0.1, 6.0), Edge::kOpened) << "꺼진 문이 닫힌 채 남으면 안 된다";
    EXPECT_FALSE(g.closed());
    EXPECT_EQ(g.update(0.2, 60.0), Edge::kNone);
}

// ---- 진짜 문(경고 시점·건너뛴 수·재시작 끝) ----

TEST(HfLagPublishGate, EventsAndCounts)
{
    PublishGate pg;
    pg.setMaxS(5.0);
    using Ev = PublishGate::Event;
    int i = 0;
    const auto t = [&]() { return 1000.0 + i * 0.005; };
    for (; i < 100; ++i)
        EXPECT_EQ(pg.update(t(), 1.0), Ev::kNone);
    ASSERT_EQ(pg.update(t(), 5.5), Ev::kCut);
    const double t_cut = t();
    EXPECT_EQ(pg.cutCount(), 1);
    pg.noteBlocked();
    int still = 0;
    for (++i; t() - t_cut < 25.0; ++i)
    {
        const Ev e = pg.update(t(), 6.0);
        ASSERT_TRUE(e == Ev::kNone || e == Ev::kStillCut);
        still += e == Ev::kStillCut;
        pg.noteBlocked();
    }
    EXPECT_EQ(still, 2) << "닫힌 25 s 동안 지속 경고는 10 s 마다 = 2번";
    const long blocked = pg.blockedThis();
    EXPECT_EQ(blocked, pg.blockedTotal());
    ASSERT_EQ(pg.update(t(), 4.4), Ev::kRecovered);
    EXPECT_NEAR(pg.lastLengthS(), t() - t_cut, 1e-9);
    EXPECT_DOUBLE_EQ(pg.maxLag(), 6.0);
    EXPECT_FALSE(pg.closed());

    // 해가 사라지면(NaN): 열려 있으면 아무 일 없고, 닫혀 있으면 처음으로 + 끝=재시작
    EXPECT_EQ(pg.update(t(), kNaN), Ev::kNone);
    ++i;
    ASSERT_EQ(pg.update(t(), 7.0), Ev::kCut);
    EXPECT_EQ(pg.blockedThis(), 0) << "새 닫힘은 건너뛴 수를 0 부터";
    pg.noteBlocked();
    const double t_cut2 = t();
    for (int k = 0; k < 200; ++k)
    {
        ++i;
        pg.update(t(), 7.0);
    }
    const double t_last_valid = t();
    // 재시작을 부른 표본은 시각이 뛰었을 수 있다(여기선 4 s 앞) — 길이는 직전 정상 표본까지
    ASSERT_EQ(pg.update(t() + 4.0, kNaN), Ev::kRestartEnd);
    EXPECT_FALSE(pg.closed());
    EXPECT_NEAR(pg.lastLengthS(), t_last_valid - t_cut2, 1e-9);
    EXPECT_EQ(pg.blockedTotal(), blocked + 1);
    EXPECT_EQ(pg.cutCount(), 2) << "누적 횟수는 재시작을 넘어 남는다";
    ++i;
    EXPECT_EQ(pg.update(t(), kNaN), Ev::kNone) << "NaN 이 이어져도 끝 줄은 한 번";
}

TEST(HfLagPublishGate, OffNeverFires)
{
    PublishGate pg;  // 기본 0 = 끔
    for (int i = 0; i < 5000; ++i)
    {
        const double lag = (i % 3 == 0) ? kNaN : 100.0;
        EXPECT_EQ(pg.update(i * 0.005, lag), PublishGate::Event::kNone);
    }
    EXPECT_FALSE(pg.closed());
    EXPECT_EQ(pg.cutCount(), 0);
}

// ---- 줄 형식(글자 고정) ----

TEST(HfLagLines, WindowLineFormat)
{
    WindowStats w;
    w.t_end   = 1234.5678;
    w.lag_n   = 10;
    w.max_lag = 5.8234;
    w.over2_s = 12.34;
    w.over3_s = 3.21;
    w.sh_n[0] = 3;
    w.sh_s[0] = 20.04;
    w.sh_n[1] = 1;
    w.sh_s[1] = 7.8;
    w.sh_n[2] = 1;
    w.sh_s[2] = 5.3;
    w.sh_n[3] = 0;
    w.sh_s[3] = 0.0;
    w.img_s   = 1.26;
    w.init_s  = 0.0;
    w.reset_s = 0.04;
    EXPECT_EQ(hf_lag_gate::windowLine(w),
              "[HF-LAG] 60s t=1234.568 max=5.82 over2=12.3 over3=3.2 sh2=3/20.0 sh3=1/7.8 sh4=1/5.3 sh5=0/0.0 "
              "img=1.3 init=0.0 reset=0.0");
}

TEST(HfLagLines, WindowLineDashesWithoutLag)
{
    WindowStats w;
    w.t_end  = 60.0;
    w.init_s = 59.99;
    w.img_s  = 0.0;
    EXPECT_EQ(hf_lag_gate::windowLine(w),
              "[HF-LAG] 60s t=60.000 max=- over2=- over3=- sh2=- sh3=- sh4=- sh5=- img=0.0 init=60.0 reset=0.0");
}

TEST(HfLagLines, ClosureLineFormat)
{
    EXPECT_EQ(hf_lag_gate::closureLine("그림자5", 100.25, 5.3, 5.82, false),
              "[HF-LAG] 닫힘 그림자5 t=100.250 길이=5.30 최대=5.82 끝=복귀");
    EXPECT_EQ(hf_lag_gate::closureLine("그림자4", 7.0, 0.01, 4.01, true),
              "[HF-LAG] 닫힘 그림자4 t=7.000 길이=0.01 최대=4.01 끝=재시작");
    EXPECT_EQ(hf_lag_gate::closureLine("문", 1.5, 2.0, 6.0, false),
              "[HF-LAG] 닫힘 문 t=1.500 길이=2.00 최대=6.00 끝=복귀");
}

TEST(HfLagLines, GateLines)
{
    EXPECT_EQ(hf_lag_gate::lagCutLine(5.0123, 5.0, 3),
              "[HF-LAG] 밀림 끊김: L=5.01 s(상한 5.0 s) → imu_propagate·HF TF 발행 중단(누적 3회)");
    EXPECT_EQ(hf_lag_gate::lagStillLine(15.04, 2000), "[HF-LAG] 밀림 문 닫힘 지속: L=15.0 s, 건너뛴 발행 누적 2000개");
    EXPECT_EQ(hf_lag_gate::lagRecoveredLine(4.49, 12.34, 2468, 9.27, false),
              "[HF-LAG] 밀림 복귀: L=4.49 s → 발행 재개(12.3 s 동안 중단, 건너뛴 발행 2468개, 그동안 최대 L=9.27 s)");
    EXPECT_EQ(hf_lag_gate::lagRecoveredLine(4.49, 12.34, 2468, 9.27, true),
              "[HF-LAG] 밀림 복귀: L=4.49 s → 발행 재개(12.3 s 동안 중단, 건너뛴 발행 2468개, 그동안 최대 L=9.27 s) "
              "(영상 문 닫힘 — 발행은 영상 복귀 뒤)");
}

TEST(HfLagLines, ImageRecoveredLineKeepsOldTextWhenLagOpen)
{
    // 옛 분석 도구(docking_pose_age_design_20261103/replay/analyze.py)가 '영상 복귀' 줄을 센다 — 밀림 문이 열려 있으면 한 글자도 바뀌면 안 된다.
    EXPECT_EQ(hf_lag_gate::imageRecoveredLine(3.44, 21, false),
              "[HF-GATE] 영상 복귀: 발행 재개(3.4 s 동안 중단, 건너뛴 발행 누적 21개)");
    EXPECT_EQ(hf_lag_gate::imageRecoveredLine(3.44, 21, true),
              "[HF-GATE] 영상 복귀: 발행 재개(3.4 s 동안 중단, 건너뛴 발행 누적 21개) (밀림 문 닫힘 — 발행은 아직)");
}

// ---- 그림자 문·60 s 창 ----

namespace
{
// 밀림 꼴: IMU 마다 dt 씩 늘고, 0.07 s 마다 해가 나와 목표(느린 삼각파)로 떨어진다. 꼭대기 period/2 지점 peak.
double TargetLag(double t, double period, double peak)
{
    const double ph = std::fmod(t, period) / period;  // 0..1
    return 0.2 + (peak - 0.2) * (ph < 0.5 ? ph * 2.0 : (1.0 - ph) * 2.0);
}

struct Series
{
    std::vector<double> t, lag;
};

Series MakeSeries(double t0, double dur, double dt, double period, double peak)
{
    Series s;
    double solve = t0;
    for (int i = 0; t0 + i * dt < t0 + dur; ++i)
    {
        const double t = t0 + i * dt;
        if (i % 14 == 0)
            solve = t - TargetLag(t - t0, period, peak);
        s.t.push_back(t);
        s.lag.push_back(t - solve);
    }
    return s;
}
}  // namespace

TEST(HfLagMonitor, ShadowsMatchPureGate)
{
    // 같은 L 열이면 그림자 셈(창 합)이 순수 Gate 를 직접 돌린 횟수·시간과 같아야 한다.
    const Series s = MakeSeries(500.0, 200.0, 0.005, 37.0, 7.0);
    Monitor      m;
    long         sh_n[hf_lag_gate::kNumShadow] = {};
    double       sh_s[hf_lag_gate::kNumShadow] = {};
    double       over2 = 0.0, over3 = 0.0, max_lag = -1.0;
    std::vector<std::pair<double, int>> ends;  // (끝난 표본 시각, 그림자)
    double       last_end = -1.0;
    int          windows  = 0;
    for (size_t i = 0; i < s.t.size(); ++i)
    {
        Monitor::Input in;
        in.t   = s.t[i];
        in.lag = s.lag[i];
        const Monitor::Output o = m.onSample(in);
        for (int k = 0; k < o.n_ends; ++k)
        {
            EXPECT_FALSE(o.ends[k].restart);
            EXPECT_GE(o.ends[k].shadow, hf_lag_gate::kFirstLoggedShadow) << "닫힘 줄은 그림자 4·5 만";
            ends.emplace_back(in.t, o.ends[k].shadow);
        }
        if (o.window_done)
        {
            ++windows;
            last_end = o.window.t_end;
            for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
            {
                sh_n[k] += o.window.sh_n[k];
                sh_s[k] += o.window.sh_s[k];
            }
            over2 += o.window.over2_s;
            over3 += o.window.over3_s;
            max_lag = std::max(max_lag, o.window.max_lag);
        }
    }
    ASSERT_EQ(windows, 3);

    // 기대값: 같은 규칙(오른쪽 끝)으로 Gate 를 직접 — 마지막 창 끝까지
    Gate   g[hf_lag_gate::kNumShadow] = {Gate(2.0), Gate(3.0), Gate(4.0), Gate(5.0)};
    long   en[hf_lag_gate::kNumShadow] = {};
    double es[hf_lag_gate::kNumShadow] = {};
    int    eopen[hf_lag_gate::kNumShadow] = {};
    double eo2 = 0.0, eo3 = 0.0, emax = -1.0;
    for (size_t i = 0; i < s.t.size() && s.t[i] <= last_end; ++i)
    {
        const double dt = i == 0 ? 0.0 : s.t[i] - s.t[i - 1];
        for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        {
            const Edge e = g[k].update(s.t[i], s.lag[i]);
            en[k] += e == Edge::kClosed;
            eopen[k] += e == Edge::kOpened;
            if (g[k].closed())
                es[k] += dt;
        }
        eo2 += s.lag[i] > 2.0 ? dt : 0.0;
        eo3 += s.lag[i] > 3.0 ? dt : 0.0;
        emax = std::max(emax, s.lag[i]);
    }
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
    {
        EXPECT_EQ(sh_n[k], en[k]) << "그림자 " << hf_lag_gate::kShadowMaxS[k];
        EXPECT_NEAR(sh_s[k], es[k], 1e-6) << "그림자 " << hf_lag_gate::kShadowMaxS[k];
        EXPECT_GT(en[k], 0) << "시험이 비지 않게 — 모든 그림자가 한 번 이상 닫혀야";
    }
    int got_ends[hf_lag_gate::kNumShadow] = {};
    for (const auto &e : ends)
        if (e.first <= last_end)
            ++got_ends[e.second];
    EXPECT_EQ(got_ends[2], eopen[2]);
    EXPECT_EQ(got_ends[3], eopen[3]);
    EXPECT_GT(eopen[3], 0);
    EXPECT_NEAR(over2, eo2, 1e-6);
    EXPECT_NEAR(over3, eo3, 1e-6);
    EXPECT_DOUBLE_EQ(max_lag, emax);
}

TEST(HfLagMonitor, ImageOverlapCountedSeparately)
{
    // 영상 문이 닫힌 초는 그림자 셈에서 빼지 않고 img 로 따로 센다
    Monitor m;
    Monitor::Output last;
    bool done = false;
    for (int i = 0; i <= 6100 && !done; ++i)  // 0 ~ 60 s, dt 0.01
    {
        Monitor::Input in;
        in.t       = 100.0 + i * 0.01;
        in.lag     = (i >= 1000 && i < 2000) ? 6.0 : 0.3;      // 10 s 동안 L 6 s
        in.img_cut = (i >= 1500 && i < 1800);                   // 그 가운데 3 s 는 영상도 끊김
        last       = m.onSample(in);
        done       = last.window_done;
    }
    ASSERT_TRUE(done);
    EXPECT_EQ(last.window.sh_n[3], 1);
    EXPECT_NEAR(last.window.sh_s[3], 10.0, 0.011);
    EXPECT_NEAR(last.window.img_s, 3.0, 0.011);
    EXPECT_NEAR(last.window.over3_s, 10.0, 0.011);
}

TEST(HfLagMonitor, BackwardTimeOpensNewWindow)
{
    Monitor m;
    int     windows = 0;
    Monitor::Input in;
    in.initializing = true;
    for (int i = 0; i < 3000; ++i)  // 30 s
    {
        in.t = 1000.0 + i * 0.01;
        windows += m.onSample(in).window_done;
    }
    ASSERT_EQ(windows, 0);
    // 창 시작(1000)보다 앞으로 되감기 → 새 창. 버린 30 s 는 찍지 않고, 새 창은 새 시작부터 60 s 를 센다.
    Monitor::Output o;
    int i = 0;
    for (; i <= 7000; ++i)
    {
        in.t = 990.0 + i * 0.01;
        o    = m.onSample(in);
        if (o.window_done)
            break;
    }
    ASSERT_TRUE(o.window_done);
    EXPECT_NEAR(o.window.t_end, 1050.0, 0.011);
    EXPECT_NEAR(o.window.init_s, 60.0, 0.011);
}

TEST(HfLagMonitor, InitialSecondsCountedWithoutLag)
{
    // INITIAL(해 없음) 동안에도 창은 돌고 줄이 나온다 — L 칸은 '-'
    Monitor m;
    Monitor::Output o;
    for (int i = 0; i <= 6100; ++i)
    {
        Monitor::Input in;
        in.t            = 50.0 + i * 0.01;
        in.initializing = true;
        in.resetting    = i < 200;
        o               = m.onSample(in);
        if (o.window_done)
            break;
    }
    ASSERT_TRUE(o.window_done);
    EXPECT_EQ(o.window.lag_n, 0);
    EXPECT_NEAR(o.window.init_s, 60.0, 0.011);
    EXPECT_NEAR(o.window.reset_s, 2.0, 0.011);
    const std::string line = hf_lag_gate::windowLine(o.window);
    EXPECT_NE(line.find("max=- over2=- over3=- sh2=- sh3=- sh4=- sh5=-"), std::string::npos) << line;
    EXPECT_NE(line.find("init=60.0 reset=2.0"), std::string::npos) << line;
}

TEST(HfLagMonitor, SampleGapGuard)
{
    // 음수·1 s 넘는 간격은 세지 않는다(시계 계단·역행)
    Monitor m;
    Monitor::Input in;
    in.lag = 6.0;
    double ts[] = {0.0, 0.5, 2.5, 3.0, 62.0, 62.5};
    Monitor::Output o;
    for (double t : ts)
    {
        in.t = 100.0 + t;
        o    = m.onSample(in);
    }
    // 0→0.5 (0.5 셈) 0.5→2.5 (2.0 버림) 2.5→3.0 (0.5 셈) 3.0→62.0 (버림, 이 표본에서 창 끝)
    ASSERT_FALSE(o.window_done);  // 마지막 62.5 는 새 창
    Monitor m2;
    for (int k = 0; k < 5; ++k)
    {
        in.t = 100.0 + ts[k];
        o    = m2.onSample(in);
    }
    ASSERT_TRUE(o.window_done);
    EXPECT_NEAR(o.window.over2_s, 1.0, 1e-9);
    EXPECT_NEAR(o.window.sh_s[3], 1.0, 1e-9);
}

TEST(HfLagMonitor, BackwardStepInsideWindowOpensNewWindow)
{
    // 창 안에서 1 s 뒤로 가면(창 시작보다는 뒤) 되짚는 구간을 두 번 세지 않게 새 창을 연다
    Monitor        m;
    Monitor::Input in;
    in.lag = 2.5;
    int i = 0;
    for (; i < 3000; ++i)  // 30 s
    {
        in.t = 1000.0 + i * 0.01;
        ASSERT_FALSE(m.onSample(in).window_done);
    }
    Monitor::Output o;
    for (int k = 0; k <= 7000; ++k)
    {
        in.t = 1029.0 + k * 0.01;  // 1029.99 → 1029.0 으로 되감김
        o    = m.onSample(in);
        if (o.window_done)
            break;
    }
    ASSERT_TRUE(o.window_done);
    EXPECT_NEAR(o.window.t_end, 1089.0, 0.011) << "새 창은 되감긴 시각부터 60 s";
    EXPECT_NEAR(o.window.over2_s, 60.0, 0.011) << "앞 30 s 와 되짚은 1 s 를 세지 않는다";
}

TEST(HfLagMonitor, NaNResetsShadowsWithRestartEnds)
{
    Monitor m;
    Monitor::Input in;
    for (int i = 0; i < 1000; ++i)  // L 6 s 로 5 s — 그림자 4개 모두 닫힘
    {
        in.t   = 10.0 + i * 0.005;
        in.lag = 6.0;
        EXPECT_EQ(m.onSample(in).n_ends, 0);
    }
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        ASSERT_TRUE(m.shadow(k).closed());
    in.t   = 19.0;  // 재시작을 부른 표본 — 시각이 4 s 뛰었다
    in.lag = kNaN;  // 재시작 요청·clearState 뒤 — L 없음
    const Monitor::Output o = m.onSample(in);
    ASSERT_EQ(o.n_ends, 2) << "줄은 그림자 4·5 만";
    EXPECT_EQ(o.ends[0].shadow, 2);
    EXPECT_EQ(o.ends[1].shadow, 3);
    for (int k = 0; k < 2; ++k)
    {
        EXPECT_TRUE(o.ends[k].restart);
        EXPECT_DOUBLE_EQ(o.ends[k].start_t, 10.0);
        EXPECT_NEAR(o.ends[k].len_s, 999 * 0.005, 1e-9) << "길이는 직전 정상 표본(14.995)까지";
        EXPECT_DOUBLE_EQ(o.ends[k].max_lag, 6.0);
    }
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        EXPECT_FALSE(m.shadow(k).closed());
    in.t = 19.005;
    EXPECT_EQ(m.onSample(in).n_ends, 0) << "NaN 이 이어져도 끝 줄은 한 번";
}
