// [SW1-2304] 충전 중 쉬기(rest pause) 순수 로직 시험 — 헤더 단독(ROS·Eigen 없음)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.3.md §2
#include <gtest/gtest.h>

#include <queue>
#include <utility>

#include "../src/utility/rest_pause.h"

using rest_pause::ImuStillWindow;
using rest_pause::RestPauseDecider;

namespace
{
// 간단한 표본 생성 — acc/gyr 은 성분 지정
void addImu(ImuStillWindow &w, double t, double az, double gz)
{
    w.add(t, 0.0, 0.0, az, 0.0, 0.0, gz);
}
}  // namespace

// ── ① RestPauseDecider ─────────────────────────────────────────────────────
TEST(RestPauseDecider, NeverReceivedIsFalse)
{
    RestPauseDecider d;
    for (int i = 0; i < 50; ++i)
        EXPECT_FALSE(d.update(0.2 * i, false, false, 0.0));
    d.reset();
    EXPECT_FALSE(d.update(0.0, true, false, 0.0));
}

TEST(RestPauseDecider, HoldTwoSecondsBeforeTrue)
{
    RestPauseDecider d;
    // 0.25 s 마다 rest 수신(마지막 수신 시각 = 지금)
    for (int i = 0; i <= 8; ++i)
    {
        const double t = 0.25 * i;
        const bool   w = d.update(t, true, true, t);
        if (t < 2.0)
            EXPECT_FALSE(w) << "t=" << t;
        else
            EXPECT_TRUE(w) << "t=" << t;
    }
}

TEST(RestPauseDecider, AwakeResetsImmediately)
{
    RestPauseDecider d;
    for (int i = 0; i <= 10; ++i)
        d.update(0.25 * i, true, true, 0.25 * i);
    ASSERT_TRUE(d.wantPause());
    EXPECT_FALSE(d.update(3.0, false, true, 3.0));
    EXPECT_FALSE(d.wantPause());
    EXPECT_TRUE(d.lastExitWasAwake());
    // 다시 rest 여도 2 s 를 새로 채워야 한다
    EXPECT_FALSE(d.update(3.5, true, true, 3.5));
    EXPECT_FALSE(d.update(5.25, true, true, 5.25));
    EXPECT_TRUE(d.update(5.5, true, true, 5.5));
}

TEST(RestPauseDecider, StaleSignalResetsImmediately)
{
    RestPauseDecider d;
    for (int i = 0; i <= 10; ++i)
        d.update(0.25 * i, true, true, 0.25 * i);
    ASSERT_TRUE(d.wantPause());
    // 마지막 수신(2.5)에서 2 s 가 넘게 지나면 끊김
    EXPECT_FALSE(d.update(5.0, true, true, 2.5));
    EXPECT_FALSE(d.wantPause());
    EXPECT_FALSE(d.lastExitWasAwake());
    // 새 rest 가 오면 다시 2 s 연속부터
    EXPECT_FALSE(d.update(5.5, true, true, 5.5));
    EXPECT_FALSE(d.update(7.0, true, true, 7.0));
    EXPECT_TRUE(d.update(7.5, true, true, 7.5));
}

TEST(RestPauseDecider, AlternatingRestAwakeNeverPauses)
{
    RestPauseDecider d;
    for (int i = 0; i < 200; ++i)
    {
        const double t = 0.1 * i;
        const bool   w = d.update(t, (i % 2) == 0, true, t);
        EXPECT_FALSE(w) << "t=" << t;
    }
}

// ── ② 들어가기 판정 ─────────────────────────────────────────────────────────
TEST(RestPauseEntry, InitialRejected)
{
    const auto r = rest_pause::decideRestPauseEntry(false, true, true, 1.0, true, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "initial");
}

TEST(RestPauseEntry, NoSeedRejected)
{
    const auto r = rest_pause::decideRestPauseEntry(true, false, false, 0.0, false, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "no_seed");
}

TEST(RestPauseEntry, StaleSeedRejected)
{
    const auto r = rest_pause::decideRestPauseEntry(true, true, true, 100.0, false, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "stale_seed");
}

TEST(RestPauseEntry, FreshCleanPoseAllowed)
{
    const auto r = rest_pause::decideRestPauseEntry(true, true, true, 10.0, false, 60.0);
    EXPECT_TRUE(r.allowed);
}

TEST(RestPauseEntry, AnchorAloneAllowed)
{
    // 정화 pose 가 없어도 앵커가 유효하면 허용
    const auto r = rest_pause::decideRestPauseEntry(true, true, false, 0.0, true, 60.0);
    EXPECT_TRUE(r.allowed);
    // 정화 pose 가 낡아도 앵커가 유효하면 허용
    const auto r2 = rest_pause::decideRestPauseEntry(true, true, true, 100.0, true, 60.0);
    EXPECT_TRUE(r2.allowed);
}

// ── ③ TrimOlderThan ─────────────────────────────────────────────────────────
TEST(RestPauseTrim, EmptyQueueIsNoop)
{
    std::queue<std::pair<double, int>> q;
    rest_pause::TrimOlderThan(q, 5.0);
    EXPECT_TRUE(q.empty());
}

TEST(RestPauseTrim, KeepsBoundaryAndNewer)
{
    std::queue<std::pair<double, int>> q;
    q.push({1.0, 1});
    q.push({2.0, 2});
    q.push({3.0, 3});
    rest_pause::TrimOlderThan(q, 2.0);
    ASSERT_EQ(q.size(), 2u);
    EXPECT_DOUBLE_EQ(q.front().first, 2.0);  // 경계는 남긴다
    EXPECT_EQ(q.front().second, 2);
    q.pop();
    EXPECT_DOUBLE_EQ(q.front().first, 3.0);
}

TEST(RestPauseTrim, AllOlderEmpties)
{
    std::queue<std::pair<double, int>> q;
    q.push({1.0, 1});
    q.push({2.0, 2});
    rest_pause::TrimOlderThan(q, 5.0);
    EXPECT_TRUE(q.empty());
}

TEST(RestPauseTrim, AllNewerUnchanged)
{
    std::queue<std::pair<double, int>> q;
    q.push({2.0, 1});
    q.push({3.0, 2});
    rest_pause::TrimOlderThan(q, 0.0);
    EXPECT_EQ(q.size(), 2u);
}

// ── ④ ImuStillWindow ─────────────────────────────────────────────────────────
TEST(ImuStillWindow, StillAfterCoveringWindow)
{
    ImuStillWindow w;
    // 0 ~ 0.5 s, 5 ms 간격: 처음엔 창을 덜 덮어 거짓
    for (int i = 0; i <= 100; ++i)
        addImu(w, 0.005 * i, 9.8, 0.0);
    EXPECT_TRUE(w.still());
    ImuStillWindow w2;
    for (int i = 0; i <= 20; ++i)
        addImu(w2, 0.005 * i, 9.8, 0.0);  // 0.10 s 만
    EXPECT_FALSE(w2.still()) << "창(0.5 s)을 다 덮지 않으면 거짓";
}

TEST(ImuStillWindow, ShakingAccNotStill)
{
    ImuStillWindow w;
    // 가속도 노름 표준편차 0.3 (문턱 0.15 초과)
    for (int i = 0; i <= 200; ++i)
        addImu(w, 0.0025 * i, 9.8 + ((i % 2) ? 0.3 : -0.3), 0.0);
    EXPECT_FALSE(w.still());
}

TEST(ImuStillWindow, RotatingNotStill)
{
    ImuStillWindow w;
    // 자이로 노름 0.1 rad/s (문턱 0.05 초과)
    for (int i = 0; i <= 200; ++i)
        addImu(w, 0.0025 * i, 9.8, 0.1);
    EXPECT_FALSE(w.still());
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
