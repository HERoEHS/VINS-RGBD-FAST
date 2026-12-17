// [SW1-2304] 충전 중 쉬기(rest pause) 순수 로직 시험 — 헤더 단독(ROS·Eigen 없음)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.4.md §2
#include <gtest/gtest.h>

#include <queue>
#include <utility>

#include "../src/utility/rest_pause.h"

using rest_pause::ImuStillWindow;
using rest_pause::LiftInfo;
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
    const auto r = rest_pause::decideRestPauseEntry(true, false, true, true, 1.0, true, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "initial");
}

TEST(RestPauseEntry, NoSeedRejected)
{
    const auto r = rest_pause::decideRestPauseEntry(true, true, false, false, 0.0, false, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "no_seed");
}

TEST(RestPauseEntry, StaleSeedRejected)
{
    const auto r = rest_pause::decideRestPauseEntry(true, true, true, true, 100.0, false, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "stale_seed");
}

TEST(RestPauseEntry, FreshCleanPoseAllowed)
{
    const auto r = rest_pause::decideRestPauseEntry(true, true, true, true, 10.0, false, 60.0);
    EXPECT_TRUE(r.allowed);
}

TEST(RestPauseEntry, AnchorAloneAllowed)
{
    // 정화 pose 가 없어도 앵커가 유효하면 허용
    const auto r = rest_pause::decideRestPauseEntry(true, true, true, false, 0.0, true, 60.0);
    EXPECT_TRUE(r.allowed);
    // 정화 pose 가 낡아도 앵커가 유효하면 허용
    const auto r2 = rest_pause::decideRestPauseEntry(true, true, true, true, 100.0, true, 60.0);
    EXPECT_TRUE(r2.allowed);
}

TEST(RestPauseEntry, SeedOffRejectedFirst)
{
    // 시드 계승이 꺼져 있으면 다른 조건(initial 등)보다 먼저 seed_off 로 거부
    const auto r = rest_pause::decideRestPauseEntry(false, false, true, true, 1.0, true, 60.0);
    EXPECT_FALSE(r.allowed);
    EXPECT_STREQ(r.reason, "seed_off");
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

TEST(ImuStillWindow, TooFewSamplesNotStillEvenIfWindowCovered)
{
    ImuStillWindow w;  // min_samples 기본 20
    // 0.05 s 간격 0~0.5 s 표본 11개 — 공백 비우기(0.1 s)가 안 일어나고 창(0.5 s)을 덮지만 표본이 모자라 거짓
    for (int i = 0; i <= 10; ++i)
        addImu(w, 0.05 * i, 9.8, 0.0);
    EXPECT_EQ(w.size(), 11u);
    EXPECT_FALSE(w.still());
    // min_samples 를 11 이하로 낮추면 같은 표본으로 참
    ImuStillWindow::Params p;
    p.min_samples = 11;
    w.setParams(p);
    EXPECT_TRUE(w.still());
}

// ── ⑤ 들림 정보 ─────────────────────────────────────────────────────────────
TEST(LiftInfoJson, ParsesThreeStatesWithAndWithoutSpaces)
{
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\":\"GROUNDED\"}"), LiftInfo::kGrounded);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\":\"LIFTED\"}"), LiftInfo::kLifted);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\": \"SETTLING\"}"), LiftInfo::kSettling);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{ \"session\": \"x\", \"state\" : \"LIFTED\" }"),
              LiftInfo::kLifted);
}

TEST(LiftInfoJson, MissingKeyOrBrokenTextIsUnknown)
{
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"foo\":\"GROUNDED\"}"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\":\"BOGUS\"}"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\": 1}"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\":"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\": \"LIFTED"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson("not json"), LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson(""), LiftInfo::kUnknown);
}

TEST(LiftInfoJson, JudgingFalseIsUnknownJudgingTrueKeepsState)
{
    EXPECT_EQ(rest_pause::LiftInfoFromJson(
                  "{\"state\":\"LIFTED\",\"judging\":false}"),
              LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson(
                  "{ \"judging\" : false , \"state\" : \"SETTLING\" }"),
              LiftInfo::kUnknown);
    EXPECT_EQ(rest_pause::LiftInfoFromJson(
                  "{\"state\":\"LIFTED\",\"judging\":true}"),
              LiftInfo::kLifted);
    EXPECT_EQ(rest_pause::LiftInfoFromJson(
                  "{\"judging\": true,\"state\":\"GROUNDED\"}"),
              LiftInfo::kGrounded);
    // judging 키가 없으면 지금처럼 state 를 읽는다
    EXPECT_EQ(rest_pause::LiftInfoFromJson("{\"state\":\"LIFTED\"}"), LiftInfo::kLifted);
}

TEST(LiftHoldsStrict, OnlyFreshLiftedOrSettling)
{
    EXPECT_TRUE(rest_pause::LiftHoldsStrict(LiftInfo::kLifted, true, 1.0, 3.0));
    EXPECT_TRUE(rest_pause::LiftHoldsStrict(LiftInfo::kSettling, true, 3.0, 3.0));
    EXPECT_FALSE(rest_pause::LiftHoldsStrict(LiftInfo::kGrounded, true, 1.0, 3.0));
    EXPECT_FALSE(rest_pause::LiftHoldsStrict(LiftInfo::kUnknown, true, 1.0, 3.0));
    EXPECT_FALSE(rest_pause::LiftHoldsStrict(LiftInfo::kLifted, true, 3.01, 3.0));
    EXPECT_FALSE(rest_pause::LiftHoldsStrict(LiftInfo::kLifted, false, 0.0, 3.0));
    EXPECT_FALSE(rest_pause::LiftHoldsStrict(LiftInfo::kSettling, false, 1.0, 3.0));
}

// ── ⑤-b 엄격 문지기 입력 판정 ─────────────────────────────────────────────────
TEST(DecideStrictGateInput, TruthTable)
{
    using rest_pause::DecideStrictGateInput;
    using rest_pause::StrictGateInput;
    // 엄격 꺼짐이면 아무것도 안 바뀜 — imu_still 그대로, 시계·보류 없음
    StrictGateInput r = DecideStrictGateInput(false, true, 1.0, 60.0, true);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.restart_clock);
    EXPECT_TRUE(r.imu_still_for_gate);
    EXPECT_FALSE(r.cap_reached);
    r = DecideStrictGateInput(false, true, 100.0, 60.0, false);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.restart_clock);
    EXPECT_FALSE(r.imu_still_for_gate);
    EXPECT_FALSE(r.cap_reached);

    // 신선 들림이면 보류 — 시계 다시 시작, 게이트에는 imu_still=false
    r = DecideStrictGateInput(true, true, 5.0, 60.0, true);
    EXPECT_TRUE(r.lift_hold);
    EXPECT_TRUE(r.restart_clock);
    EXPECT_FALSE(r.imu_still_for_gate);
    EXPECT_FALSE(r.cap_reached);

    // 상한과 같으면 아직 보류(since > hold_max 만 상한)
    r = DecideStrictGateInput(true, true, 60.0, 60.0, true);
    EXPECT_TRUE(r.lift_hold);
    EXPECT_TRUE(r.restart_clock);
    EXPECT_FALSE(r.cap_reached);

    // 상한 넘으면 보류 풀림 — imu_still 그대로 통과
    r = DecideStrictGateInput(true, true, 60.01, 60.0, true);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.restart_clock);
    EXPECT_TRUE(r.imu_still_for_gate);
    EXPECT_TRUE(r.cap_reached);
    r = DecideStrictGateInput(true, true, 61.0, 60.0, false);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.restart_clock);
    EXPECT_FALSE(r.imu_still_for_gate);
    EXPECT_TRUE(r.cap_reached);

    // 들림이 아니거나 오래되면 보류 없음, imu_still 그대로
    r = DecideStrictGateInput(true, false, 5.0, 60.0, true);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.restart_clock);
    EXPECT_TRUE(r.imu_still_for_gate);
    EXPECT_FALSE(r.cap_reached);
    r = DecideStrictGateInput(true, false, 5.0, 60.0, false);
    EXPECT_FALSE(r.lift_hold);
    EXPECT_FALSE(r.imu_still_for_gate);
}

// ── ⑥ 프레임 처리 판정 ───────────────────────────────────────────────────────
TEST(DecideRestFrame, TruthTable)
{
    using rest_pause::DecideRestFrame;
    using rest_pause::RestFrameAction;
    // paused=true: want=true -> kDrop, want=false -> kWake (재시도 깃발 무관)
    EXPECT_EQ(DecideRestFrame(true, true, true), RestFrameAction::kDrop);
    EXPECT_EQ(DecideRestFrame(true, true, false), RestFrameAction::kDrop);
    EXPECT_EQ(DecideRestFrame(true, false, true), RestFrameAction::kWake);
    EXPECT_EQ(DecideRestFrame(true, false, false), RestFrameAction::kWake);
    // paused=false: want=true 는 시도 가능할 때만 kTryEnter
    EXPECT_EQ(DecideRestFrame(false, true, true), RestFrameAction::kTryEnter);
    EXPECT_EQ(DecideRestFrame(false, true, false), RestFrameAction::kNormal);
    EXPECT_EQ(DecideRestFrame(false, false, true), RestFrameAction::kNormal);
    EXPECT_EQ(DecideRestFrame(false, false, false), RestFrameAction::kNormal);
}

// ── ⑦ 거부 로그 스로틀 ───────────────────────────────────────────────────────
TEST(ShouldLogReject, FirstRejectLogs)
{
    EXPECT_TRUE(rest_pause::ShouldLogReject("initial", "", 100.0, 0.0));
}

TEST(ShouldLogReject, SameReasonThrottledWithin60s)
{
    EXPECT_FALSE(rest_pause::ShouldLogReject("initial", "initial", 159.9, 100.0));
}

TEST(ShouldLogReject, SameReasonLogsAfter60s)
{
    EXPECT_TRUE(rest_pause::ShouldLogReject("initial", "initial", 160.0, 100.0));
}

TEST(ShouldLogReject, ChangedReasonLogsImmediately)
{
    EXPECT_TRUE(rest_pause::ShouldLogReject("no_seed", "initial", 101.0, 100.0));
}

// [SW1-2304] 긴 공백 뒤 옛 경계 표본 + 새 표본 몇 개로 정지(참)가 나오면 안 된다
TEST(ImuStillWindow, GapClearsWindowSoOldBoundaryDoesNotCover)
{
    rest_pause::ImuStillWindow w;
    for (int i = 0; i <= 200; ++i)  // 0~1 s, 200 Hz 정지 → 참
        w.add(i * 0.005, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0);
    EXPECT_TRUE(w.still());
    for (int i = 0; i < 25; ++i)  // 5 s 공백 뒤 0.12 s 분량만 → 창(0.5 s)을 못 덮었으니 거짓
        w.add(6.0 + i * 0.005, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0);
    EXPECT_FALSE(w.still());
    for (int i = 25; i <= 120; ++i)  // 공백 뒤로 0.6 s 채우면 다시 참
        w.add(6.0 + i * 0.005, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0);
    EXPECT_TRUE(w.still());
    w.add(5.0, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0);  // 시각 역행 → 비움
    EXPECT_EQ(w.size(), 1u);
    EXPECT_FALSE(w.still());
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
