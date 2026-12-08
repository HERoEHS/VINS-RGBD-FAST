// [SW1-2155 E-2] 밀림 문 연결부 — hf_lag_max_s 읽기(키 없음·저장소 값·1.0 미만·시작 줄)와 실물 Estimator::inputIMU 배선:
//   Headers·updateLatestStates 로 '밀린 상태'를 만들어 문이 발행만 멈추는지, 끄면 옛 길과 같은지, clearState·영상 문과의 겹침,
//   영상 문 줄 옛 글자, 60 s 줄·그림자 닫힘 줄이 순수 Monitor 와 같은 입력으로 셈되는지.
#include <gtest/gtest.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

#include "scoped_temp_dir.h"
#include "../src/estimator/estimator.h"
#include "../src/utility/hf_lag_gate.h"
#include "../src/utility/parameters.h"
#include "../src/utility/visualization.h"

namespace
{

const std::string kVinsRoot = VINS_SOURCE_ROOT;  // CMake 가 주입 (VINS-RGBD-FAST 루트)
const std::string kVioYaml  = kVinsRoot + "/config/elp_stereo_edie/vio_edie.yaml";
const char       *kKey      = "hf_lag_max_s:";

std::unique_ptr<vins_test::ScopedTempDir> g_tmp;  // main 이 만들고 지운다

struct LogLine
{
    std::string name;
    int         severity;
    std::string text;
};
std::mutex           g_log_mutex;
std::vector<LogLine> g_logs;

void CaptureLog(const rcutils_log_location_t *, int severity, const char *name, rcutils_time_point_value_t,
                const char *format, va_list *args)
{
    char    buf[4096];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_logs.push_back(LogLine{name ? name : "", severity, buf});
}

void ClearLogs()
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_logs.clear();
}

// 글자 prefix 로 시작하는 줄들
std::vector<std::string> LinesStartingWith(const std::string &prefix)
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    std::vector<std::string>    out;
    for (const LogLine &l : g_logs)
        if (l.text.rfind(prefix, 0) == 0)
            out.push_back(l.text);
    return out;
}

const LogLine *FirstLog(const std::string &prefix)
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    for (const LogLine &l : g_logs)
        if (l.text.rfind(prefix, 0) == 0)
            return &l;
    return nullptr;
}

// 배포 yaml 에서 키 줄을 지운 사본을 만들고, value 가 있으면 그 값으로 다시 붙인다.
std::string ConfigWith(const std::string &name, const std::string &value)
{
    std::ifstream      in(kVioYaml);
    std::ostringstream out;
    std::string        line;
    while (std::getline(in, line))
        if (line.rfind(kKey, 0) != 0)
            out << line << "\n";
    if (!value.empty())
        out << kKey << " " << value << "\n";
    const std::string path = g_tmp->path() + name;
    std::ofstream(path) << out.str();
    return path;
}

void ReadConfig(const std::string &config_file)
{
    // readParameters 는 전역에 쌓는다 — 시험마다 비우고 다시 읽는다. 앞 값이 남아 통과하지 않게 일부러 어긋난 값을 넣어 둔다.
    RIC.clear();
    TIC.clear();
    HF_LAG_MAX_S = 123.0;
    ClearLogs();
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({rclcpp::Parameter("config_file", config_file),
                              rclcpp::Parameter("vins_folder", kVinsRoot + "/"),
                              rclcpp::Parameter("extrinsic_file", ""),
                              rclcpp::Parameter("camera_calib_file", ""),
                              rclcpp::Parameter("camera_calib_from_robot", false),
                              rclcpp::Parameter("camera_calib_default_file", "")});
    auto node = std::make_shared<rclcpp::Node>("vins_hf_lag_param_test", opts);
    readParameters(node.get());
}

// ---- 배선 시험 공통: 노드·구독·Estimator 조작 ----

struct Received
{
    double stamp;
    double px, py, pz, qx, qy, qz, qw;
    bool operator==(const Received &o) const
    {
        return stamp == o.stamp && px == o.px && py == o.py && pz == o.pz && qx == o.qx && qy == o.qy && qz == o.qz &&
               qw == o.qw;
    }
};

rclcpp::Node::SharedPtr                                       g_node;
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      g_sub;
std::vector<Received>                                         g_rx;

void SetUpPubSub()
{
    if (g_node)
        return;
    g_node = std::make_shared<rclcpp::Node>("vins_hf_lag_wiring_test");
    registerPub(g_node.get());
    g_sub = g_node->create_subscription<nav_msgs::msg::Odometry>(
        "/vins_estimator/imu_propagate", 100,
        [](nav_msgs::msg::Odometry::ConstSharedPtr m)
        {
            const auto &p = m->pose.pose.position;
            const auto &q = m->pose.pose.orientation;
            g_rx.push_back(Received{rclcpp::Time(m->header.stamp).seconds(), p.x, p.y, p.z, q.x, q.y, q.z, q.w});
        });
}

void SpinFor(std::chrono::milliseconds d)
{
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end)
    {
        rclcpp::spin_some(g_node);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

// 앞 시험·앞 단계가 낸 메시지가 늦게 도착할 수 있다(DDS 뒷줄, nice 19). 새 메시지가 300 ms 동안 안 올 때까지 돌린다.
void DrainQuiet()
{
    size_t     n        = g_rx.size();
    auto       quiet    = std::chrono::steady_clock::now();
    const auto deadline = quiet + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() - quiet < std::chrono::milliseconds(300) &&
           std::chrono::steady_clock::now() < deadline)
    {
        rclcpp::spin_some(g_node);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (g_rx.size() != n)
        {
            n     = g_rx.size();
            quiet = std::chrono::steady_clock::now();
        }
    }
}

// 도장이 [t_from, t_from + 100 s) 인 받은 메시지 수 — 늦게 온 앞 단계 메시지(더 이른 도장)도, 같은 도메인에 우연히 있는
//   다른 VINS(재생 등, 도장이 bag 시각 ~1.7e9)의 메시지도 세지 않는다. 시험 시각은 모두 200~1200 s 대다.
size_t CountSince(double t_from)
{
    size_t n = 0;
    for (const Received &r : g_rx)
        n += r.stamp >= t_from - 1e-6 && r.stamp < t_from + 100.0;
    return n;
}

const Vector3d kAcc(0.1, 0.0, 9.8);
const Vector3d kGyr(0.0, 0.0, 0.01);

// 마지막 해의 프레임 시각을 solve 로 — 실제 백엔드처럼 Headers 를 두고 updateLatestStates 를 부른다.
//   쌓인 imu_buf 는 먼저 비운다(시험엔 소비하는 백엔드가 없어 계속 쌓이고, updateLatestStates 가 전부 재적분한다).
void SolveAt(Estimator &est, double solve)
{
    while (!est.imu_buf.empty())
        est.imu_buf.pop();
    est.Headers[est.frame_count] = solve - est.td;
    est.updateLatestStates();
}

// 밀림을 lag 로 고정한 채 n 개 넣는다(넣기 전마다 해 시각을 t − lag 로).
void FeedLagged(Estimator &est, double &t, int n, double lag)
{
    for (int i = 0; i < n; ++i, t += 0.005)
    {
        SolveAt(est, t - lag);
        est.inputIMU(t, kAcc, kGyr);
    }
}

// 밀림 lag 로 하나씩 넣으며 발행이 살아 있는지 — 구독 연결(디스커버리)을 기다리는 동안 언젠가 받는다.
bool FeedLaggedUntilReceived(Estimator &est, double &t, double lag)
{
    const double t_from = t;
    for (int i = 0; i < 1000 && CountSince(t_from) == 0; ++i)
    {
        FeedLagged(est, t, 1, lag);
        SpinFor(std::chrono::milliseconds(10));
    }
    return CountSince(t_from) > 0;
}

void MakeRunning(Estimator &est)
{
    est.setParameter();
    est.solver_flag = Estimator::NON_LINEAR;
    est.last_image_arrival_.store(hf_image_gate::kNoImageYet);  // 영상 문은 열린 채로(아직 못 받음 = 막지 않음)
}

}  // namespace

// ---- 파라미터 ----

TEST(HfLagParam, MissingKeyIsZero)
{
    ReadConfig(ConfigWith("no_key.yaml", ""));
    EXPECT_DOUBLE_EQ(HF_LAG_MAX_S, 0.0);
    const LogLine *l = FirstLog("HF_LAG_MAX_S: ");
    ASSERT_NE(l, nullptr);
    EXPECT_EQ(l->text.rfind("HF_LAG_MAX_S: 0.00 (0 = 끔", 0), 0u) << l->text;
}

TEST(HfLagParam, DeployedYamlIsFive)
{
    // 저장소 값 — 12-08 4호기 자동 모드 1분 기록을 보고 5.0 으로 켬(DESIGN §5). 바꾸면 이 시험도 함께 바꾼다.
    ReadConfig(kVioYaml);
    EXPECT_DOUBLE_EQ(HF_LAG_MAX_S, 5.0);
    EXPECT_EQ(FirstLog("hf_lag_max_s("), nullptr) << "5.0 은 1.0 이상이라 경고 없음";
}

TEST(HfLagParam, BelowOneIsOffWithWarning)
{
    for (const char *v : {"0.5", "0.99", "-2.0"})
    {
        ReadConfig(ConfigWith("below_one.yaml", v));
        EXPECT_DOUBLE_EQ(HF_LAG_MAX_S, 0.0) << v;
        const LogLine *w = FirstLog("hf_lag_max_s(");
        ASSERT_NE(w, nullptr) << v;
        EXPECT_EQ(w->severity, RCUTILS_LOG_SEVERITY_WARN) << v;
        EXPECT_NE(w->text.find("끔으로 처리"), std::string::npos) << w->text;
    }
}

TEST(HfLagParam, ValueKept)
{
    ReadConfig(ConfigWith("five.yaml", "5.0"));
    EXPECT_DOUBLE_EQ(HF_LAG_MAX_S, 5.0);
    const LogLine *l = FirstLog("HF_LAG_MAX_S: ");
    ASSERT_NE(l, nullptr);
    EXPECT_EQ(l->text.rfind("HF_LAG_MAX_S: 5.00 ", 0), 0u) << l->text;
}

// ---- 배선 ----

TEST(HfLagWiring, GateOnBlocksWhileLaggedAndResumes)
{
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 5.0;
    Estimator est;
    MakeRunning(est);
    double t = 200.0;

    ASSERT_TRUE(FeedLaggedUntilReceived(est, t, 0.3)) << "밀림 0.3 s: 발행돼야 한다";
    EXPECT_FALSE(est.hf_lag_.closed());

    // 밀림 6 s > 5 s → 발행 0, predict 는 계속
    ClearLogs();
    FeedLagged(est, t, 1, 6.0);
    ASSERT_TRUE(est.hf_lag_.closed());
    double t_from = t;
    const double   time_before = est.latest_time;
    FeedLagged(est, t, 20, 6.0);
    DrainQuiet();
    EXPECT_EQ(CountSince(t_from), 0u) << "밀린 동안 imu_propagate 가 나가면 안 된다";
    EXPECT_GT(est.latest_time, time_before) << "predict 는 계속 돌아야 한다";
    EXPECT_EQ(est.hf_lag_.blockedThis(), 21);
    EXPECT_EQ(est.hf_lag_.cutCount(), 1);
    const std::vector<std::string> cut = LinesStartingWith("[HF-LAG] 밀림 끊김: ");
    ASSERT_EQ(cut.size(), 1u);
    EXPECT_EQ(cut[0], "[HF-LAG] 밀림 끊김: L=6.00 s(상한 5.0 s) → imu_propagate·HF TF 발행 중단(누적 1회)");

    // 문턱 아래지만 복귀선(4.5) 위 → 닫힌 채
    t_from = t;
    FeedLagged(est, t, 10, 4.7);
    DrainQuiet();
    EXPECT_EQ(CountSince(t_from), 0u);
    EXPECT_TRUE(est.hf_lag_.closed());

    // L ≤ 4.5 → 재개 + 복귀 줄 + 닫힘 줄(끝=복귀)
    ClearLogs();
    EXPECT_TRUE(FeedLaggedUntilReceived(est, t, 4.4)) << "복귀: 발행이 재개돼야 한다";
    EXPECT_FALSE(est.hf_lag_.closed());
    const std::vector<std::string> rec = LinesStartingWith("[HF-LAG] 밀림 복귀: L=4.40 s → 발행 재개(");
    ASSERT_EQ(rec.size(), 1u);
    EXPECT_NE(rec[0].find("건너뛴 발행 31개, 그동안 최대 L=6.00 s)"), std::string::npos) << rec[0];
    EXPECT_EQ(rec[0].find("영상 문 닫힘"), std::string::npos) << rec[0];
    const std::vector<std::string> end = LinesStartingWith("[HF-LAG] 닫힘 문 ");
    ASSERT_EQ(end.size(), 1u);
    EXPECT_NE(end[0].find(" 최대=6.00 끝=복귀"), std::string::npos) << end[0];
}

TEST(HfLagWiring, SolveTimeIsFrameTimeNotReintegratedTime)
{
    // L 의 기준은 해의 프레임 시각(Headers + td)이지, 재적분으로 IMU 끝까지 앞당겨진 latest_time 이 아니다.
    //   다른 배선 시험은 SolveAt 이 IMU 버퍼를 비우고 부르므로 둘이 늘 같다 — 여기선 버퍼를 T 까지 남겨 실제로 재적분시킨다.
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 2.0;
    Estimator est;
    MakeRunning(est);
    double t = 1300.0;
    ASSERT_TRUE(FeedLaggedUntilReceived(est, t, 0.3));

    // 백엔드가 아직 소비하지 않은 IMU 표본이 T 까지 쌓여 있고, 해는 T − 3 s 프레임에서 나온 상태
    while (!est.imu_buf.empty())
        est.imu_buf.pop();
    const double base = t + 0.5;
    double       T    = base;
    for (int i = 0; i <= 600; ++i)
    {
        T = base + i * 0.005;
        est.imu_buf.push(std::make_pair(T, std::make_pair(kAcc, kGyr)));
    }
    est.Headers[est.frame_count] = T - 3.0 - est.td;
    est.updateLatestStates();
    EXPECT_NEAR(est.latest_solve_time_, T - 3.0, 1e-9) << "기준 = 해의 프레임 시각";
    EXPECT_DOUBLE_EQ(est.latest_time, T) << "latest_time 은 재적분으로 IMU 끝까지 앞당겨져야 한다(시험 전제)";

    // 다음 IMU 표본: L = 3.005 s > 2.0 → 닫히고 imu_propagate 가 안 나간다
    ClearLogs();
    const double t_next = T + 0.005;
    est.inputIMU(t_next, kAcc, kGyr);
    EXPECT_TRUE(est.hf_lag_.closed());
    const std::vector<std::string> cut = LinesStartingWith("[HF-LAG] 밀림 끊김: L=3.0");  // L = 3.005
    ASSERT_EQ(cut.size(), 1u);
    EXPECT_NE(cut[0].find(" s(상한 2.0 s)"), std::string::npos) << cut[0];
    DrainQuiet();
    EXPECT_EQ(CountSince(t_next), 0u) << "밀린 해의 고빈도 값이 나가면 안 된다";
}

TEST(HfLagWiring, ResetRequestJumpForwardDoesNotClose)
{
    // IMU 시각이 앞으로 4.5 s 뛴 표본은 재시작 요청을 세운 뒤에도 inputIMU 로 온다(estimator_nodelet.cpp imu_callback).
    //   그 표본의 L(약 4.8 s)은 엉터리 — 재시작 요청 중 = L 없음이라 진짜 문·그림자 모두 닫지 않는다.
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 2.0;
    Estimator est;
    MakeRunning(est);
    double t = 1400.0;
    FeedLagged(est, t, 200, 0.3);
    ClearLogs();
    est.reset_request_ = true;  // restartEstimatorOnGap 이 세운 상태
    est.inputIMU(t + 4.5, kAcc, kGyr);
    est.inputIMU(t + 4.505, kAcc, kGyr);
    est.reset_request_ = false;
    EXPECT_FALSE(est.hf_lag_.closed());
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        EXPECT_FALSE(est.hf_lag_mon_.shadow(k).closed()) << hf_lag_gate::kShadowMaxS[k];
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림").size(), 0u);
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 닫힘").size(), 0u);
}

TEST(HfLagWiring, ResetRequestJumpBackwardWhileClosed)
{
    // 닫힌 채 시각이 뒤로 5 s 뛴 표본(재시작 요청과 함께) → '끝=재시작'(길이는 직전 정상 표본까지, 음수 없음), "발행 재개" 줄 없음
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 5.0;
    Estimator est;
    MakeRunning(est);
    double t = 1500.0;
    FeedLagged(est, t, 200, 6.0);  // 1500.000 ~ 1500.995 닫힘
    ASSERT_TRUE(est.hf_lag_.closed());
    ClearLogs();
    est.reset_request_ = true;
    est.inputIMU(t - 5.0, kAcc, kGyr);
    est.reset_request_ = false;
    EXPECT_FALSE(est.hf_lag_.closed());
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림 복귀").size(), 0u) << "재시작은 복귀가 아니다";
    const std::vector<std::string> ends = LinesStartingWith("[HF-LAG] 닫힘 ");
    ASSERT_EQ(ends.size(), 3u) << "문·그림자4·그림자5";
    for (const std::string &e : ends)
    {
        std::smatch mm;
        ASSERT_TRUE(std::regex_search(e, mm, std::regex(" t=1500\\.000 길이=(-?[0-9.]+) "))) << e;
        EXPECT_NEAR(std::stod(mm[1].str()), 0.995, 0.006) << e;  // 직전 정상 표본 1500.995 − 시작 1500.000
        EXPECT_NE(e.find(" 끝=재시작"), std::string::npos) << e;
    }
}

TEST(HfLagWiring, GateOffMatchesUngatedPath)
{
    // 문 끔(0): 밀림이 아무리 커도 수신 수·값이 '밀림을 모르는 길'(해 시각 NaN = 예전 코드처럼 문이 아무것도 안 함)과 같다.
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 0.0;
    {
        Estimator warm;  // 구독 연결 먼저
        MakeRunning(warm);
        double t = 50.0;
        ASSERT_TRUE(FeedLaggedUntilReceived(warm, t, 0.3));
        SpinFor(std::chrono::milliseconds(200));
    }
    const auto run = [](double lag_or_nan) -> std::vector<Received>
    {
        Estimator est;
        MakeRunning(est);
        const double t0 = 300.0;
        SolveAt(est, t0 - (std::isnan(lag_or_nan) ? 0.0 : lag_or_nan));
        if (std::isnan(lag_or_nan))
        {
            std::lock_guard<std::mutex> lk(est.m_propagate);
            est.latest_solve_time_ = std::numeric_limits<double>::quiet_NaN();
        }
        DrainQuiet();  // 앞 실행(같은 도장)의 늦은 메시지를 다 받은 뒤 비운다
        g_rx.clear();
        for (int i = 0; i < 40; ++i)
        {
            const size_t before = g_rx.size();
            est.inputIMU(t0 + i * 0.005, kAcc, kGyr);
            for (int k = 0; k < 40 && g_rx.size() == before; ++k)
                SpinFor(std::chrono::milliseconds(5));
        }
        DrainQuiet();
        std::vector<Received> mine;  // 이 실행의 도장만(앞 실행·다른 프로세스 메시지 제외)
        for (const Received &r : g_rx)
            if (r.stamp >= t0 - 1e-6 && r.stamp < t0 + 1.0)
                mine.push_back(r);
        return mine;
    };
    const std::vector<Received> ungated = run(std::numeric_limits<double>::quiet_NaN());
    const std::vector<Received> lagged  = run(100.0);
    ASSERT_EQ(ungated.size(), 40u) << "표본마다 하나씩 나가야 한다";
    ASSERT_EQ(lagged.size(), ungated.size());
    for (size_t i = 0; i < ungated.size(); ++i)
        EXPECT_TRUE(lagged[i] == ungated[i]) << "표본 " << i;
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림").size(), 0u) << "끈 문은 끊김·복귀 줄을 남기지 않는다";

    // 같은 밀림 100 s 를 문 5.0 으로 켜면 하나도 안 나간다(위 비교가 비어 있지 않음을 보임)
    HF_LAG_MAX_S = 5.0;
    EXPECT_EQ(run(100.0).size(), 0u);
}

TEST(HfLagWiring, ClearStateResetsAndNoCloseBeforeFirstSolve)
{
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 5.0;
    Estimator est;
    MakeRunning(est);
    double t = 400.0;
    FeedLagged(est, t, 200, 6.0);  // 1 s 동안 밀림 6 s — 진짜 문·그림자 4개 모두 닫힘
    ASSERT_TRUE(est.hf_lag_.closed());
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        ASSERT_TRUE(est.hf_lag_mon_.shadow(k).closed());

    // clearState 는 해 시각만 NaN 으로 — IMU 스레드 전용 상태(문·그림자)는 건드리지 않는다(다른 스레드라 경합)
    ClearLogs();
    est.clearState();
    EXPECT_TRUE(std::isnan(est.latest_solve_time_));
    EXPECT_TRUE(est.hf_lag_.closed()) << "clearState 가 IMU 스레드 상태를 직접 지우면 안 된다";
    est.setParameter();
    est.solver_flag = Estimator::NON_LINEAR;  // 첫 해 전이지만 발행 길을 보려고 세운다

    // IMU 스레드가 NaN 을 보면 스스로 처음으로 + 끝=재시작 줄
    est.inputIMU(t, kAcc, kGyr);
    t += 0.005;
    EXPECT_FALSE(est.hf_lag_.closed());
    for (int k = 0; k < hf_lag_gate::kNumShadow; ++k)
        EXPECT_FALSE(est.hf_lag_mon_.shadow(k).closed());
    const std::vector<std::string> gate_end = LinesStartingWith("[HF-LAG] 닫힘 문 t=");
    ASSERT_EQ(gate_end.size(), 1u);
    EXPECT_NE(gate_end[0].find("최대=6.00 끝=재시작"), std::string::npos) << gate_end[0];
    // 길이 = 직전 정상 표본(400.995) − 시작(400.000) — %.2f 반올림이 0.99·1.00 어느 쪽이든 되게 수로 본다
    for (const char *name : {"그림자4", "그림자5"})
    {
        const std::vector<std::string> e = LinesStartingWith(std::string("[HF-LAG] 닫힘 ") + name + " t=400.000 길이=");
        ASSERT_EQ(e.size(), 1u) << name;
        std::smatch mm;
        ASSERT_TRUE(std::regex_search(e[0], mm, std::regex("길이=([0-9.]+) 최대=6\\.00 끝=재시작$"))) << e[0];
        EXPECT_NEAR(std::stod(mm[1].str()), 0.995, 0.006) << e[0];
    }
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 닫힘 그림자2").size(), 0u) << "그림자 2·3 은 닫힘 줄을 남기지 않는다";

    // 첫 해 전(NaN)에는 아무리 오래 가도 닫지 않고 발행된다
    ClearLogs();
    const double t_from = t;
    for (int i = 0; i < 2000; ++i, t += 0.005)  // 10 s
    {
        est.inputIMU(t, kAcc, kGyr);
        if (i % 50 == 0)
            SpinFor(std::chrono::milliseconds(5));
    }
    SpinFor(std::chrono::milliseconds(200));
    EXPECT_FALSE(est.hf_lag_.closed());
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림 끊김").size(), 0u);
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 닫힘").size(), 0u);
    EXPECT_GT(CountSince(t_from), 0u) << "해 없음 = 밀림 문은 막지 않는다";
}

TEST(HfLagWiring, OverlapWithImageGate)
{
    ReadConfig(kVioYaml);  // hf_image_timeout_s 1.0
    SetUpPubSub();
    HF_LAG_MAX_S = 5.0;
    const auto cutImage   = [](Estimator &e) { e.last_image_arrival_.store(hf_image_gate::Clock::now() - std::chrono::seconds(5)); };
    const auto freshImage = [](Estimator &e) { e.last_image_arrival_.store(hf_image_gate::Clock::now()); };

    // ① 둘 다 닫힘 → 영상만 복귀 → 발행 없음(영상 복귀 줄에 "밀림 문 닫힘") → 밀림 복귀 → 발행
    {
        Estimator est;
        MakeRunning(est);
        double t = 600.0;
        ASSERT_TRUE(FeedLaggedUntilReceived(est, t, 0.3));
        cutImage(est);
        FeedLagged(est, t, 5, 6.0);
        ASSERT_TRUE(est.hf_cut_.isCut());
        ASSERT_TRUE(est.hf_lag_.closed());
        ClearLogs();
        freshImage(est);
        const double t_from = t;
        FeedLagged(est, t, 20, 6.0);
        DrainQuiet();
        EXPECT_FALSE(est.hf_cut_.isCut());
        EXPECT_EQ(CountSince(t_from), 0u) << "영상만 돌아오고 밀림 문은 닫힘 — 발행 없음";
        const std::vector<std::string> img = LinesStartingWith("[HF-GATE] 영상 복귀: ");
        ASSERT_EQ(img.size(), 1u);
        EXPECT_NE(img[0].find("개) (밀림 문 닫힘 — 발행은 아직)"), std::string::npos) << img[0];
        ClearLogs();
        freshImage(est);
        EXPECT_TRUE(FeedLaggedUntilReceived(est, t, 3.0)) << "밀림도 복귀 — 발행 재개";
        const std::vector<std::string> rec = LinesStartingWith("[HF-LAG] 밀림 복귀: ");
        ASSERT_EQ(rec.size(), 1u);
        EXPECT_EQ(rec[0].find("영상 문 닫힘"), std::string::npos) << rec[0];
    }
    // ② 둘 다 닫힘 → 밀림만 복귀 → 발행 없음(밀림 복귀 줄에 "영상 문 닫힘") → 영상 복귀(옛 글자) → 발행
    {
        Estimator est;
        MakeRunning(est);
        double t = 700.0;
        ASSERT_TRUE(FeedLaggedUntilReceived(est, t, 0.3));
        cutImage(est);
        FeedLagged(est, t, 5, 6.0);
        ASSERT_TRUE(est.hf_cut_.isCut());
        ASSERT_TRUE(est.hf_lag_.closed());
        ClearLogs();
        cutImage(est);
        const double t_from = t;
        FeedLagged(est, t, 20, 3.0);
        DrainQuiet();
        EXPECT_FALSE(est.hf_lag_.closed());
        EXPECT_EQ(CountSince(t_from), 0u) << "밀림만 돌아오고 영상 문은 닫힘 — 발행 없음";
        const std::vector<std::string> rec = LinesStartingWith("[HF-LAG] 밀림 복귀: ");
        ASSERT_EQ(rec.size(), 1u);
        EXPECT_NE(rec[0].find(" (영상 문 닫힘 — 발행은 영상 복귀 뒤)"), std::string::npos) << rec[0];
        ClearLogs();
        freshImage(est);
        EXPECT_TRUE(FeedLaggedUntilReceived(est, t, 0.3)) << "영상도 복귀 — 발행 재개";
        const std::vector<std::string> img = LinesStartingWith("[HF-GATE] 영상 복귀: ");
        ASSERT_EQ(img.size(), 1u);
        EXPECT_TRUE(std::regex_match(img[0], std::regex("\\[HF-GATE\\] 영상 복귀: 발행 재개\\([0-9]+\\.[0-9] s 동안 중단, "
                                                        "건너뛴 발행 누적 [0-9]+개\\)")))
            << img[0];
    }
}

TEST(HfLagWiring, ImageGateLinesOldTextWhenLagOpen)
{
    // 밀림 문이 열려 있으면(끔 포함) 영상 문 줄은 옛 글자 그대로 — 옛 도구가 '영상 끊김:'·'영상 복귀' 를 센다.
    ReadConfig(kVioYaml);
    SetUpPubSub();
    for (double lag_max : {0.0, 5.0})
    {
        HF_LAG_MAX_S = lag_max;
        Estimator est;
        MakeRunning(est);
        double t = 800.0;
        ASSERT_TRUE(FeedLaggedUntilReceived(est, t, 0.3));
        ClearLogs();
        est.last_image_arrival_.store(hf_image_gate::Clock::now() - std::chrono::seconds(5));
        FeedLagged(est, t, 5, 0.3);
        est.last_image_arrival_.store(hf_image_gate::Clock::now());
        FeedLagged(est, t, 1, 0.3);
        const std::vector<std::string> cut = LinesStartingWith("[HF-GATE] 영상 끊김: ");
        const std::vector<std::string> rec = LinesStartingWith("[HF-GATE] 영상 복귀");
        ASSERT_EQ(cut.size(), 1u) << lag_max;
        ASSERT_EQ(rec.size(), 1u) << lag_max;
        EXPECT_TRUE(std::regex_match(cut[0], std::regex("\\[HF-GATE\\] 영상 끊김: 공백 [0-9]+\\.[0-9]{2} s\\(상한 1\\.0 s\\) → "
                                                        "imu_propagate·HF TF 발행 중단\\(누적 1회\\)")))
            << cut[0];
        EXPECT_EQ(rec[0], "[HF-GATE] 영상 복귀: 발행 재개(" + rec[0].substr(rec[0].find('(') + 1, rec[0].find(" s 동안") - rec[0].find('(') - 1) +
                              " s 동안 중단, 건너뛴 발행 누적 5개)")
            << rec[0];
        EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림").size(), 0u);
    }
}

TEST(HfLagWiring, WindowAndShadowLinesMatchPureMonitor)
{
    // 실물 inputIMU 가 남긴 60 s 줄·그림자 닫힘 줄이, 같은 입력(t, L, 영상 문, INITIAL, 재시작 요청)을 순수 Monitor 에
    //   넣어 만든 줄과 글자까지 같은지. 그림자 셈 = 순수 Gate 는 test_hf_lag_gate 가 따로 고정한다.
    ReadConfig(kVioYaml);
    SetUpPubSub();
    HF_LAG_MAX_S = 0.0;  // 진짜 문은 끔 — 그림자·창은 스위치와 무관하게 돈다
    Estimator est;
    est.setParameter();
    est.last_image_arrival_.store(hf_image_gate::kNoImageYet);
    hf_lag_gate::Monitor     ref;
    std::vector<std::string> want_window, want_close;
    ClearLogs();

    const double t0 = 1000.0, dt = 0.01;
    bool  saw_cut = false, saw_init = false, saw_reset = false;
    for (int i = 0; i < 12600; ++i)  // 126 s → 60 s 줄 2개
    {
        const double t  = t0 + i * dt;
        const double el = t - t0;
        // 0~5 s INITIAL(해 없음), 그 뒤 NON_LINEAR 에서 밀림이 0.2→6.5 s 삼각파(주기 30 s)로 오르내림
        est.solver_flag = el < 5.0 ? Estimator::INITIAL : Estimator::NON_LINEAR;
        if (el >= 5.0 && i % 7 == 0)
        {
            const double ph     = std::fmod(el - 5.0, 30.0) / 30.0;
            const double target = 0.2 + 6.3 * (ph < 0.5 ? ph * 2.0 : (1.0 - ph) * 2.0);
            SolveAt(est, t - target);
        }
        // 40~46 s 영상 끊김(밀림과 겹침), 100~102 s 재시작 요청 중
        const bool cut = el >= 40.0 && el < 46.0;
        est.last_image_arrival_.store(cut ? hf_image_gate::Clock::now() - std::chrono::seconds(1000)
                                          : hf_image_gate::kNoImageYet);
        est.reset_request_ = el >= 100.0 && el < 102.0;

        hf_lag_gate::Monitor::Input in;
        in.t            = t;
        in.lag          = est.reset_request_.load() ? std::numeric_limits<double>::quiet_NaN()  // 재시작 요청 = L 없음
                                                        : t - est.latest_solve_time_;
        in.initializing = est.solver_flag != Estimator::NON_LINEAR;
        in.resetting    = est.reset_request_.load();
        in.img_cut      = !in.initializing && !in.resetting && cut;
        saw_cut |= in.img_cut;
        saw_init |= in.initializing;
        saw_reset |= in.resetting;
        const hf_lag_gate::Monitor::Output o = ref.onSample(in);
        for (int k = 0; k < o.n_ends; ++k)
            want_close.push_back(hf_lag_gate::closureLine(hf_lag_gate::kShadowName[o.ends[k].shadow], o.ends[k].start_t,
                                                          o.ends[k].len_s, o.ends[k].max_lag, o.ends[k].restart));
        if (o.window_done)
            want_window.push_back(hf_lag_gate::windowLine(o.window));

        est.inputIMU(t, kAcc, kGyr);
        if (i % 500 == 0)
            SpinFor(std::chrono::milliseconds(1));  // 발행 큐가 넘치지 않게 가끔 돌림
    }
    est.reset_request_ = false;
    ASSERT_TRUE(saw_cut && saw_init && saw_reset);
    ASSERT_EQ(want_window.size(), 2u);
    ASSERT_FALSE(want_close.empty());
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 60s "), want_window);
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 닫힘 그림자"), want_close);
    // 시험이 비지 않게: 첫 창에 INITIAL 5 s·영상 끊김 6 s, 둘째 창에 재시작 요청 2 s, 그림자 4·5 가 닫혔음
    EXPECT_NE(want_window[0].find(" img=6.0 init=5.0 "), std::string::npos) << want_window[0];
    EXPECT_NE(want_window[1].find(" reset=2.0"), std::string::npos) << want_window[1];
    EXPECT_EQ(want_window[0].find("sh5=0/"), std::string::npos) << want_window[0];
    EXPECT_EQ(LinesStartingWith("[HF-LAG] 밀림").size(), 0u) << "끈 문은 끊김 줄 없음";
}

int main(int argc, char **argv)
{
    // 기록 폴더를 시험용 임시 폴더로 — 홈(~/.edie/logs/vins)·/tmp 에 파일을 남기지 않게(끝나면 폴더째 지움).
    g_tmp = std::make_unique<vins_test::ScopedTempDir>();
    setenv("EDIE_VINS_OUTPUT_DIR", g_tmp->path().c_str(), 1);
    rclcpp::init(argc, argv);
    rcutils_logging_set_output_handler(CaptureLog);
    ::testing::InitGoogleTest(&argc, argv);
    const int rc = RUN_ALL_TESTS();
    g_sub.reset();
    rclcpp::shutdown();
    g_tmp.reset();
    // registerPub 가 채운 visualization.cpp 전역 publisher 는 DDS 전역 정리 뒤에 소멸하며 abort 한다(시험 결과와 무관한
    //   종료 순서 문제 — test_hf_image_gate_wiring 과 같다). 전역 소멸을 건너뛰고 끝낸다.
    std::fflush(nullptr);
    std::_Exit(rc);
}
