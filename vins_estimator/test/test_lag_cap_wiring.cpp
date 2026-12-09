// [SW1-2155 E-4] 밀림 상한 연결부 — 실물 Estimator 로:
//   ① 건너뛴 프레임 구간의 IMU·바퀴 표본이 다음 처리 프레임 구간에 빠짐없이·두 번 없이 들어가는지(표본 수·dt 합·값×dt 합),
//   ② L_pop 이 inputIMU 가 갱신한 latest_imu_t_ − (헤더 + td) 와 같은지(IMU 없으면 NaN → 처리),
//   ③ lag_cap_s 읽기(키 없음 = 0·0.3 미만 = 끔 + WARN·값 유지·배포 yaml = 1.0)와 시작 줄.
//   nodelet 뒷단은 이 시험이 쓰는 lag_cap::takeFreshest·Estimator::lagPop 을 그대로 부른다(estimator_nodelet.cpp process()).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

#include "scoped_temp_dir.h"
#include "../src/estimator/estimator.h"
#include "../src/utility/lag_cap.h"
#include "../src/utility/parameters.h"

namespace
{

const std::string kVinsRoot = VINS_SOURCE_ROOT;  // CMake 가 주입 (VINS-RGBD-FAST 루트)
const std::string kVioYaml  = kVinsRoot + "/config/elp_stereo_edie/vio_edie.yaml";
const char       *kKey      = "lag_cap_s:";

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

bool FirstLog(const std::string &prefix, LogLine *out)
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    for (const LogLine &l : g_logs)
        if (l.text.rfind(prefix, 0) == 0)
        {
            *out = l;
            return true;
        }
    return false;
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
    // readParameters 는 전역에 쌓는다 — 앞 값이 남아 통과하지 않게 일부러 어긋난 값을 넣어 둔다.
    RIC.clear();
    TIC.clear();
    LAG_CAP_S = 123.0;
    ClearLogs();
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({rclcpp::Parameter("config_file", config_file),
                              rclcpp::Parameter("vins_folder", kVinsRoot + "/"),
                              rclcpp::Parameter("extrinsic_file", ""),
                              rclcpp::Parameter("camera_calib_file", ""),
                              rclcpp::Parameter("camera_calib_from_robot", false),
                              rclcpp::Parameter("camera_calib_default_file", "")});
    auto node = std::make_shared<rclcpp::Node>("vins_lag_cap_param_test", opts);
    readParameters(node.get());
}

std_msgs::msg::Header HeaderAt(double t)
{
    std_msgs::msg::Header h;
    h.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    return h;
}

double Stamp(const std_msgs::msg::Header &h) { return rclcpp::Time(h.stamp).seconds(); }

map<int, Eigen::Matrix<double, 7, 1>> TwoFeatures()
{
    map<int, Eigen::Matrix<double, 7, 1>> image;
    Eigen::Matrix<double, 7, 1>           p;
    p << 0.1, 0.2, 1.0, 3.0, 4.0, 0.0, 0.0;
    image[1] = p;
    p << -0.1, 0.1, 1.0, 5.0, 6.0, 0.0, 0.0;
    image[2] = p;
    return image;
}

// 표본 시각과 값 — 값이 표본마다 달라야 '두 번 쓰임·빠짐'이 값×dt 합에 드러난다
constexpr double kImuT0 = 100.0, kImuDt = 0.005;
constexpr int    kImuN  = 141;  // 100.000 ~ 100.700
constexpr double kWhT0 = 100.0, kWhDt = 0.01;
constexpr int    kWhN  = 71;    // 100.00 ~ 100.70
double           ImuT(int i) { return kImuT0 + kImuDt * i; }
double           ImuGz(int i) { return 0.001 * i; }
double           WhT(int i) { return kWhT0 + kWhDt * i; }
double           WhVx(int i) { return 0.01 * (i % 17); }

class LagCapInterval : public ::testing::Test
{
  protected:
    // 헤더 + td 가 표본 시각과 겹치지 않게 일부러 어긋난 값
    static constexpr double kTd      = 0.0123;
    static constexpr double kTdWheel = 0.0031;

    void SetUp() override
    {
        saved_ = {USE_IMU, USE_WHEEL, STATIC_INIT, ESTIMATE_EXTRINSIC, STALE_FRAME_DROP, WHEEL_FRAME_TIME};
        USE_IMU            = 1;
        USE_WHEEL          = 1;
        STATIC_INIT        = 0;  // INITIAL 단계에서 frame_count++ 만 하는 가장 짧은 길
        ESTIMATE_EXTRINSIC = 0;
        STALE_FRAME_DROP   = 0;
        WHEEL_FRAME_TIME   = 0;
    }
    void TearDown() override
    {
        USE_IMU            = saved_[0];
        USE_WHEEL          = saved_[1];
        STATIC_INIT        = saved_[2];
        ESTIMATE_EXTRINSIC = saved_[3];
        STALE_FRAME_DROP   = saved_[4];
        WHEEL_FRAME_TIME   = saved_[5];
    }

    static void Prepare(Estimator &est)
    {
        est.td       = kTd;
        est.td_wheel = kTdWheel;
        est.f_manager.inputDepth(cv::Mat(16, 16, CV_16UC1, cv::Scalar(0)));
        const Vector3d acc(0.0, 0.0, 9.8);
        for (int i = 0; i < kImuN; ++i)
            est.inputIMU(ImuT(i), acc, Vector3d(0.0, 0.0, ImuGz(i)));
        for (int i = 0; i < kWhN; ++i)
            est.inputWheel(WhT(i), Vector3d(WhVx(i), 0.0, 0.0), Vector3d(0.0, 0.0, 0.0));
    }

    struct Slot
    {
        size_t imu_n{0};
        double imu_dt{0.0};
        double imu_gz_dt{0.0};  // Σ gyr_z × dt
        size_t wh_n{0};
        double wh_dt{0.0};
        double wh_vx_dt{0.0};   // Σ vel_x × dt
    };
    static Slot SlotOf(const Estimator &est, int k)
    {
        Slot s;
        s.imu_n = est.dt_buf[k].size();
        for (size_t i = 0; i < est.dt_buf[k].size(); ++i)
        {
            s.imu_dt += est.dt_buf[k][i];
            s.imu_gz_dt += est.angular_velocity_buf[k][i].z() * est.dt_buf[k][i];
        }
        s.wh_n = est.dt_buf_wheel[k].size();
        for (size_t i = 0; i < est.dt_buf_wheel[k].size(); ++i)
        {
            s.wh_dt += est.dt_buf_wheel[k][i];
            s.wh_vx_dt += est.linear_velocity_buf_wheel[k][i].x() * est.dt_buf_wheel[k][i];
        }
        return s;
    }

    std::vector<int> saved_;
};

}  // namespace

// ① 건너뛴 프레임(100.2·100.3) 구간의 표본이 다음 처리 프레임(100.4) 구간에 다 들어간다
TEST_F(LagCapInterval, SkippedFramesSamplesGoToNextProcessedFrame)
{
    const std::vector<double> headers = {100.1, 100.2, 100.3, 100.4};

    // A: 모두 처리(끈 채와 같음)
    Estimator a;
    Prepare(a);
    for (double h : headers)
    {
        auto img = TwoFeatures();
        a.processImage(img, HeaderAt(h));
    }
    ASSERT_EQ(a.frame_count, 4);

    // B: 가짜 줄 + takeFreshest 로 '켠 상한'을 흉내 — 첫 프레임 처리 뒤 밀린 줄에서 100.2·100.3 을 건너뛰고 100.4 를 처리
    Estimator b;
    Prepare(b);
    std::queue<std_msgs::msg::Header> q;
    for (double h : headers)
        q.push(HeaderAt(h));
    std::vector<double> processed;
    double              last_processed = std::numeric_limits<double>::quiet_NaN();
    long                skipped_total  = 0;
    bool                first          = true;
    while (!q.empty())
    {
        const long            q_at = static_cast<long>(q.size());
        std_msgs::msg::Header f    = q.front();
        q.pop();
        lag_cap::TakeContext ctx;
        ctx.cap_cfg          = 0.05;  // 0.3 미만은 끔 — 첫 판은 끈 채로 첫 프레임만
        ctx.nonlinear        = true;
        ctx.last_processed_t = last_processed;
        if (!first)
            ctx.cap_cfg = 0.3;  // 둘째부터 켬: 최신 IMU 100.7 이라 100.2(L 0.49)·100.3(L 0.39) 은 상한 위, 100.4(L 0.29) 는 아래
        skipped_total += lag_cap::takeFreshest(q, f, q_at, ctx, Stamp,
                                               [&b](double header_t) { return b.lagPop(header_t); },
                                               [](const lag_cap::FrameInfo &) {});
        auto img = TwoFeatures();
        b.processImage(img, f);
        last_processed = Stamp(f);
        processed.push_back(last_processed);
        first = false;
    }
    ASSERT_EQ(processed.size(), 2u);
    EXPECT_NEAR(processed[0], 100.1, 1e-9);
    EXPECT_NEAR(processed[1], 100.4, 1e-9);
    EXPECT_EQ(skipped_total, 2);
    ASSERT_EQ(b.frame_count, 2);

    const Slot a1 = SlotOf(a, 1), a2 = SlotOf(a, 2), a3 = SlotOf(a, 3);
    const Slot b1 = SlotOf(b, 1);

    // IMU: dt 합 = 두 처리 프레임 사이 시간, A 의 세 칸 합과 같음
    EXPECT_NEAR(b1.imu_dt, 0.3, 1e-9);
    EXPECT_NEAR(b1.imu_dt, a1.imu_dt + a2.imu_dt + a3.imu_dt, 1e-9);
    // 표본 수 = (100.1+td, 100.4+td) 안 표본 + 끝 너머 표본 1개. A 는 칸 경계마다 끝 너머 표본을 다음 칸 첫 표본으로 한 번 더 쓴다.
    size_t inside = 0;
    for (int i = 0; i < kImuN; ++i)
        if (ImuT(i) > 100.1 + kTd && ImuT(i) < 100.4 + kTd)
            ++inside;
    EXPECT_EQ(b1.imu_n, inside + 1);
    EXPECT_EQ(b1.imu_n, a1.imu_n + a2.imu_n + a3.imu_n - 2);
    // 값×dt 합이 같다 = 어떤 표본도 빠지거나 두 번 세지지 않았다
    EXPECT_NEAR(b1.imu_gz_dt, a1.imu_gz_dt + a2.imu_gz_dt + a3.imu_gz_dt, 1e-12);
    EXPECT_GT(b1.imu_gz_dt, 0.0);
    EXPECT_NEAR(b.prevTime, 100.4 + kTd, 1e-9);

    // 바퀴: 같은 셈(헤더 + td − td_wheel)
    EXPECT_NEAR(b1.wh_dt, 0.3, 1e-9);
    EXPECT_NEAR(b1.wh_dt, a1.wh_dt + a2.wh_dt + a3.wh_dt, 1e-9);
    size_t wh_inside = 0;
    for (int i = 0; i < kWhN; ++i)
        if (WhT(i) > 100.1 + kTd - kTdWheel && WhT(i) < 100.4 + kTd - kTdWheel)
            ++wh_inside;
    EXPECT_EQ(b1.wh_n, wh_inside + 1);
    EXPECT_EQ(b1.wh_n, a1.wh_n + a2.wh_n + a3.wh_n - 2);
    EXPECT_NEAR(b1.wh_vx_dt, a1.wh_vx_dt + a2.wh_vx_dt + a3.wh_vx_dt, 1e-12);
    EXPECT_GT(b1.wh_vx_dt, 0.0);
    EXPECT_NEAR(b.prevTime_wheel, 100.4 + kTd - kTdWheel, 1e-9);
}

// ② L_pop = latest_imu_t_ − (헤더 + td), IMU 가 없으면 NaN(→ 처리)
TEST(LagCapWiring, LagPopFollowsLatestImuAndTd)
{
    Estimator est;
    EXPECT_TRUE(std::isnan(est.latestImuT())) << "처음엔 IMU 없음";
    EXPECT_TRUE(std::isnan(est.lagPop(99.0)));
    EXPECT_EQ(lag_cap::decide(1.0, est.lagPop(99.0), true, false, true, 0.1), lag_cap::Reason::kUnderCap)
        << "IMU 없으면 늘 처리";

    est.td = 0.0123;
    const Vector3d acc(0.0, 0.0, 9.8), gyr(0.0, 0.0, 0.0);
    est.inputIMU(100.000, acc, gyr);
    est.inputIMU(100.005, acc, gyr);
    EXPECT_DOUBLE_EQ(est.latestImuT(), 100.005);
    EXPECT_DOUBLE_EQ(est.lagPop(99.0), 100.005 - (99.0 + 0.0123));
    est.inputIMU(102.5, acc, gyr);
    EXPECT_DOUBLE_EQ(est.lagPop(99.0), 102.5 - (99.0 + 0.0123)) << "IMU 가 올 때마다 앞당겨진다";

    // clearState 는 최신 IMU 시각을 지우지 않는다(IMU 는 계속 흐르고, 판단은 INITIAL 이라 어차피 안 자른다)
    est.clearState();
    EXPECT_DOUBLE_EQ(est.latestImuT(), 102.5);
    // 시계가 뒤로 간 IMU(재시작 뒤)도 그대로 받아 새 시계로 잰다
    est.inputIMU(50.0, acc, gyr);
    EXPECT_DOUBLE_EQ(est.latestImuT(), 50.0);
}

// ③ 파라미터
TEST(LagCapParam, MissingKeyIsZero)
{
    ReadConfig(ConfigWith("no_key.yaml", ""));
    EXPECT_DOUBLE_EQ(LAG_CAP_S, 0.0);
    LogLine l;
    ASSERT_TRUE(FirstLog("LAG_CAP_S: ", &l));
    EXPECT_EQ(l.severity, RCUTILS_LOG_SEVERITY_INFO);
    EXPECT_EQ(l.text.rfind("LAG_CAP_S: 0.00 (0 = 끔 — ", 0), 0u) << l.text;
    EXPECT_FALSE(FirstLog("lag_cap_s(", &l)) << "키 없음은 경고 없음";
}

TEST(LagCapParam, DeployedYamlIsOne)
{
    // 저장소 기본값 = 1.0(12-09 재생 A/B 합격 뒤 사용자 결정, DESIGN §6) — 바꾸면 이 시험도 함께 바꾼다.
    std::ifstream in(kVioYaml);
    std::string   line;
    int           n_key = 0;
    while (std::getline(in, line))
        if (line.rfind(kKey, 0) == 0)
        {
            ++n_key;
            EXPECT_EQ(line, "lag_cap_s: 1.0");
        }
    EXPECT_EQ(n_key, 1) << "배포 yaml 에 키가 한 줄 있어야 한다";
    ReadConfig(kVioYaml);
    EXPECT_DOUBLE_EQ(LAG_CAP_S, 1.0);
    LogLine l;
    EXPECT_FALSE(FirstLog("lag_cap_s(", &l));
    ASSERT_TRUE(FirstLog("LAG_CAP_S: ", &l));
    EXPECT_EQ(l.text.rfind("LAG_CAP_S: 1.00 ", 0), 0u) << l.text;
}

TEST(LagCapParam, BelowMinIsOffWithWarning)
{
    for (const char *v : {"0.2", "0.299", "-1.0"})
    {
        ReadConfig(ConfigWith("below_min.yaml", v));
        EXPECT_DOUBLE_EQ(LAG_CAP_S, 0.0) << v;
        LogLine w;
        ASSERT_TRUE(FirstLog("lag_cap_s(", &w)) << v;
        EXPECT_EQ(w.severity, RCUTILS_LOG_SEVERITY_WARN) << v;
        EXPECT_NE(w.text.find("끔으로 처리"), std::string::npos) << w.text;
        LogLine l;
        ASSERT_TRUE(FirstLog("LAG_CAP_S: ", &l)) << v;
        EXPECT_EQ(l.text.rfind("LAG_CAP_S: 0.00 ", 0), 0u) << l.text;
    }
}

TEST(LagCapParam, ValueKept)
{
    for (const char *v : {"0.3", "1.0", "0.5"})
    {
        ReadConfig(ConfigWith("on.yaml", v));
        EXPECT_DOUBLE_EQ(LAG_CAP_S, std::atof(v)) << v;
        LogLine l;
        EXPECT_FALSE(FirstLog("lag_cap_s(", &l)) << v;
        ASSERT_TRUE(FirstLog("LAG_CAP_S: ", &l)) << v;
        char want[32];
        std::snprintf(want, sizeof(want), "LAG_CAP_S: %.2f ", std::atof(v));
        EXPECT_EQ(l.text.rfind(want, 0), 0u) << l.text;
    }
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
    rclcpp::shutdown();
    g_tmp.reset();
    std::fflush(nullptr);
    std::_Exit(rc);
}
