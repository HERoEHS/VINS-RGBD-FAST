#pragma once
// [SW1-2155 후속] init 진단 기록 줄 [INIT-DIAG] — 순수 누적기와 형식 문자열(gtest 대상).
//
// 왜: 워밍업 게이트(SW1-1866)는 바퀴·다리만 보고 열린다. 그래서 사람이 로봇을 들고 움직이는 중에도 init 할 수
//   있는데(12-01 재생·09-22 로봇 로그), 실제 로봇에서 얼마나 잦은지는 잴 수 없었다 — init 때 잰 가속도가
//   printf 로 화면에만 찍혀 로그 파일(~/.ros/log)에 남지 않기 때문이다. 이 파일은 그 판단 재료(init 순간과
//   세션 전체의 IMU 움직임)를 모으기만 한다. 추정·발행·판정에는 쓰지 않는다(동작 무변경).
// 줄 머리 '[INIT-DIAG] 첫자세'·'[INIT-DIAG] init끝'·'[INIT-DIAG] 세션끝' 과 '키=값' 꼴은 분석 도구가 정규식으로
//   읽으니 바꾸지 않는다.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace init_motion_diag
{

// 시각별 표본 보관 길이 — init 창(프레임 WINDOW_SIZE+1 장, 보통 1 s 안팎)을 덮고 남게.
constexpr double kKeepSec = 5.0;

// 표본 묶음 통계. n == 0 이면 나머지는 모두 0.
struct MotionStats
{
    int    n{0};
    double gyro_mean{0.0}, gyro_max{0.0};   // 각속도 크기(노름) [rad/s], bias 미차감
    double acc_min{0.0}, acc_max{0.0};      // 가속도 크기 [m/s²]
    double acc_std{0.0};                    // 가속도 크기 표준편차(흔들림)
    int    wheel_moving{0};                 // 바퀴가 움직이던 표본 수
    double covered_s{0.0};                  // 통계에 든 첫~끝 표본 시각 차
};

class Accumulator
{
public:
    // 표본 하나. 앞 표본보다 늦은 시각만 받는다 — 재시작 직후 묵은 프레임이 같은 표본을 되풀이 넘겨도
    //   (stale_frame_drop 0 일 때) 한 번만 센다(seed_timed_yaw_ 와 같은 방어).
    void add(double t, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr, bool wheel_moving)
    {
        if (last_t_ >= 0.0 && !(t > last_t_))
            return;
        last_t_ = t;
        const Sample s{t, gyr.norm(), acc.norm(), wheel_moving};
        if (sess_.n == 0)
        {
            sess_first_t_ = t;
            sess_.acc_min = sess_.acc_max = s.acc;
        }
        ++sess_.n;
        sess_gyro_sum_ += s.gyro;
        sess_acc_sum_ += s.acc;
        sess_acc_sq_ += s.acc * s.acc;
        sess_.gyro_max = std::max(sess_.gyro_max, s.gyro);
        sess_.acc_min  = std::min(sess_.acc_min, s.acc);
        sess_.acc_max  = std::max(sess_.acc_max, s.acc);
        if (wheel_moving)
            ++sess_.wheel_moving;
        hist_.push_back(s);
        while (!hist_.empty() && hist_.front().t < t - kKeepSec)
            hist_.pop_front();
    }

    // 세션 전체(마지막 reset 뒤 받은 모든 표본) 통계.
    MotionStats sessionStats() const
    {
        MotionStats r = sess_;
        if (r.n == 0)
            return MotionStats{};
        r.gyro_mean = sess_gyro_sum_ / r.n;
        const double mean = sess_acc_sum_ / r.n;
        r.acc_std   = std::sqrt(std::max(0.0, sess_acc_sq_ / r.n - mean * mean));
        r.covered_s = last_t_ - sess_first_t_;
        return r;
    }

    // 보관 중인 표본 가운데 t0 ≤ t ≤ t1 의 통계. 보관(kKeepSec)을 넘어 잘린 앞부분은 빠지므로
    //   covered_s 가 (t1 − t0) 보다 짧으면 창 일부만 본 것이다.
    MotionStats statsBetween(double t0, double t1) const
    {
        MotionStats r;
        double      gyro_sum = 0.0, acc_sum = 0.0, first_t = 0.0, last_t = 0.0;
        for (const Sample &s : hist_)
        {
            if (s.t < t0 || s.t > t1)
                continue;
            if (r.n == 0)
            {
                first_t   = s.t;
                r.acc_min = r.acc_max = s.acc;
            }
            last_t = s.t;
            ++r.n;
            gyro_sum += s.gyro;
            acc_sum += s.acc;
            r.gyro_max = std::max(r.gyro_max, s.gyro);
            r.acc_min  = std::min(r.acc_min, s.acc);
            r.acc_max  = std::max(r.acc_max, s.acc);
            if (s.wheel)
                ++r.wheel_moving;
        }
        if (r.n == 0)
            return r;
        r.gyro_mean      = gyro_sum / r.n;
        const double mean = acc_sum / r.n;
        double       var  = 0.0;
        for (const Sample &s : hist_)
            if (s.t >= t0 && s.t <= t1)
                var += (s.acc - mean) * (s.acc - mean);
        r.acc_std   = std::sqrt(var / r.n);
        r.covered_s = last_t - first_t;
        return r;
    }

    // 새 세션(clearState) — 통계·보관·시각 모두 비운다.
    void reset() { *this = Accumulator{}; }

private:
    struct Sample
    {
        double t, gyro, acc;
        bool   wheel;
    };
    std::deque<Sample> hist_;
    MotionStats        sess_;
    double             sess_gyro_sum_{0.0}, sess_acc_sum_{0.0}, sess_acc_sq_{0.0};
    double             sess_first_t_{0.0};
    double             last_t_{-1.0};
};

// 첫 자세(initFirstIMUPose) 통계 — 평균 가속도는 그 함수가 이미 구한 값을 받는다(두 번 계산하지 않음).
struct FirstPoseStats
{
    int             n{0};
    double          window_ms{0.0};  // 첫~끝 표본 시각 차
    Eigen::Vector3d acc{Eigen::Vector3d::Zero()};
    double          acc_norm{0.0};
    double          deviation_pct{0.0};  // (|a| − g) / g × 100, 부호 있음
    // 표본 하나하나의 |a| 최소·최대·표준편차 — 평균만으로는 '기울여 들고 가만히'와 '움직이는 중'을 못 가른다
    double          sample_acc_min{0.0}, sample_acc_max{0.0}, sample_acc_std{0.0};
    double          gyro_mean{0.0}, gyro_max{0.0};
};

inline FirstPoseStats firstPoseStats(
    const std::vector<std::pair<double, std::pair<Eigen::Vector3d, Eigen::Vector3d>>> &imu_vector,
    const Eigen::Vector3d &aver_acc, double g_norm)
{
    FirstPoseStats s;
    s.n        = static_cast<int>(imu_vector.size());
    s.acc      = aver_acc;
    s.acc_norm = aver_acc.norm();
    if (g_norm > 0.0)
        s.deviation_pct = (s.acc_norm - g_norm) / g_norm * 100.0;
    if (s.n == 0)
        return s;
    s.window_ms = (imu_vector.back().first - imu_vector.front().first) * 1000.0;
    double sum = 0.0, acc_sum = 0.0;
    s.sample_acc_min = s.sample_acc_max = imu_vector.front().second.first.norm();
    for (const auto &e : imu_vector)
    {
        const double w = e.second.second.norm();
        const double a = e.second.first.norm();
        sum += w;
        acc_sum += a;
        s.gyro_max       = std::max(s.gyro_max, w);
        s.sample_acc_min = std::min(s.sample_acc_min, a);
        s.sample_acc_max = std::max(s.sample_acc_max, a);
    }
    s.gyro_mean       = sum / s.n;
    const double mean = acc_sum / s.n;
    double       var  = 0.0;
    for (const auto &e : imu_vector)
    {
        const double d = e.second.first.norm() - mean;
        var += d * d;
    }
    s.sample_acc_std = std::sqrt(var / s.n);
    return s;
}

inline std::string firstPoseLine(int session, double t, const FirstPoseStats &s)
{
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "[INIT-DIAG] 첫자세 세션#%d t=%.3f n=%d 창=%.1fms acc=(%.3f, %.3f, %.3f) |a|=%.3f "
                  "벗어남=%.2f%% 표본|a| %.3f~%.3f 흔들림=%.3f 자이로 평균=%.3f 최대=%.3f rad/s",
                  session, t, s.n, s.window_ms, s.acc.x(), s.acc.y(), s.acc.z(), s.acc_norm,
                  s.deviation_pct, s.sample_acc_min, s.sample_acc_max, s.sample_acc_std, s.gyro_mean,
                  s.gyro_max);
    return buf;
}

// init 끝 줄. path = depth·static·noimu, gate = 게이트 상태 이름, wait_s = 그 세션 첫자세부터(모르면 −1),
//   bg·ba = init 직후 가장 새 프레임의 바이어스 크기, win_t0·window_s = 창 첫 프레임 시각·첫~끝 길이,
//   win = 창 통계, sess = 세션 통계.
inline std::string initEndLine(int session, double t, const char *path, const char *gate, int still,
                               int imu, int total, double wait_s, double bg, double ba, double win_t0,
                               double window_s, const MotionStats &win, const MotionStats &sess)
{
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
                  "[INIT-DIAG] init끝 세션#%d t=%.3f 경로=%s 게이트=%s(정지실증 %d/표본 %d/총 %d) "
                  "기다림=%.2fs |Bg|=%.4f |Ba|=%.3f | 창 t0=%.3f %.2fs(덮음 %.2fs) n=%d: 자이로 평균=%.3f "
                  "최대=%.3f rad/s, |a| %.3f~%.3f 흔들림=%.3f, 바퀴움직임 %d | 세션 n=%d: 자이로 평균=%.3f "
                  "최대=%.3f rad/s, |a| %.3f~%.3f, 바퀴움직임 %d",
                  session, t, path, gate, still, imu, total, wait_s, bg, ba, win_t0, window_s,
                  win.covered_s, win.n, win.gyro_mean, win.gyro_max, win.acc_min, win.acc_max,
                  win.acc_std, win.wheel_moving, sess.n, sess.gyro_mean, sess.gyro_max, sess.acc_min,
                  sess.acc_max, sess.wheel_moving);
    return buf;
}

// 각도[deg]를 (−180, 180] 으로 감싼다.
inline double wrapDeg(double deg)
{
    double r = std::fmod(deg + 180.0, 360.0);
    if (r <= 0.0)
        r += 360.0;
    return r - 180.0;
}

// 세션 끝(재부팅 캡처 직전) 값. 각도는 라디안으로 받는다.
//   왜 이 줄이 필요한가: '움직이는 중 init 이 잦은가'만으로는 해로운지 모른다. kidnap 에서 실제 해는 세션이
//   무너지기 전 방향 흐름(+7~+17°)이었다 — VINS 가 센 회전(세션yaw)과 자이로가 센 회전(누적기)의 차로 잰다.
struct SessionEndInput
{
    int    session{0};
    double t{0.0};
    double age_s{0.0};               // t − 그 세션 첫자세 t
    bool   init_done{false};         // 이 세션에서 init 이 끝났나
    bool   has_clean{false};         // 정화pose 가 있나
    double clean_t{-1.0};
    double init_end_yaw{0.0}, clean_yaw{0.0};  // 세션 좌표 yaw [rad] — init 끝 때·정화pose 때
    double init_end_acc{0.0}, clean_acc{0.0};  // 다리 누적기 값 [rad] — init 끝 프레임·정화pose 때
    double bg{0.0}, ba{0.0};                   // 지금 가장 새 프레임 바이어스 크기
};

inline std::string sessionEndLine(const SessionEndInput &in)
{
    char buf[512];
    if (!in.init_done)
    {
        std::snprintf(buf, sizeof(buf), "[INIT-DIAG] 세션끝 세션#%d t=%.3f 나이=%.2fs init 안 끝남",
                      in.session, in.t, in.age_s);
        return buf;
    }
    if (!in.has_clean)
    {
        std::snprintf(buf, sizeof(buf), "[INIT-DIAG] 세션끝 세션#%d t=%.3f 나이=%.2fs 정화pose 없음",
                      in.session, in.t, in.age_s);
        return buf;
    }
    constexpr double kRad2Deg = 180.0 / M_PI;
    // 세션yaw 는 두 방향각의 차라 감싼다. 누적기는 끊김 없이 쌓인 값이라 감싸지 않는다(한 바퀴 넘게 돌 수 있음).
    const double sess_yaw = wrapDeg((in.clean_yaw - in.init_end_yaw) * kRad2Deg);
    const double acc_yaw  = (in.clean_acc - in.init_end_acc) * kRad2Deg;
    const double diff     = wrapDeg(sess_yaw - acc_yaw);
    std::snprintf(buf, sizeof(buf),
                  "[INIT-DIAG] 세션끝 세션#%d t=%.3f 나이=%.2fs 정화t=%.3f | init끝→정화: 세션yaw %+.2f deg, "
                  "누적기 %+.2f deg, 차 %+.2f deg | |Bg|=%.4f |Ba|=%.3f",
                  in.session, in.t, in.age_s, in.clean_t, sess_yaw, acc_yaw, diff, in.bg, in.ba);
    return buf;
}

}  // namespace init_motion_diag
