#pragma once
// [SW1-2155 E-2] VINS 뒷단이 크게 밀리면 HF(고주기) 위치 발행을 멈추는 '밀림 문' + 늘 켜 두는 밀림 기록 — 순수 판정·형식부.
//
// 배경: 뒷단이 L 초 밀리면 HF 위치는 "L 초 전 해 + L 초 IMU 적분"인데 도장은 IMU '지금'이라 받는 쪽 나이 검사를
//   통과한다(11-30 4호기: 밀림 5 s 넘으면 서 있어도 0.17 m/s 넘게 헛움직임). 이 문은 L 이 문턱을 넘는 동안 발행만 멈춘다.
// L = 지금 IMU 시각 − 마지막 해의 프레임 시각(Headers[frame_count] + td). 해가 없으면(clearState 뒤) NaN = L 없음 = 닫지 않음.
// 시각은 모두 센서 시각이다 — 영상 문(hf_image_gate.h)과 달리 bag 을 몇 배속으로 돌려도 같은 값이 나온다.
// 줄 머리 '[HF-LAG] 60s'·'[HF-LAG] 닫힘'·'[HF-LAG] 밀림 끊김:'·'[HF-LAG] 밀림 문 닫힘 지속'·'[HF-LAG] 밀림 복귀' 와 '키=값' 꼴은 분석 도구가 읽으니 바꾸지 않는다.
// 문서: doc/HF_LAG_GATE.md

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace hf_lag_gate
{

// 문턱이 이보다 작으면 끔 — 복귀선(문턱 − kReleaseMarginS)이 0 이하가 되면 문이 영원히 안 열린다.
constexpr double kMinMaxS = 1.0;
// 되튐: 닫힌 뒤 L ≤ 문턱 − 이 값이 돼야 연다. 밀림은 해가 나올 때마다 톱니처럼 오르내려(약 0.07 s 간격),
//   되튐이 없으면 문턱 근처에서 문이 깜빡여 받는 쪽이 끊김·복귀를 되풀이해 겪는다.
constexpr double kReleaseMarginS = 0.5;
// 닫힌 채 '지속' 경고를 다시 찍는 주기 [센서 s] — 영상 문(kCutWarnPeriodS)과 같은 10 s
constexpr double kStillWarnPeriodS = 10.0;
// 늘 남기는 요약 줄의 창 길이 [센서 s]
constexpr double kWindowS = 60.0;
// 창 셈에서 IMU 표본 사이 시간 상한 [s] — 이보다 크거나 0 이하면(시계 계단·역행) 그 간격은 세지 않는다.
//   IMU 간극 재시작 문턱(imu_gap_max_s 기본 1.0 s)과 같은 값: 그보다 큰 틈은 어차피 재시작이다.
constexpr double kMaxSampleDtS = 1.0;
// 'L 이 a 초 넘은 시간' 두 칸(over2·over3)의 a
constexpr double kOver2S = 2.0;
constexpr double kOver3S = 3.0;
// 그림자 문 문턱 [s] — 켰다면 닫혔을 횟수·시간을 늘 센다(진짜 문 스위치와 무관).
constexpr int    kNumShadow                = 4;
constexpr double kShadowMaxS[kNumShadow]   = {2.0, 3.0, 4.0, 5.0};
// 닫힘마다 한 줄을 남기는 그림자(4.0·5.0 = 문턱 후보) — 2·3 은 창 요약에만 센다(도킹 되풀이에도 닫혀 줄이 너무 많다).
constexpr int    kFirstLoggedShadow        = 2;
constexpr const char *kShadowName[kNumShadow] = {"그림자2", "그림자3", "그림자4", "그림자5"};

// 설정값 → 실제 문턱. 1.0 미만(0·음수·NaN 포함)은 0 = 끔.
inline double effectiveMaxS(double cfg) { return cfg >= kMinMaxS ? cfg : 0.0; }

enum class Edge
{
    kNone,
    kClosed,  // 막 닫힘
    kOpened,  // 막 열림
};

// 닫힘 L > 문턱, 열림 L ≤ 문턱 − kReleaseMarginS. 진짜 문과 그림자 문이 이 한 규칙을 함께 쓴다 —
//   그래야 '그림자 5.0 이 닫혔던 횟수·시간' 이 '문을 5.0 으로 켰다면' 과 1:1 로 맞는다.
class Gate
{
  public:
    explicit Gate(double max_s = 0.0) : max_s_(effectiveMaxS(max_s)) {}

    void   setMaxS(double max_s) { max_s_ = effectiveMaxS(max_s); }
    double maxS() const { return max_s_; }
    bool   enabled() const { return max_s_ > 0.0; }

    // t = 센서 시각, lag = L(NaN = 없음). NaN 은 아무것도 바꾸지 않는다(닫힌 문을 처음으로 돌리는 건 호출자 몫 — reset).
    Edge update(double t, double lag)
    {
        if (!enabled())
        {
            // 켜져 있다가 꺼지면(설정 다시 읽기) 연다 — 꺼진 문이 닫힌 채 남지 않게
            if (!closed_)
                return Edge::kNone;
            closed_ = false;
            return Edge::kOpened;
        }
        if (std::isnan(lag))
            return Edge::kNone;
        if (closed_)
        {
            if (lag > max_lag_)
                max_lag_ = lag;
            if (lag <= max_s_ - kReleaseMarginS)
            {
                closed_ = false;
                return Edge::kOpened;
            }
            return Edge::kNone;
        }
        if (lag > max_s_)
        {
            closed_  = true;
            since_t_ = t;
            max_lag_ = lag;
            ++count_;
            return Edge::kClosed;
        }
        return Edge::kNone;
    }

    // 닫힘 상태만 처음으로(재시작). 누적 횟수와 마지막 닫힘의 시작·최대는 남긴다(끝 줄을 찍는 데 쓴다).
    void reset() { closed_ = false; }

    bool   closed() const { return closed_; }
    long   count() const { return count_; }       // 만든 뒤 닫힌 횟수
    double sinceT() const { return since_t_; }    // 지금(또는 마지막) 닫힘이 시작된 센서 시각
    double maxLag() const { return max_lag_; }    // 지금(또는 마지막) 닫힘 동안 최대 L

  private:
    double max_s_;
    bool   closed_{false};
    double since_t_{0.0};
    double max_lag_{0.0};
    long   count_{0};
};

// 진짜 문 — Gate 에 경고 시점과 건너뛴 발행 수를 붙인다(로그 출력·발행은 호출자 몫).
class PublishGate
{
  public:
    enum class Event
    {
        kNone,
        kCut,         // 막 닫힘 — 1회 경고
        kStillCut,    // 닫힌 채 경고 주기가 지남
        kRecovered,   // 막 열림(L 이 복귀선 아래로)
        kRestartEnd,  // 닫힌 채 L 이 사라짐(재시작 요청·clearState) — 처음으로 돌림
    };

    void   setMaxS(double max_s) { gate_.setMaxS(max_s); }
    double maxS() const { return gate_.maxS(); }

    Event update(double t, double lag)
    {
        if (std::isnan(lag))
        {
            if (!gate_.closed())
                return Event::kNone;
            gate_.reset();
            // 끝 = 직전 정상 표본 — 재시작을 부른 표본은 시각이 뛰었을 수 있어(앞·뒤로 수 s) 길이를 엉터리로 만든다
            end_t_ = last_valid_t_;
            return Event::kRestartEnd;
        }
        last_valid_t_ = t;
        switch (gate_.update(t, lag))
        {
        case Edge::kClosed:
            last_warn_t_  = t;
            blocked_this_ = 0;
            return Event::kCut;
        case Edge::kOpened:
            end_t_ = t;
            return Event::kRecovered;
        case Edge::kNone:
            break;
        }
        // 센서 시각이 뒤로 가도(재생 되감기) 경고가 숨지 않게 차의 절댓값으로 잰다
        if (gate_.closed() && std::fabs(t - last_warn_t_) >= kStillWarnPeriodS)
        {
            last_warn_t_ = t;
            return Event::kStillCut;
        }
        return Event::kNone;
    }

    // 이 문 때문에 발행을 건너뛴 표본 하나(예측이 도는 동안만 호출)
    void noteBlocked()
    {
        ++blocked_this_;
        ++blocked_total_;
    }

    bool   closed() const { return gate_.closed(); }
    long   cutCount() const { return gate_.count(); }   // 프로세스 시작 뒤 닫힌 횟수
    long   blockedThis() const { return blocked_this_; }  // 지금(또는 마지막) 닫힘 동안 건너뛴 발행 수
    long   blockedTotal() const { return blocked_total_; }
    double sinceT() const { return gate_.sinceT(); }
    double maxLag() const { return gate_.maxLag(); }
    // 방금 끝난 닫힘의 길이 [센서 s] — kRecovered·kRestartEnd 직후에만 뜻이 있다
    double lastLengthS() const { return end_t_ - gate_.sinceT(); }

  private:
    Gate   gate_;
    double last_warn_t_{0.0};
    double last_valid_t_{0.0};  // 마지막으로 L 이 있던 표본 시각
    double end_t_{0.0};
    long   blocked_this_{0};
    long   blocked_total_{0};
};

// 60 s 창 하나의 셈. lag_n == 0(L 표본 없음)이면 L 에 달린 칸은 '-' 로 찍는다.
struct WindowStats
{
    double t_end{0.0};
    long   lag_n{0};
    double max_lag{0.0};
    double over2_s{0.0}, over3_s{0.0};
    int    sh_n[kNumShadow]{};     // 이 창에서 '시작한' 닫힘 수
    double sh_s[kNumShadow]{};     // 이 창 안에서 닫혀 있던 시간(앞 창에서 이어진 닫힘 포함)
    double img_s{0.0};             // 예측이 도는데 영상 문이 닫혀 있던 시간(밀림 셈과 겹쳐도 빼지 않고 따로)
    double init_s{0.0};            // NON_LINEAR 가 아니던 시간
    double reset_s{0.0};           // 재시작 요청 중이던 시간
};

// 끝난 그림자 닫힘 하나(줄을 남기는 4.0·5.0 만)
struct ClosureEnd
{
    int    shadow{0};
    double start_t{0.0};
    double len_s{0.0};
    double max_lag{0.0};
    bool   restart{false};  // true = 해가 사라져 끝남(재시작), false = L 이 복귀선 아래로
};

// 늘 켜 두는 감시: 그림자 문 4개 + 60 s 창 셈. IMU 표본마다 한 번, 진짜 문과 같은 자리에서 부른다.
class Monitor
{
  public:
    struct Input
    {
        double t{0.0};
        double lag{std::numeric_limits<double>::quiet_NaN()};
        bool   img_cut{false};
        bool   initializing{false};
        bool   resetting{false};
    };
    struct Output
    {
        int         n_ends{0};
        ClosureEnd  ends[kNumShadow];
        bool        window_done{false};
        WindowStats window;
    };

    Output onSample(const Input &in)
    {
        Output out;
        if (!std::isfinite(in.t))
            return out;
        // 처음이거나 센서 시각이 직전 표본보다 뒤로 갔으면(재생 되감기·시계 역행) 창을 새로 연다 — 버린 창은 찍지 않는다.
        //   창 안 역행을 그냥 두면 되짚은 구간을 두 번 센다.
        if (!has_window_ || in.t < win_start_ || (!std::isnan(prev_t_) && in.t < prev_t_))
        {
            has_window_ = true;
            win_start_  = in.t;
            cur_        = WindowStats{};
            prev_t_     = std::numeric_limits<double>::quiet_NaN();
        }
        double dt = 0.0;
        if (!std::isnan(prev_t_))
        {
            const double d = in.t - prev_t_;
            if (d > 0.0 && d <= kMaxSampleDtS)
                dt = d;
        }
        prev_t_ = in.t;

        // 간격(prev, t] 은 이 표본에서 판정한 상태로 센다(오른쪽 끝 규칙) — 진짜 문도 이 표본의 판정으로 발행을 정한다.
        const bool has_lag = !std::isnan(in.lag);
        for (int i = 0; i < kNumShadow; ++i)
        {
            Gate &g = shadows_[i];
            if (!has_lag)
            {
                if (g.closed())
                {
                    // 끝 = 직전 정상 표본(L 이 있던 마지막 표본) — 이 표본 시각은 뛰었을 수 있다
                    if (i >= kFirstLoggedShadow)
                        out.ends[out.n_ends++] =
                            ClosureEnd{i, g.sinceT(), last_lag_t_ - g.sinceT(), g.maxLag(), true};
                    g.reset();
                }
                continue;
            }
            const Edge e = g.update(in.t, in.lag);
            if (e == Edge::kClosed)
                ++cur_.sh_n[i];
            else if (e == Edge::kOpened && i >= kFirstLoggedShadow)
                out.ends[out.n_ends++] = ClosureEnd{i, g.sinceT(), in.t - g.sinceT(), g.maxLag(), false};
            if (g.closed())
                cur_.sh_s[i] += dt;
        }
        if (has_lag)
        {
            last_lag_t_ = in.t;
            if (cur_.lag_n == 0 || in.lag > cur_.max_lag)
                cur_.max_lag = in.lag;
            ++cur_.lag_n;
            if (in.lag > kOver2S)
                cur_.over2_s += dt;
            if (in.lag > kOver3S)
                cur_.over3_s += dt;
        }
        if (in.img_cut)
            cur_.img_s += dt;
        if (in.initializing)
            cur_.init_s += dt;
        if (in.resetting)
            cur_.reset_s += dt;

        // 창 끝 = 이 표본 시각, 다음 창 시작도 같은 시각 — 창이 빈틈 없이 이어져 줄의 t= 만으로 경계를 맞출 수 있다
        if (in.t - win_start_ >= kWindowS)
        {
            cur_.t_end      = in.t;
            out.window_done = true;
            out.window      = cur_;
            cur_            = WindowStats{};
            win_start_      = in.t;
        }
        return out;
    }

    const Gate &shadow(int i) const { return shadows_[i]; }

  private:
    Gate        shadows_[kNumShadow]{Gate(kShadowMaxS[0]), Gate(kShadowMaxS[1]), Gate(kShadowMaxS[2]),
                                     Gate(kShadowMaxS[3])};
    bool        has_window_{false};
    double      win_start_{0.0};
    double      prev_t_{std::numeric_limits<double>::quiet_NaN()};
    double      last_lag_t_{0.0};  // 마지막으로 L 이 있던 표본 시각
    WindowStats cur_;
};

// ---- 줄 형식(gtest 가 글자를 고정한다) ----

inline std::string windowLine(const WindowStats &w)
{
    char buf[512];
    if (w.lag_n == 0)
        std::snprintf(buf, sizeof(buf),
                      "[HF-LAG] 60s t=%.3f max=- over2=- over3=- sh2=- sh3=- sh4=- sh5=- img=%.1f init=%.1f "
                      "reset=%.1f",
                      w.t_end, w.img_s, w.init_s, w.reset_s);
    else
        std::snprintf(buf, sizeof(buf),
                      "[HF-LAG] 60s t=%.3f max=%.2f over2=%.1f over3=%.1f sh2=%d/%.1f sh3=%d/%.1f sh4=%d/%.1f "
                      "sh5=%d/%.1f img=%.1f init=%.1f reset=%.1f",
                      w.t_end, w.max_lag, w.over2_s, w.over3_s, w.sh_n[0], w.sh_s[0], w.sh_n[1], w.sh_s[1],
                      w.sh_n[2], w.sh_s[2], w.sh_n[3], w.sh_s[3], w.img_s, w.init_s, w.reset_s);
    return buf;
}

// name = 그림자4·그림자5·문
inline std::string closureLine(const char *name, double start_t, double len_s, double max_lag, bool restart)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf), "[HF-LAG] 닫힘 %s t=%.3f 길이=%.2f 최대=%.2f 끝=%s", name, start_t, len_s,
                  max_lag, restart ? "재시작" : "복귀");
    return buf;
}

inline std::string lagCutLine(double lag, double max_s, long count)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "[HF-LAG] 밀림 끊김: L=%.2f s(상한 %.1f s) → imu_propagate·HF TF 발행 중단(누적 %ld회)", lag,
                  max_s, count);
    return buf;
}

// '끊김 지속' 글자를 쓰지 않는다 — 옛 도구 stuck_watch.py 가 로그 전체에서 그 글자를 찾아 영상 끊김으로 본다
inline std::string lagStillLine(double lag, long blocked_total)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf), "[HF-LAG] 밀림 문 닫힘 지속: L=%.1f s, 건너뛴 발행 누적 %ld개", lag, blocked_total);
    return buf;
}

// image_cut = 그 순간 영상 문이 닫혀 있음 → 발행은 영상이 돌아온 뒤에야 다시 나간다
inline std::string lagRecoveredLine(double lag, double len_s, long blocked_this, double max_lag, bool image_cut)
{
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "[HF-LAG] 밀림 복귀: L=%.2f s → 발행 재개(%.1f s 동안 중단, 건너뛴 발행 %ld개, 그동안 최대 L=%.2f s)%s",
                  lag, len_s, blocked_this, max_lag, image_cut ? " (영상 문 닫힘 — 발행은 영상 복귀 뒤)" : "");
    return buf;
}

// 영상 문(hf_image_gate) 복귀 줄. 밀림 문이 열려 있으면(끔 포함) 옛 글자 그대로다 — 옛 분석 도구가 '영상 복귀' 를 센다.
inline std::string imageRecoveredLine(double len_s, long blocked_total, bool lag_closed)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf), "[HF-GATE] 영상 복귀: 발행 재개(%.1f s 동안 중단, 건너뛴 발행 누적 %ld개)%s", len_s,
                  blocked_total, lag_closed ? " (밀림 문 닫힘 — 발행은 아직)" : "");
    return buf;
}

}  // namespace hf_lag_gate
