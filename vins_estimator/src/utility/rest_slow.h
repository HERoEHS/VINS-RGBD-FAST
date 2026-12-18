#pragma once
// [SW1-2304] 충전 중 쉬기(v0.5) — 쉬는 동안 저속 유지 판단 순수 로직 (ROS·Eigen 없음, 헤더 단독)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.5.md
namespace rest_slow
{

// "rest" 이고 마지막 수신 나이 <= stale_s 가 hold_s 동안 연속이면 참.
// 그 밖(awake·모르는 글자·끊김·받은 적 없음)은 즉시 거짓이고 연속 기록도 0 으로 되돌린다.
class RestDecider
{
  public:
    struct Params
    {
        double stale_s = 2.0;  // 마지막 rest 신호가 이보다 오래되면 끊김으로 본다
        double hold_s  = 2.0;  // 조건이 이만큼 연속으로 참이어야 쉰다
    };

    void setParams(const Params &p) { p_ = p; }
    const Params &params() const { return p_; }

    // now_s: 단조 시계 [s]. last_is_rest: 마지막으로 받은 글자가 "rest" 인가.
    // has_last_recv=false 면 받은 적 없음. 반환값 = 지금 쉬어야 하는가.
    bool update(double now_s, bool last_is_rest, bool has_last_recv, double last_recv_s)
    {
        const bool signal_ok =
            last_is_rest && has_last_recv && (now_s - last_recv_s) <= p_.stale_s;
        if (!signal_ok)
        {
            // 끊김/받은 적 없음 = stale, awake/모르는 글자 = awake.
            exit_awake_ = !last_is_rest && has_last_recv;
            holding_    = false;
            want_       = false;
            return false;
        }
        if (!holding_)
        {
            holding_      = true;
            hold_start_s_ = now_s;
        }
        if (now_s - hold_start_s_ >= p_.hold_s)
            want_ = true;
        return want_;
    }

    bool wantPause() const { return want_; }
    // want 가 거짓일 때의 까닭 — true 면 "awake"(awake/모르는 글자), false 면 "stale"(끊김·모름)
    bool lastExitWasAwake() const { return exit_awake_; }

    void reset()
    {
        holding_      = false;
        hold_start_s_ = 0.0;
        want_         = false;
        exit_awake_   = false;
    }

  private:
    Params p_;
    bool   holding_      = false;
    double hold_start_s_ = 0.0;
    bool   want_         = false;
    bool   exit_awake_   = false;
};

// 쉬는 동안(enable ∧ want ∧ 해 섬)에만 받기 상한을 slow_hz 로 낮춘다.
// 지금 저속으로 받을지. 해가 선 뒤 grace_s 동안은 평소 주기 — 막 초기화된 상태를 10 Hz 로 수렴시키려고
//   (쉬는 중 VINS 가 스스로 재부팅한 뒤 곧바로 1 Hz 로 가면 수렴이 늦다, 코드 critic v0.5 열린 질문).
inline bool RestSlowWanted(bool enable, bool want, bool nonlinear, double nonlinear_age_s,
                           double grace_s)
{
    return enable && want && nonlinear && nonlinear_age_s >= grace_s;
}

// 저속 동안의 받기 판정 = "마지막으로 받은 장에서 1/hz 초가 지났나"(간격 문).
//   평균식 제한기(FrontendRateLimiter)는 ① 반올림 때문에 1.0 이 실제 1.5 장/s 가 되고 ② 특징 0 개인 장에서
//   기준을 새로 잡아(nodelet) 저속이 풀린다(어두운 방 충전) — 간격 문은 둘 다 없다.
//   last_admit_t <= 0(처음)이거나 시각이 거꾸로 가면 받는다.
inline bool SlowIntervalAdmit(double t, double last_admit_t, double hz)
{
    if (last_admit_t <= 0.0 || t < last_admit_t)
        return true;
    return (t - last_admit_t) >= (1.0 / hz) - 1e-6;
}

// rest_slow_hz 값 검사 — 0 이하·frontend_freq 이상이면 쓸모가 없거나 위험하다(음수면 0 장/s 로 트래커가 멈추고,
//   저속 켜짐이면 끊김 검사가 도착한 장 기준이라 되살릴 장치도 없다). 그러면 1.0 으로 둔다.
inline double SanitizeRestSlowHz(double hz, double frontend_freq, bool *fixed)
{
    const bool bad = !(hz > 0.0) || hz >= frontend_freq;
    if (fixed)
        *fixed = bad;
    return bad ? 1.0 : hz;
}

}  // namespace rest_slow
