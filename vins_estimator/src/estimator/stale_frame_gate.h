#pragma once

#include <algorithm>

// [SW1-2155 E-1] 재시작 뒤 '묵은 프레임' 버리기 — 순수 판정(헤더-only, gtest 대상)
//
// 배경: 재시작(실패 재부팅·GAP-RESET·image discontinue)은 IMU 버퍼를 비우지만, 뒷단이 밀려 쌓인
//   프레임(img_buf → 트래커 → feature_buf)은 남는다. 그 프레임들은 남은 IMU 첫 표본보다 오래돼
//   getIMUInterval 이 '다음 표본 1개'를 거짓 dt 로 되풀이 돌려주고, 묵은 프레임마다 그걸 적분했다
//   (11-30 #3: 밀림 4.7 s → 묵은 프레임 약 43장 → 22 km 발산).
// 처방: 새 세션의 첫 처리 전(initFirstPoseFlag 거짓)에만, 프레임 시각(헤더 + td)이 IMU 버퍼 맨 앞
//   표본보다 이르면 그 프레임을 통째로 버린다. 첫 처리 뒤에는 절대 버리지 않는다.
namespace stale_frame_gate
{

constexpr int kWaitImuSleepMs     = 2;     // IMU 첫 표본을 기다릴 때 쉬는 간격(기존 IMU 대기와 같은 값)
constexpr int kDropWarnThrottleMs = 2000;  // '버리는 중' 경고 최소 간격

enum class Decision
{
    kProcess,  // 평소처럼 처리
    kWaitImu,  // IMU 표본이 아직 없음 — 조금 쉬고 다시 판정
    kDrop,     // IMU 첫 표본보다 오래된 프레임 — 버림
};

// enabled = STALE_FRAME_DROP && USE_IMU, first_pose_done = initFirstPoseFlag.
// ⚠️배선의 정본은 processImage 의 바깥 if(같은 조건) — 조건을 바꿀 때 두 곳을 함께 고친다.
// oldest_imu_t 는 imu_empty 가 거짓일 때만 의미가 있다.
inline Decision decide(bool enabled, bool first_pose_done, bool imu_empty, double frame_t,
                       double oldest_imu_t)
{
    if (!enabled || first_pose_done)
        return Decision::kProcess;
    if (imu_empty)
        return Decision::kWaitImu;
    if (frame_t < oldest_imu_t)
        return Decision::kDrop;
    return Decision::kProcess;  // 같은 시각은 처리(그 표본을 lookahead 로 정상 적분)
}

// 버린 프레임 세기 — 요약 로그 한 줄용. 버리는 도중 clearState 가 다시 와도 이어 센다.
// wall_s 는 호출부가 읽은 단조(steady) 시계 초 — 순수하게 두려고 시계는 여기서 읽지 않는다.
class DropTally
{
public:
    void add(double frame_t, double oldest_imu_t, double wall_s)
    {
        if (count_ == 0)
        {
            first_frame_t_ = frame_t;
            first_wall_s_  = wall_s;
        }
        last_frame_t_ = frame_t;
        max_lag_s_    = (count_ == 0) ? (oldest_imu_t - frame_t)
                                      : std::max(max_lag_s_, oldest_imu_t - frame_t);
        ++count_;
    }

    int    count() const { return count_; }
    bool   hasDrops() const { return count_ > 0; }  // 0장이면 요약을 찍지 않는다
    double firstFrameT() const { return first_frame_t_; }
    double lastFrameT() const { return last_frame_t_; }
    double maxLagS() const { return max_lag_s_; }  // max(IMU 첫 표본 − 프레임 시각)
    // 첫 버림부터 now_wall_s 까지 걸린 벽시계 시간 — 버리는 동안 로봇이 움직인 몫을 가늠하는 값
    double drainWallS(double now_wall_s) const { return count_ > 0 ? now_wall_s - first_wall_s_ : 0.0; }

    void reset() { *this = DropTally{}; }

private:
    int    count_{0};
    double first_frame_t_{0.0};
    double last_frame_t_{0.0};
    double max_lag_s_{0.0};
    double first_wall_s_{0.0};
};

}  // namespace stale_frame_gate
