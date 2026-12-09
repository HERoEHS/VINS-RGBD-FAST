# 밀림 상한 — VINS 뒷단이 밀리면 줄 앞의 오래된 프레임 건너뛰기 (SW1-2155 E-4, 2026-12-09)

> 설계 정본: `bag/analysis/vins_reinit_20261130/fix_lag_cap/DESIGN.md`(v0.3, critic 2라운드 — 2차 APPROVE with edits).
> 코드: `vins_estimator/src/utility/lag_cap.h`(순수 판정·줄 도우미·60 s 기록·줄 형식), `estimator_nodelet.cpp` `process()`(뒷단 배선),
> `Estimator::latest_imu_t_`·`lagPop`(최신 IMU 시각), `parameters.cpp` `LAG_CAP_S`.
> 이웃: [HF_LAG_GATE.md](HF_LAG_GATE.md)(E-2 밀림 문 — 밀린 결과를 안 내보내는 안전장치). E-4 는 애초에 덜 밀리게 하는 뿌리 쪽이다.

## 1. 왜 (문제 → 원인)

- VINS 는 사진이 들어오면 ① 트래커가 특징점을 뽑아 줄(`feature_buf`)에 세우고 ② 뒷단이 줄 맨 앞부터 하나씩 꺼내 위치를 푼다.
- 로봇 CPU 가 바쁘면 ②가 ①을 조금 못 따라간다. 4호기 따라가기 녹화에서 뒷단은 들어오는 속도의 98.6 % 로만 처리했고,
  이 1.4 % 차이가 몇 분 동안 쌓여 답이 5.7 s 늦어졌다. 11-30 재초기화 #2·#3 의 뿌리는 "뒷단 21 s 밀림"이었다. 줄엔 길이 제한도 버리기도 없다.
- 비유: 밀린 우편을 하나씩 다 읽는 대신, 너무 오래된 광고지는 버리고 최근 편지부터 읽기. 가장 최근 편지는 늘 읽는다.

## 2. 무엇을 하나

### 2-1. 꺼낼 때 밀림 L_pop
- `L_pop = latest_imu_t_ − (프레임 헤더 + td)` — E-2 의 L 과 같은 시계(센서 시각, 재생 배속과 무관).
- `latest_imu_t_` 는 `Estimator::inputIMU`(IMU 콜백 스레드)가 표본마다 쓰는 `std::atomic<double>`, 처음 NaN.
  nodelet 의 옛 `last_imu_t` 는 IMU 콜백과 트래커(영상 불연속 때 0)가 둘 다 쓰므로 다시 쓰지 않았다. `clearState` 는 건드리지 않는다.
- IMU 가 아직 없으면 NaN → 늘 처리.

### 2-2. 규칙 — 사유 하나 (`lag_cap::decide`, 위에서부터 처음 맞는 것)

| # | 사유 | 조건 | 결과 |
|---|---|---|---|
| 1 | `kOff` | 상한 0(또는 0.3 미만) | 처리. 기록은 **그림자 상한 1.0 s** 로 2~7 을 셈만 |
| 2 | `kUnderCap` | `L_pop ≤ 상한` 또는 NaN | 처리 |
| 3 | `kKeepInit` | `solver_flag != NON_LINEAR`(초기화 중) | 처리 — init·[INIT-DIAG] 그대로 |
| 4 | `kKeepReset` | 재시작 요청 중 | 처리(다음 바퀴의 `consumeResetRequest` 가 정리) — 셈용 칸 |
| 5 | `kKeepLast` | 줄에 더 새 프레임이 없음 | 처리 — **가장 새 프레임은 늘 계산**(멈추지 않음) |
| 6 | `kKeepGap` | 줄의 다음 프레임 헤더 − 마지막 처리 프레임 헤더 > 1.0 s | 처리 — **간격 지킴** |
| 7 | `kSkip` | 위에 안 걸리고 `L_pop > 상한` | 건너뜀(`inputDepth`·`processImage`·발행 모두 안 함), 줄의 다음 프레임으로 되풀이 |

- 간격 지킴 1.0 s(상수, 스위치 아님)의 까닭: 정지 판정은 두 처리 사진 사이 바퀴 평균 속도(< 0.02 m/s)로 하므로 칸이 길수록
  '서 있음'으로 잘못 묶일 때 크기가 커진다(0.02 m/s × 1 s = 2 cm·1.15°, 평소 칸 0.14 s 면 0.3 cm·0.16°). 트래커도 1.0 s 넘는
  틈을 '끊긴 영상'으로 본다(`estimator_nodelet.cpp` 영상 불연속 검사). 시각은 헤더(td 뺌)로 잰다.
  "마지막 처리 프레임"은 `processImage` 를 부를 때마다(INITIAL 포함) 갱신한다. 모르면(NaN) 지킴 쪽으로 본다.
- 긴 멈춤 뒤에는 간격 지킴 때문에 약 1.0 s 마다 한 장씩 처리하며 따라잡는다(처리 0.1 s 면 약 10배 빠르게).
- 건너뛴 프레임 구간의 IMU·바퀴 표본은 다음 처리 프레임 구간에 그대로 들어간다 — `getIMUInterval`·`getWheelInterval` 은
  지난 처리 시각(`prevTime`) 이하만 버리기 때문. 특징 ID 는 트래커가 모든 프레임에서 이어 붙이므로 뒷단이 건너뛰어도 이어진다.

### 2-3. 자리와 잠금 (`process()`)
- 맨 앞을 꺼냄(꺼낼 때 줄 길이 기록) → `m_backend` 쥠 → `consumeResetRequest`(재시작이면 버림) → **여기서 판단** → relo → 깊이 → `processImage` → 발행.
- `m_backend` 를 쥔 뒤라 `solver_flag` 가 판단 도중 안 바뀐다(트래커 재시작 길도 `m_backend` 를 쥐고 바꾼다).
- 줄 엿보기와 꺼내기는 `m_feature` 를 **한 번 쥔 안에서 함께**(`lag_cap::takeFreshest`) — 트래커가 엿본 뒤 줄을 비우는 엇갈림이 끼지 못한다.
  줄이 비면 꺼낸 프레임을 처리한다. 잠금 순서는 `m_backend → m_feature`(`consumeResetRequest` 와 같음)뿐이다.
- 기록 줄은 `m_feature` 를 놓은 뒤 찍는다.

## 3. 로그 (로거 `vins_lag_cap`, INFO, 스위치와 무관하게 늘)

### 3-1. 60 s 요약 줄 (센서 시각 = 판단한 프레임 헤더 기준 60 s 마다)
```
[LAG-CAP] 60s t=… cap=… in=… done=… skipped=… would_skip=… done_L_max=… skip_L_min=… over_cap=… keep_init=… keep_reset=… keep_last=… keep_gap=… gap_max=… proc_p90=… q_max=…
```
| 칸 | 뜻 |
|---|---|
| `t` | 창 끝(이 시각의 프레임은 다음 창에 든다) |
| `cap` | 실제 상한(0.00 = 끔) |
| `in` | 판단한 프레임 수 = `done + skipped`(`consumeResetRequest` 가 버린 프레임은 판단 전이라 안 듦) |
| `done` / `skipped` | 처리 수 / 실제로 건너뛴 수(끄면 0) |
| `would_skip` | 끔일 때 그림자 상한 1.0 으로 `kSkip` 이었을 **건너뛸 후보 수**(켜면 `-`) — 켰을 때 실제 건너뜀보다 훨씬 많다(§3-1 아래) |
| `done_L_max` | 처리한 프레임만의 L_pop 최대 |
| `skip_L_min` | 건너뛴(끔이면 그림자 건너뜀) 프레임만의 L_pop 최소 — 켠 판에선 늘 `> cap` |
| `over_cap` | L_pop > 상한(끔이면 1.0)인데 처리한 수. 사유가 하나뿐이라 늘 `over_cap = keep_init + keep_reset + keep_last + keep_gap` |
| `gap_max` | 처리 사진 사이 헤더 간격 최대(NON_LINEAR 일 때 처리한 프레임만 — 재시작을 건넌 간격은 뺌) |
| `proc_p90` | `m_backend` 를 쥔 동안(판단·relo·깊이·`processImage`·발행) 벽시계 시간 p90 [s](가까운 순위) |
| `q_max` | 꺼낼 때 줄 길이 최대(그 프레임 포함) |
- 값이 없는 칸은 `-`. L 칸(`done_L_max`·`skip_L_min`·시작 줄 `L_pop`)은 소수 6자리, `cap` 은 3자리, 시간은 3자리.
  3자리로 찍으면 건너뛴 L 1.0004 가 `skip_L_min=1.000 cap=1.00` 으로 보여 '건너뛴 L > cap' 검사가 헛 불합격한다.
- 헤더 시각이 창 시작보다(또는 직전보다) 뒤로 가면(재생 되감기·재시작 뒤 시계 역행) 창을 새로 열고 버린 창은 찍지 않는다.
- 끈 채의 그림자 셈(`would_skip`)은 **건너뛸 후보 수**다 — 켜면 밀림이 상한에서 멈춰 실제 건너뜀은 훨씬 적다
  (흉내: 따라가기 후보 약 55 % vs 켰을 때 실제 2.6~2.8 %, 나가기·도킹 17 % vs 1 %). 후보 수를 '켰을 때 건너뜀'으로 읽지 않는다.

### 3-2. 판단 줄 (DEBUG — 평소엔 안 나옴)
```
[LAG-CAP] 판단 t=<헤더> L_pop=<소수 6자리> 사유=<기록용 사유> q=<줄 길이> 실제=<실제 사유>
```
- `under_cap` 이 아닌 판단마다 한 줄(켬·끔 그림자 모두). 사유 = 기록용(끔이면 그림자 1.0 s), 실제 = 실제로 한 일(끔이면 `off`).
- 기본 로그 수준(INFO)에서는 안 나오고 글자도 만들지 않는다. **재생에서는 `--log-level vins_lag_cap:=debug`** 로 켠다 —
  60 s 줄은 창이 끝나야 나오고 건너뛰기 끝 줄은 5 s 뒤에 나오므로, 판(bag)이 끝날 때 마지막 창·진행 중 구간이 안 찍힌다. 판단 줄은 하나하나 남는다.
- `m_feature` 를 놓은 뒤 찍는다.

### 3-3. 건너뛰기 구간 줄 (켰을 때만 — 실제 건너뜀)
```
[LAG-CAP] 건너뛰기 시작 t=<처음 건너뛴 프레임 헤더> L_pop=<그 L_pop> q=<그때 줄 길이>
[LAG-CAP] 건너뛰기 끝 t=<마지막 건너뛴 프레임 헤더> 동안=<마지막 − 처음 [s]> 건너뜀=<그 구간 수>
```
- 마지막 건너뜀 뒤 **5 s 동안 건너뜀이 없으면**(또는 시각이 뒤로 가면) 끝 줄을 낸다. 3 % 흩어진 건너뜀마다 줄이 나오지 않게.
  끝 줄은 그다음 판단한 프레임에서 나오므로 실제 줄 시각은 5 s 쯤 뒤다.

## 4. 스위치 `lag_cap_s` (vio_edie.yaml)

- **저장소 기본 1.0**(12-09 PC 재생 A/B 합격 뒤 사용자 결정 — 밀림 최대 14 s → 1.2 s, 정확도 손해 없음, 건너뜀 평균 6~11 %, 재초기화 예방은 확인 못 함;
  `bag/analysis/vins_reinit_20261130/fix_lag_cap/replay/RESULT.md`). 0 = 끔(옛 동작 — 새로 생기는 건 시작 줄과 60 s 줄뿐), 0.3 미만도 끔(시작 때 WARN), 키가 없으면 0.
- 시작 줄: `LAG_CAP_S: <값> (0 = 끔 — …)`.
- 추천 1.0(재생 A/B 뒤 사용자 결정, DESIGN §4-2·§6). 0.5 는 더 세게 묶지만 더 많이 건너뛴다.
- **되돌리기**: yaml `lag_cap_s: 0` + VINS 다시 켜기. 설치본 yaml 은 src 링크라 빌드 불필요.

## 5. 대가와 위험 (DESIGN §1-3·§5 요약)

- 흉내(녹화 5개, 상한 1.0): 도킹류 건너뜀 0 %, 나가기·도킹 0.9~1.0 %, 따라가기 13분 2.6~2.8 %, 처리 사진 사이 간격 최대 0.49 s.
  PC 재생 v16 4.5배 흉내 3.5~3.8 %. 11-30 사고 구성(실시간의 0.70~0.96배)이면 4~30 %.
- 위험: 빠른 회전 때 처리 간격이 커져 삼각측량·외곽값 판정이 달라질 수 있음, 긴 멈춤 직후 상한을 넘은 채 몇 장 처리(keep_gap),
  건너뛸 때 고빈도 기준 해가 앞으로 당겨짐, 트래커가 병목이면 건너뛸 것이 없음(keep_last·q_max 로 봄),
  STILL-DRIFT·정지 잠금·게이지 가드 민감도. → 재생 R1~R3 에서 확인한다(DESIGN §4-2).
- 로봇에서 볼 것: 시작 줄, `[LAG-CAP] 60s` 의 `skip_L_min > cap`·`over_cap = keep_* 합`·`skipped`·`gap_max`.
  `[HF-LAG] 60s` 의 max 는 다음 해 직전에 "상한 + 처리 시간 + 사진 간격"까지 오르는 값이라 합격선으로 안 쓴다.

## 6. 시험

- `test_lag_cap`(순수): 하한·경고(0·0.29·0.3·음수·NaN), L_pop = IMU − (헤더 + td)·NaN, 사유 진리표(7사유 우선순위, NaN, 상한 경계 `L == cap` 은 처리,
  간격 경계 1.0 s 는 건너뜀 허용·넘으면 지킴), 끔 = 그림자 1.0, 줄 도우미(가짜 줄: 상한 넘는 앞쪽만 잘림·가장 새 프레임 남음·INITIAL 안 자름·
  간격 지킴·끈 채 순서·개수 같음·트래커가 줄을 비운 직후 엿보기·재시작 요청 중·IMU 없음·긴 멈춤 뒤 따라잡기),
  60 s 창(켬·끔 셈, 창 경계, 되감기 새 창, 임의 사유에도 `over_cap = keep_* 합`·`in = done + skipped`), 줄 글자 고정(60 s·`-`·시작·끝·판단),
  상한 + 1e-4 로 건너뛴 프레임의 찍힌 `skip_L_min`·시작 줄 `L_pop` 이 찍힌 `cap` 보다 큼(`PrintedSkipLMinExceedsPrintedCap`).
- `test_lag_cap_wiring`(실물 Estimator, ros 격리): 건너뛴 프레임 구간의 IMU·바퀴 표본이 다음 처리 프레임 구간에 다 들어감
  (표본 수·dt 합·값×dt 합이 모두 처리한 쪽과 같음), `L_pop = latest_imu_t_ − (헤더 + td)`·IMU 없으면 NaN·clearState 가 안 지움,
  `lag_cap_s` 키 없음 = 0·0.3 미만 = 끔 + WARN·값 유지·배포 yaml = 1.0(`DeployedYamlIsOne`)·시작 줄.
- nodelet `process()` 는 실행 파일 안이라 시험 대상 라이브러리에 없다 — 판단·꺼내기는 시험하는 `lag_cap::takeFreshest` 를 그대로 부르고,
  배선 시험은 같은 도우미 + 실물 `Estimator::lagPop`·`processImage` 로 뒷단 한 바퀴를 흉내 낸다. 실제 배선은 재생 R1~R3 로 확인한다.
