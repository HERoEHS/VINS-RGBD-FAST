# 위치 터미널 출력 스위치 `VINS_PRINT_POSITION` (2026-12-18)

`vins_estimator/src/utility/visualization.cpp` 의 `printStatistics()` 는 최적화가 돌 때마다
`position: x, y, z` 를 줄바꿈 없이 `\r`(같은 줄 덮어쓰기)로 찍는다. 터미널에서 손으로 띄울 때 보기 좋은 출력이다.

- **기본 꺼짐.** 환경변수 `VINS_PRINT_POSITION` 이 있을 때만 찍는다(값은 보지 않음, 있기만 하면 켬).
  ```bash
  VINS_PRINT_POSITION=1 ros2 launch ...   # 터미널에서 위치를 보고 싶을 때
  ```
- **왜 기본을 껐나:** 서비스(systemd)로 돌면 journald 가 `\r` 이 섞인 줄을 글자가 아닌 덩어리(`[N blob data]`)로 저장한다.
  읽을 수 없고 양만 많다 — edieOS .125(12-17) 이번 부팅 186분 동안 5,935줄, 전체 journal 의 11 %.
- 위치 계산·토픽 발행·다른 로그는 그대로다. 같은 꼴의 진단 스위치: `VINS_SLIDE_DIST_LOG`, `VINS_BG_LOG` 등(estimator.cpp).
- launch 가 `emulate_tty=True` 라 `isatty()` 로 터미널을 가르는 방법은 통하지 않아 환경변수로 둔다.
