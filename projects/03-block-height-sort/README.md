# 03 · 힘 제어 접촉으로 블록 높이 측정 후 정렬

> **상태: 실제 장비에서 9개 정렬 완주 (v3, 2026-12-11) · 반복 검증 중**
> 두산로보틱스 협동1 과정 과제를 바탕으로 한 프로젝트입니다. 아래 성능 표에서 비어 있는 칸은 아직 측정하지 않은 값입니다.

## 목표

3×3 격자(9칸)에 놓인 블록의 높이를 **힘 제어 접촉**으로 측정하고, 높이 순서대로 9개의 배치 칸에 옮깁니다.
[01 · 접촉 높이 측정](../01-contact-height-to-lego/README.md)의 접촉 측정을 실제 로봇에서 처음 검증하는 프로젝트입니다.

## 환경

| 항목 | 내용 |
| --- | --- |
| 로봇 | Doosan M0609 |
| 그리퍼 | OnRobot RG2 |
| 소프트웨어 | ROS 2 Jazzy, doosan-robot2 (DSR_ROBOT2 Python API) |
| 좌표계 | 베이스 좌표계 (DR_BASE), mm |

## 동작 흐름

1. 티칭한 네 꼭짓점을 이용해 집는 칸과 놓는 칸 3×3 격자를 보간합니다.
2. 칸 사이는 `SCAN_TRAVEL_Z`로 이동하고, 칸마다 `SCAN_START_Z`에서 베이스 -Z 방향으로 연속 힘 제어(`PROBE_FORCE`)를 걸어 내려갑니다.
3. Z축 힘 변화가 `TOUCH_THRESHOLD` 이상이면 접촉으로 판단하고, 그때의 TCP 높이를 기록합니다.
   - 시작 전 힘이나 토크가 남아 있거나, 측면 힘·토크가 한계를 넘거나, 타임아웃이 나면 실패로 처리합니다.
4. 측정한 높이로 정렬 순서를 정하고 순서대로 pick & place 합니다.
   - 이동 높이는 `TRANSFER_Z`와 측정한 가장 높은 블록 윗면 + `CARRY_CLEARANCE` 중 높은 쪽입니다.
   - 빠르게 움직이다가 바닥 위 마지막 `SLOW_ZONE`(10mm)만 느리게 내려갑니다.
   - 집기·놓기는 티칭 z(그리퍼 끝이 바닥에 닿는 높이)보다 `PICK_Z_OFFSET`·`PLACE_Z_OFFSET`만큼 위에서 합니다.
5. 놓은 블록은 `experiments/block_state.json`에 기록합니다. `src/block_reset.py`가 이 기록을 보고 블록을 집는 칸으로 되돌립니다.
6. `BLOCK_MEASURE_ONLY=1`로 실행하면 측정만 하고 옮기지 않습니다.
7. 실행마다 `experiments/<시각>-run.log`에 로그와 단계별 시간(`[TIME]`)을 남깁니다.

## 버전별 성능

| 버전 | 변경 내용 | 사이클 타임 | 정렬 성공(9개) | 측정 오차 | 비고 |
| --- | --- | --- | --- | --- | --- |
| v1 | 수업 제출본 (PLACE_VEL 10, SCAN_VEL 80, 접근 PICK_VEL) | | | | |
| v2 | 속도 상향 (PLACE_VEL 30, SCAN_VEL 150, 접근 MOVE_VEL) | – (측정 128.2s) | 실패 (블록 1에서 정지) | | 놓기 하강 중 바닥 접촉 추정 |
| v3 | 측정: 이동 높이 110, 힘 15N / 옮기기: 이동 높이 120, 마지막 10mm만 감속, 집기 +2mm·놓기 +5mm | **165.0~166.1s** (측정 약 74 + 옮기기 약 92) | 9/9 (완주 3회 / 3회) | | 높이 그룹 내 표준편차 0.27~0.41mm. 되돌리기(`block_reset.py`)는 검증 중 |

- 사이클 타임: 첫 측정 시작부터 마지막 배치까지 걸린 시간
- 측정 오차: 별도 도구로 잰 높이와 비교한 값
- 실험 기록: [2026-12-11 v2 검증과 v3 개선](experiments/2026-12-11-v2-v3-real-robot.md)

## 실행

```bash
# 터미널 1
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=<robot_ip> port:=12345 model:=m0609
# 터미널 2
python3 src/block_sort.py                        # 측정 → 정렬
BLOCK_MEASURE_ONLY=1 python3 src/block_sort.py   # 측정만
python3 src/block_reset.py                       # 놓은 블록을 집는 칸으로 섞어서 되돌림
BLOCK_RESET_SHUFFLE=0 python3 src/block_reset.py # 원래 칸으로 되돌림
```

- 놓는 칸에 블록이 남아 있다고 기록돼 있으면 정렬을 시작하지 않습니다. 손으로 치웠다면 `rm experiments/block_state.json`.
- `ros2 run rokey D_3_drl_block_pick_n_place`는 과제 패키지의 이전 코드(v1/v2)를 실행합니다.

## 폴더

- `src/block_sort.py`: 측정·정렬 (v3, 실제 장비 완주 버전). 과제 저장소의 코드보다 앞선 버전
- `src/block_reset.py`: 놓은 블록을 집는 칸으로 되돌리기
- `configs/`: 티칭 좌표와 파라미터 분리 예정
- `experiments/`: 실제 장비 실험 기록과 실행 로그

[저장소 홈](../../README.md) · [실험 양식](../../docs/templates/experiment.md)
