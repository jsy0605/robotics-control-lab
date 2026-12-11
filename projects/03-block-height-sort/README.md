# 03 · 힘 제어 접촉으로 블록 높이 측정 후 정렬

> **상태: 구현 완료 · 실제 장비 검증 중**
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
2. 칸마다 `SCAN_START_Z`에서 베이스 -Z 방향으로 연속 힘 제어(`PROBE_FORCE`)를 걸어 내려갑니다.
3. Z축 힘 변화가 `TOUCH_THRESHOLD` 이상이면 접촉으로 판단하고, 그때의 TCP 높이를 기록합니다.
   - 시작 전 힘이나 토크가 남아 있거나, 측면 힘·토크가 한계를 넘거나, 타임아웃이 나면 실패로 처리합니다.
4. 측정한 높이로 정렬 순서를 정하고 순서대로 pick & place 합니다.
5. `BLOCK_MEASURE_ONLY=1`로 실행하면 측정만 하고 옮기지 않습니다.

## 버전별 성능

| 버전 | 변경 내용 | 사이클 타임 | 정렬 성공(9개) | 측정 오차 | 비고 |
| --- | --- | --- | --- | --- | --- |
| v1 | 수업 제출본 (PLACE_VEL 10, SCAN_VEL 80, 접근 PICK_VEL) | | | | |
| v2 | 속도 상향 (PLACE_VEL 30, SCAN_VEL 150, 접근 MOVE_VEL) | | | | 검증 전 |

- 사이클 타임: 첫 측정 시작부터 마지막 배치까지 걸린 시간
- 측정 오차: 별도 도구로 잰 높이와 비교한 값

## 실행

```bash
# 터미널 1
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=<robot_ip> port:=12345 model:=m0609
# 터미널 2
python3 src/block_sort.py            # 원본 과제 환경에서는 ros2 run rokey D_3_drl_block_pick_n_place
BLOCK_MEASURE_ONLY=1 python3 src/block_sort.py   # 측정만
```

## 폴더

- `src/block_sort.py`: 검증한 버전의 스냅샷 (개발은 과제 저장소에서 진행)
- `configs/`: 티칭 좌표와 파라미터 분리 예정
- `experiments/`: 실제 장비 실험 기록

[저장소 홈](../../README.md) · [실험 양식](../../docs/templates/experiment.md)
