# Robotics Control Lab

접촉 측정과 힘 기반 조작을 실험하고 기록하는 개인 로보틱스 포트폴리오입니다.

> **상태: 기획 / 구현 전 (Planned)**
> 현재는 프로젝트 명세와 초기 폴더 구조만 준비되어 있습니다. 실행 가능한 로봇 제어 코드, 실험 데이터, 성능 수치, 데모 영상은 아직 없습니다.

## 프로젝트

| 프로젝트 | 목표 | 상태 |
| --- | --- | --- |
| [01 · 금속 블록 측정 → 레고 재현](projects/01-contact-height-to-lego/README.md) | 접촉으로 금속 블록의 높이를 측정하고 레고 층수로 변환해 재현 | 기획 / 미구현 |
| [02 · 힘 기반 컵 파지 및 간격 배치](projects/02-force-guided-cup-spacing/README.md) | 여러 컵을 안정적으로 파지·이송하고 목표 간격으로 배치 | 기획 / 미구현 |

각 프로젝트에서 문제 정의 → 제어 설계 → 실험 → 오차 분석 → 개선 과정을 남깁니다. 완료된 결과는 실제 검증 자료가 생긴 뒤 추가합니다.

## 저장소 구조

```text
robotics-control-lab/
├── projects/
│   ├── 01-contact-height-to-lego/
│   │   ├── README.md
│   │   ├── src/             # 향후 프로젝트 구현
│   │   ├── configs/         # 장비 확인 후 작성할 설정
│   │   └── experiments/     # 향후 실험별 기록
│   └── 02-force-guided-cup-spacing/
│       ├── README.md
│       ├── src/
│       ├── configs/
│       └── experiments/
├── common/
│   ├── interfaces/          # 로봇·그리퍼·센서 연동 경계
│   ├── motion/              # 이동·좌표 변환
│   ├── force_control/       # 접촉 감지·힘 신호 처리
│   └── logging/             # 실험 로그
├── docs/
│   ├── roadmap.md
│   ├── hardware.md
│   └── templates/           # 프로젝트·실험 기록 양식
├── ideas/                  # 향후 아이디어
└── media/                  # 검증 후 추가할 사진·영상
```

## 시작하기

1. [장비 확인 문서](docs/hardware.md)에 사용 가능한 로봇, 그리퍼, 센서를 기록합니다.
2. 각 프로젝트의 README에서 목표·입출력·미정 항목을 구체화합니다.
3. 한 지점 접촉 측정 또는 컵 한 개 파지부터 검증합니다.
4. [실험 기록 양식](docs/templates/experiment.md)으로 설정값, 실패, 결과를 남깁니다.
5. 공통으로 검증한 기능만 `common/`으로 옮깁니다.

**현재 설치·실행 명령은 없습니다.** 언어, SDK, ROS 사용 여부와 의존성은 장비 확인 후 정합니다.

## 기록 원칙

- 계획, 시뮬레이션, 실제 장비 실험을 구분합니다.
- 측정값에는 단위·좌표계·기준면·장비 설정을 함께 기록합니다.
- 성공 장면과 함께 실패 원인, 재현 조건, 개선 내용을 남깁니다.
- 비밀번호, 토큰, 장비 접속 정보, 수업 배포 원본 자료는 올리지 않습니다.

다음 작업은 [로드맵](docs/roadmap.md), 추가 주제는 [아이디어 목록](ideas/README.md)을 참고하세요.
