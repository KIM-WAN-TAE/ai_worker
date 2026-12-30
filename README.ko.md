# AI Worker · SG2 시뮬레이션

`ai_worker` · `main` · [영문 README](README.md) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.md#system-architecture)

Gazebo에 SG2가 보이면 로봇 모델이 로드된 것입니다. **제어기가 명령을 실행했는지** 확인하려면 팔에 보낸 목표와 상태 발행기가 돌려주는 관절값을 비교합니다.

[![AI Worker · Gazebo에서 SG2 명령과 관절 상태 확인](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **시뮬레이터 구성** · 실행 파일이 월드와 로봇 모델을 선택합니다. 로봇 설명에서 링크와 관절을 읽어 Gazebo에 팔로워를 생성합니다.
2. **제어기 연결** · 컨트롤러 관리자가 관절 상태 발행기와 팔 제어기를 시작합니다. 조작기나 정책이 보낸 관절 궤적은 해당 팔 제어기를 거쳐 가상 관절에 적용됩니다.
3. **피드백 확인** · 상태 발행기가 실제 시뮬레이션 관절값을 돌려줍니다. 모델이 보이는데 움직이지 않으면 먼저 상태가 갱신되는지, 다음으로 명령이 제어기의 입력 토픽에 도착하는지 확인합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TD
    A["SG2 Gazebo launch"] --> B["Robot description"]
    B --> C["Simulated follower"]
    A --> D["Controller manager"]
    D -->|joint targets| C
    C -->|state| E["Joint state broadcaster"]
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E result
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

[`ffw_sg2_follower_ai_gazebo.launch.py`](ffw_bringup/launch/ffw_sg2_follower_ai_gazebo.launch.py) · [`ffw_description/`](ffw_description/) · [`ffw_robot_manager.cpp`](ffw_robot_manager/src/ffw_robot_manager.cpp) · [`ffw_teleop/`](ffw_teleop/)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

저장소 루트에서 실행합니다.

```bash
colcon list --base-paths . --names-only
```

ROS 2와 colcon이 설치된 환경에서 `ffw_bringup`, `ffw_description`, `ffw_robot_manager`가 목록에 있는지 확인합니다. 이 명령은 로봇을 구동하지 않습니다.

[전체 실행 환경과 기여 내역](README.md)
