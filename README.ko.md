# SG2 · 자동 제어와 수동 조작 전환

`ai_worker` · `rl_intern_sg2` · [영문 README](README.md) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.md#system-architecture)

수동 조작을 시작할 때 이전 목표를 재사용하면 그동안 자동으로 움직인 거리가 명령에 섞일 수 있습니다. 브리지는 대기 중에도 **실제 관절값으로 기준 자세를 갱신**하고, 자동으로 복귀할 때는 남은 수동 궤적을 취소합니다.

[![SG2 · 수동 개입 전후의 관절 기준 동기화](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **기준 동기화** · 브리지가 팔로워의 관절 피드백과 현재 제어원을 확인합니다. 대기 중 최신 자세로 기준을 맞춰 이전 수동 조작의 마지막 목표가 다시 적용되지 않게 합니다.
2. **제어권 선택** · 리더가 기준점에서 움직인 만큼을 팔 목표로 변환합니다. 중재기는 정책과 수동 입력을 따로 받고 요청한 모드에 필요한 양팔 명령이 유효하고 최신인지 검사합니다.
3. **실행과 복귀** · 선택된 명령이 팔로워에 전달되고 실제 관절값이 브리지로 돌아옵니다. 자동 제어로 복귀할 때는 남은 수동 궤적을 취소한 뒤 제어원을 전환합니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TD
    A["Mini Leader"] --> B["Relative pose bridge"]
    B --> C{"Active command source"}
    D["Policy targets"] --> C
    C -->|selected target| E["SG2 follower"]
    E -->|measured pose| B
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,D source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class C decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E result
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

[`compatibility_bridge.py`](official_relative_teleop/scripts/compatibility_bridge.py) · [`command_source_arbiter.py`](ffw_bringup/ffw_bringup/command_source_arbiter.py) · [`waypoint_curve_generator.py`](waypoint_telep/scripts/waypoint_curve_generator.py) · [`waypoint_telep.launch.py`](waypoint_telep/launch/waypoint_telep.launch.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch rl_intern_sg2 --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

저장소 루트에서 실행합니다.

```bash
python3 -m pytest -q waypoint_telep/test/test_curve_generator.py
```

Ubuntu에서 NumPy, PyKDL, pytest로 보조 경로 생성기 테스트 38개를 실행합니다. 실시간 제어권 전환은 ROS 2 피드백과 중재기를 연결해 따로 확인해야 합니다.

[전체 실행 환경과 기여 내역](README.md)
