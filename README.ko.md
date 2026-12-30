# F2 · 양팔 경로 계획

`ai_worker` · `rl_intern` · [영문 README](README.md) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.md#system-architecture)

기준점과 속도를 바꾸면 양팔의 관절 경로를 다시 계산합니다. **`publish_enabled:=false`로 미리보기**를 실행하면 팔로워에 명령을 보내지 않고 경로를 검토할 수 있습니다. 실제 작업대의 충돌 여유는 별도로 확인합니다.

[![F2 · 양팔 경로 계산과 명령 발행 조건](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **기준점 편집** · 브라우저에서 왼팔과 오른팔의 기준점을 지정합니다. 구간별 속도와 정지 시간을 조절해 각 팔이 언제 움직이고 멈출지 정합니다.
2. **경로 계산** · 곡선 생성기가 기준점 사이의 위치와 방향을 보간합니다. 로봇 모델과 현재 상태를 이용해 중간 자세를 관절각으로 풀어 경로를 미리 확인합니다.
3. **출력 결정** · `publish_enabled:=false`이면 미리보기에서 끝납니다. 발행을 허용한 실행 경로에서만 팔로워에 목표가 전달됩니다. 보간 시험과 실제 작업대의 충돌 여유 확인은 별도입니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

```mermaid
flowchart TD
    A["Left and right anchors"] --> B["Curve generator"]
    B --> C["Joint path preview"]
    C --> D{"Publishing enabled?"}
    D -->|No| E["Preview only"]
    D -->|Yes| F["Follower targets"]
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class D decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E,F result
```

</details>

<details>
<summary>관련 소스와 인터페이스</summary>

[`waypoint_telep_ui.py`](waypoint_telep/scripts/waypoint_telep_ui.py) · [`waypoint_curve_generator.py`](waypoint_telep/scripts/waypoint_curve_generator.py) · [`waypoint_telep.launch.py`](waypoint_telep/launch/waypoint_telep.launch.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch rl_intern --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

저장소 루트에서 실행합니다.

```bash
python3 -m pytest -q waypoint_telep/test/test_curve_generator.py
```

Ubuntu에서 NumPy, PyKDL, pytest가 필요합니다. 보간 테스트 38개를 실행하며 로봇에는 명령을 보내지 않습니다.

[전체 실행 환경과 기여 내역](README.md)
