# 060 — 3D 기구 동역학 (NuriMultibody) 설계서

상태: 설계 초안 (2026-12-17). 사용자 승인 뒤 구현 계획 (작업 명세 060a~)을 쓴다.
구현: 검수 에이전트(Claude)가 클라우드에서 직접 한다 (사용자 결정 2026-12-17).

## 1. 인터뷰로 정한 의도

| 항목 | 내용 |
|---|---|
| 결과 | 새 패키지 `packages/NuriMultibody`. 3D 강체 기구를 블록으로 조립해 시간 응답을 푼다. |
| 기준 목록 | Simscape Multibody 블록을 하나씩 따라 만든다 (질문 1). |
| 관절 식 | 상대 좌표. 나무 구조는 Featherstone 방식, 닫힌 고리는 관절 하나를 잘라 구속식으로 닫는다 (질문 2). |
| 1D 연결 | 첫 묶음은 신호(PS) 입출력만. 관절 토크·힘 입력, 관절 센서 출력 (질문 3). |
| 첫 묶음 블록 | World Frame, Mechanism Configuration, Rigid Transform, Solid, Revolute, Prismatic, Spherical, Weld, 관절 구동·센서 (질문 4). |
| 검증 | 해석해·보존량 시험은 클라우드에서. Simscape 비교는 MATLAB 스크립트를 만들어 PC에서 실행. |
| 겹침 금지 | `packages/NuriNetwork` (묶음 8), `viewer/`, 장 해석 공통 기반 (SDF·옥트리)은 건드리지 않는다. |

## 2. 범위 밖 (다음 묶음)

- 다른 관절: Cylindrical, Universal, Gimbal, Planar, 6-DOF, Bushing, Rectangular, Pin Slot 등.
- 접촉, 마찰, 관절 한계 (hard stop), 관절 내부 스프링·감쇠.
- 1D 기계 네트워크와 물리 포트 연결 (Simscape의 Multibody 인터페이스 블록).
- 관절 운동 입력 (Motion: Provided by Input). 역동역학이 필요하다.
- 유연체, CAD 가져오기, 형상 파일.
- Transform Sensor, Inertia Sensor, External Force and Torque 블록.

## 3. 블록 목록과 Simscape 규약

모든 블록은 프레임 포트로 연결한다. 프레임은 원점과 직교 축 3개다.

| 블록 | 포트 | 매개변수 (Simscape 기본값) | 비고 |
|---|---|---|---|
| World Frame | W | 없음 | 관성 기준. 기구마다 정확히 하나. |
| Mechanism Configuration | (연결 묶음에 하나) | 중력 [0, 0, −9.80665] m/s² | 중력은 World 좌표로 준다. |
| Rigid Transform | B, F | 회전 (축-각, 회전 행렬, 또는 없음), 이동 [m] | F = B · T. 강체 연결이다. |
| Solid | R | 모양 (상자, 원기둥, 구), 밀도 1000 kg/m³ 또는 질량, 또는 직접 관성 (질량, 질량 중심, 관성 모멘트, 관성 곱) | 기준 프레임 R은 모양의 중심. 관성 곱 부호는 Simscape 정의를 따른다 (구현 전 확인). |
| Weld | B, F | 없음 | 자유도 0. Rigid Transform(항등)과 같다. |
| Revolute | B, F | 처음 각, 처음 각속도와 우선순위, 구동 토크 입력 여부, 센서 선택 | F가 B의 z축으로 돈다. 상태: q [rad], w [rad/s]. |
| Prismatic | B, F | 처음 위치·속도, 구동 힘 입력 여부, 센서 선택 | F가 B의 z축을 따라 움직인다. 상태: p [m], v [m/s]. |
| Spherical | B, F | 처음 자세 (사원수 또는 축-각), 처음 각속도 | 상태: 사원수 Q (4개), 각속도 w (3개, F 좌표). |
| 관절 구동 | 관절의 신호 입력 | 토크 [N·m] 또는 힘 [N] | 구동 방식 "Provided by Input"만. |
| 관절 센서 | 관절의 신호 출력 | q, w, b (가속도) / p, v, a / Q, w | Simscape 센서 선택과 같은 이름. |

- 강체 묶음: Rigid Transform과 Weld로 이어진 프레임은 한 물체에 속한다. 물체의 질량은 그 묶음에 붙은 Solid를 모두 더한다.
- 질량 없는 물체가 관절 끝에 남으면 오류를 낸다 (Simscape와 같은 "질량 없는 자유도" 검사).

## 4. 수식

### 4.1 공간 벡터 (Featherstone, Rigid Body Dynamics Algorithms, 2008)

- 공간 운동 벡터 v = [ω; v_O] (6개), 공간 힘 벡터 f = [n_O; f] (6개).
- 프레임 변환 X (6×6), 공간 관성 I = [Ic + m c̃ c̃ᵀ, m c̃; m c̃ᵀ, m 1].
- 관절 i: 운동 부분공간 S_i (6×n_i), 관절 변환 X_J(q_i), 속도 v_i = v_λ(i) + S_i q̇_i.

| 관절 | S | 위치 변수 | 비고 |
|---|---|---|---|
| Revolute | [0 0 1 0 0 0]ᵀ | q (1) | |
| Prismatic | [0 0 0 0 0 1]ᵀ | p (1) | |
| Spherical | [1₃; 0₃] | 사원수 Q (4), 속도 w (3) | Q̇ = ½ Q ⊗ [0; w]. |
| Weld | 없음 | 없음 | 물체 묶음으로 합친다. |

### 4.2 나무 구조 운동 방정식

M(q) v̇ + c(q, v) = τ

- M: 복합 강체 알고리즘 (CRBA)으로 만든다. 대칭 양의 정부호다.
- c: 순환 뉴턴-오일러 알고리즘 (RNEA)에 v̇ = 0을 넣어 구한다. 중력은 바닥 가속도 −g로 넣는다.
- τ: 관절 구동 입력. 구동하지 않는 관절은 0.
- M은 조밀 촐레스키로 푼다 (`LinearAlgebra.cholesky`). 첫 묶음 기구는 관절 수십 개 이하다.

### 4.3 닫힌 고리 (잘린 관절)

- 나무를 만들 때 고리를 닫는 관절 하나를 자른다. 자를 관절은 World에서 가장 먼 관절로 정한다 (결정적 규칙).
- 잘린 관절의 구속: 위치 φ(q) = 0, 속도 J(q) v = 0, 가속도 J v̇ = −J̇ v.
- 확장 시스템:

  [M Jᵀ; J 0] [v̇; λ] = [τ − c; −J̇ v − 2α J v − β² φ]

- 중복 구속: 평면 4절 링크는 3D 구속 6개 중 3개만 독립이다. 처음 조립 때 NuriCore 열 피벗 QR (`qr_column_pivoted`)로 독립 행을 고르고, 나머지 행을 버린다. 행 선택은 조립 자세에서 한 번 정하고, 계수 저하가 생기면 다시 고른다.
- 표류 억제: Baumgarte 안정화 (기본 α = β = 시간 척도의 역수, 사용자가 바꿀 수 있음). 구속 잔차 |φ|를 출력으로 내보내 시험에서 확인한다.
  - 대안: 매 스텝 위치·속도 투영. 시험에서 Baumgarte 잔차가 허용치를 넘으면 투영을 추가한다.

### 4.4 처음 조립

- 사용자가 준 관절 처음값 (우선순위 High)을 고정하고, 나머지 관절 변수로 φ(q) = 0을 푼다.
- NuriCore `nonlinear_solve` (뉴턴)를 가우스-뉴턴 최소제곱으로 쓴다. 해가 없으면 오류를 낸다.
- 속도는 J v = 0을 만족하도록 같은 방식으로 맞춘다.
- 우선순위 Low는 첫 묶음에서 "가까운 값에서 시작하는 초기 추정"으로만 쓴다.

### 4.5 사원수 정규화

- 적분은 Q 그대로 한다. 기구학 계산에서는 Q/|Q|를 쓴다.
- 스텝이 끝날 때마다 |Q| = 1로 다시 맞춘다 (NuriSystem 사건 처리 뒤 갱신 경로 `after_events!` 사용 검토).
- |Q| − 1을 진단 출력으로 낸다.

## 5. NuriSystem과의 연결

- 기구 전체를 블록 하나 `MultibodyMechanism <: Block`으로 만든다.
  - 상태 x = [q; v] (모든 관절).
  - 입력 u = 구동 관절의 토크·힘 (블록 생성 때 정한 순서).
  - 출력 y = 선택한 센서 값과 진단값 (구속 잔차, |Q| − 1).
  - dx/dt = [q̇(q, v); v̇(q, v, u)].
- 기존 적분기 (Dormand–Prince, BDF, NDF)를 그대로 쓴다. 새 적분기는 만들지 않는다.
- 사례 파일 (TOML)과 CLI 연결은 1D와 같은 형식으로 한다 (세부는 작업 명세에서).

## 6. 결과 내보내기 (viewer용)

- 시간마다 물체별 위치 [m]와 자세 사원수를 CSV로 쓴다: `t, body, x, y, z, qw, qx, qy, qz`.
- 형상 설명 (상자·원기둥·구 크기와 색)을 같은 이름의 JSON으로 쓴다.
- 열 이름과 파일 형식은 viewer 작업과 맞춘다. viewer 파일은 이 작업에서 고치지 않는다.

## 7. 시험 문제와 합격 기준

모든 시험은 적분기 상대 허용오차 1e-10에서 푼다. 허용치는 시제품으로 다시 정한다.

| # | 문제 | 블록 | 기준 | 합격 기준 (초안) |
|---|---|---|---|---|
| U1 | Solid 관성 | Solid | 상자·원기둥·구 관성 공식 | 1e-14 상대 |
| U2 | M 대칭·양의 정부호, RNEA 일관성 | 전체 | M v̇ + c를 RNEA(v̇)와 비교 | 1e-12 상대 |
| U3 | 운동 에너지 = ½ vᵀ M v | 전체 | 물체별 ½ m |v_c|² + ½ ωᵀ I ω 합 | 1e-12 상대 |
| T1 | 토크 없는 강체 (질량 중심에 Spherical, 중력 0) | Spherical, Solid | 축대칭 물체: 닫힌 해 (세차 각속도). 비대칭: 에너지와 |L| 보존 | 해석해 1e-8, 보존량 1e-9 |
| T2 | 단진자 | Revolute, Solid, Rigid Transform | 정확한 주기 4√(L/g) K(sin(θ0/2)) (AGM으로 계산), 작은 각 해 | 주기 1e-8 상대 |
| T3 | 구면 진자 | Spherical | 원뿔 진자 정상해 ω² = g/(L cos θ), 에너지·수직 각운동량 보존 | 1e-8 |
| T4 | 이중 진자 (3D, 축이 다른 두 Revolute) | Revolute ×2 | Simscape (PC), 에너지 보존 | Simscape 상대 1e-6 (열 최대 크기로 나눔), 에너지 1e-8 |
| T5 | 4절 링크 (Grashof 크랭크-로커) | Revolute ×4, 닫힌 고리 | 구속 잔차, 에너지 보존, Simscape (PC) | 잔차 1e-8 m, Simscape 상대 1e-6 |
| T6 | 3D 슬라이더-크랭크 (질량 없는 막대, 슬라이더 질량 m) | Revolute, Spherical, Prismatic, 닫힌 고리 | 1자유도 축약 방정식 (J + m r(θ)²) ω̇ + m r r′ ω² = τ의 고정밀 해. 기존 1D Slider-Crank (029)와 운동학 비 r(θ) 일치 | 1e-8 |
| T7 | 관절 구동·센서 | Revolute 구동 | 일정 토크 입력의 회전체: ω = τ t / J | 1e-12 |

- Simscape 비교 스크립트: `benchmarks/matlab/simscape_multibody_*.m`. PC에서 실행해 CSV를 `benchmarks/data/`에 넣는다.
- 속도 측정은 첫 묶음에서 하지 않는다.

## 8. 파일 배치 (예정)

```
packages/NuriMultibody/
  Project.toml
  src/NuriMultibody.jl
  src/spatial.jl          공간 벡터, 변환, 관성
  src/solids.jl           Solid 모양과 관성
  src/frames.jl           프레임 그래프, 강체 묶음, 나무 만들기, 고리 자르기
  src/joints.jl           Revolute, Prismatic, Spherical, Weld
  src/dynamics.jl         CRBA, RNEA, 구속 KKT
  src/assembly.jl         처음 조립
  src/mechanism_block.jl  NuriSystem 블록
  src/export.jl           viewer용 CSV·JSON
  test/runtests.jl, test/*.jl
benchmarks/matlab/simscape_multibody_*.m
docs/tasks/060a-*.md …
```

루트 `Project.toml`의 `[deps]`, `[sources]`, `[workspace]`에 NuriMultibody를 더한다. 이 줄은 묶음 8 작업과 겹칠 수 있으니 병합 때 맞춘다.

## 9. 승인 뒤 할 일

1. 작업 명세로 나눈다 (예: 060a 공간 벡터·Solid·나무 동역학, 060b Spherical·사원수, 060c 닫힌 고리·조립, 060d NuriSystem 블록·센서·내보내기, 060e Simscape 비교 스크립트).
2. 각 작업마다 시험을 먼저 쓰고, 클라우드에서 통과를 확인한다.
3. Simscape 비교 스크립트를 PC에서 실행하도록 사용자에게 넘긴다.
