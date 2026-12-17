# 060 보고서 — 3D 기구 동역학 첫 묶음 (NuriMultibody)

설계서: `docs/design/060-multibody-3d.md`. 구현: 검수 에이전트(Claude)가 클라우드(Linux, Julia 1.13.3 conda-forge)에서 직접 했다.

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriMultibody/src/spatial.jl` | 외적 행렬, 자세 `Pose`, 회전 (z축, 축-각, 사원수), 공간 운동·힘 변환, 외적 연산자, 공간 관성 |
| `src/solids.jl` | Solid: 직육면체, 원기둥, 구 (밀도 또는 질량), 직접 관성 (`custom_solid`) |
| `src/joints.jl` | Revolute, Prismatic, Spherical: 관절 자세, 운동 부분공간 S, 구속 방향 W, dq/dt, 잘린 관절 위치 오차 φ |
| `src/mechanism.jl` | 블록 조립 API: World Frame, Mechanism Configuration (중력), Rigid Transform, Weld, Solid, 관절 (나무 또는 잘린 관절) |
| `src/model.jl` | 블록 → 계산 모형 (부모, 관절 변환, 물체 공간 관성, 잘린 관절 구속, 구동 입력 순서) |
| `src/dynamics.jl` | 운동학, CRBA 질량 행렬, RNEA 역동역학, 잘린 관절 J·κ·φ, KKT 가속도, 에너지 |
| `src/assembly.jl` | 처음 조립: 낮은 우선순위 관절의 가우스-뉴턴, 독립 구속 행 선택, 속도 맞춤 |
| `src/mechanism_block.jl` | NuriSystem 신호 블록 `MultibodyMechanism` (입력: 관절 토크·힘, 출력: q, v, 구속 잔차) |
| `src/export.jl` | viewer용 물체 자세 CSV (`t,body,x,y,z,qw,qx,qy,qz`)와 형상 JSON |
| `src/case_file.jl`, `src/registration.jl` | 사례 파일 `[[element]]` → 기구, 시스템 블록 종류 `multibody`, 케이스 솔버 `multibody` |
| `packages/NuriMultibody/test/fixtures.jl`, `test/runtests.jl` | 시험 기구와 시험 |
| `examples/multibody/four_bar.toml` | CLI 예제 (4절 링크, viewer 내보내기) |
| `benchmarks/matlab/simscape_multibody_first_bundle.m` | Simscape 비교 모델 MB4 (3D 이중 진자), MB5 (4절 링크) |
| `benchmarks/bench_multibody.jl` | Simscape 기록이 있으면 관절 q, w를 비교 (허용 1e-6) |

## 테스트 결과

명령: `JULIA_LOAD_PATH=packages/NuriCore:packages/NuriMultibody:packages/NuriODE:packages/NuriSystem:@stdlib julia packages/NuriMultibody/test/runtests.jl`
결과: 53개 모두 통과 (약 14 s). 적분은 Dormand–Prince 상대 1e-10, 절대 1e-12.

| 시험 | 기준 | 허용치 | 측정값 |
|---|---|---|---|
| U1 Solid 관성 | 공식 | 1e-14 상대 | 통과 |
| U2 RNEA = M v̇ + c, M 대칭·양의 정부호 | 자체 일관성 | 1e-12 | 통과 |
| U3 ½ vᵀ M v | 물체별 차분 운동 에너지 | 1e-8 | 통과 |
| T1 토크 없는 강체 | 축대칭 해석해 / 에너지·각운동량 | 1e-8 / 1e-9 | 통과 |
| T2 단진자 (진폭 2.57 rad) | 타원 적분 주기 | 1e-8 rad | 각 3.4e-10 rad, 각속도 1.8e-9 rad/s |
| T3 구면 진자 | 원뿔 진자 높이·방위각, 에너지·수직 각운동량 | 1e-8 | 통과 |
| T4 3D 이중 진자 | 에너지 | 1e-8 | 1.3e-10 |
| T5 4절 링크 | 구속 잔차, 에너지 | 1e-8 m, 1e-7 | 2.7e-11 m, 1.7e-11 |
| T6 3D 슬라이더-크랭크 | 슬라이더 위치 해석식, 1D Slider-Crank (029) 운동학 비, 에너지 | 1e-8, 1e-7, 1e-7 | 통과 (에너지 3.2e-11, 잔차 3.2e-12) |
| T7 관절 토크 입력 | ω = τ t / J | 1e-12 | 통과 |
| 신호 블록, 사례 파일, CLI | Julia API 결과와 같음, CSV 줄 수 | 1e-7 | 통과 |

CLI: `julia --project=. bin/nuri.jl run examples/multibody/four_bar.toml` → 잔차 2.7e-11, 에너지 변화 8.8e-9 J, CSV와 JSON 생성.
Simscape 비교 (MB4, MB5)는 PC에서 MATLAB 스크립트를 실행해야 한다. 아직 기록 파일이 없다.

## 설계서와 다른 점

| 항목 | 설계서 | 구현 | 이유 |
|---|---|---|---|
| 자를 관절 | World에서 가장 먼 관절 | 이미 있는 두 프레임을 잇는 관절 (`follower`를 준 관절) | 블록을 붙이는 순서가 곧 나무다. 사용자가 고리를 어디서 닫을지 정한다. |
| T6 기준 | 질량 없는 막대의 1자유도 축약식 | 슬라이더 위치 해석식 + 1D 운동학 비 + 에너지 | 질량 없는 막대는 질량 행렬을 특이하게 만든다 (Simscape도 막는다). |
| T3 추 | 점 질량 | 점 질량 + 막대 축 관성 1e-3, 막대 축 각속도 0 | Spherical의 막대 축 회전이 질량 없는 자유도가 된다. 축대칭이라 축 각속도 0이면 운동이 같다. |
| 사원수 정규화 | 스텝마다 |Q| = 1로 | 하지 않음. 기구학에서 Q/|Q|를 쓴다 | 허용오차 1e-10에서 T1의 |Q| 표류가 시험에 영향이 없다. 긴 시간 모의에서 다시 본다. |
| 독립 구속 행 | 계수 저하 때 다시 고름 | 처음 조립 때 한 번 | 첫 묶음 시험에 특이 자세가 없다. |
| 관절 센서 | q, w, 가속도 | q, w (상태 전체)와 구속 잔차 | 가속도 센서는 입력 직접 통과가 생긴다. 다음 묶음. |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 클라우드에 Julia가 없고 julialang 서버가 막힘 | 네트워크 허용 목록 | conda-forge micromamba로 julia 1.13.3 설치, 기본 환경 setup script에 추가 | 해결 |
| T3에서 "질량 행렬이 양의 정부호가 아님" | 점 질량 추의 막대 축 회전 | 막대 축 관성을 둠 (위 표) | 해결 |
| 슬라이더-크랭크 조립이 다른 가지 (슬라이더 −x)로 감 | 막대 처음 자세 추정이 멀었음 | 처음 추정 사원수를 바른 가지 쪽으로 줌 | 해결 |
| Simscape 매개변수 이름 미확인 | 클라우드에 MATLAB 없음 | 스크립트에 확인 함수 `show_dialog_parameters`를 둠 | 결정 대기 (PC 실행) |
| Simscape 관성 곱 부호 (Ixy = −∫xy dm) 미확인 | 문서 확인 못 함 | 텐서 비대각에 그대로 넣음. MB4·MB5는 관성 곱을 쓰지 않음 | 결정 대기 |

## 질문

없음.
