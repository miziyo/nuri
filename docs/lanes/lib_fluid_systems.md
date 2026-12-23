# 작업 폴더 lib_fluid_systems

범위: Fluids와 Fluids (Hydraulics)의 밸브 밖 부품. 작업 번호 500–599. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 172 |
| 끝난 블록 | 53 |
| Simscape 비교 대기 | 502d (W1, W2), 502e (F1, F2) |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 500 IL 이음 4개 (Local Resistance, Elbow, Area Change, Pipe Bend). 문서 식으로 구현.
- 500b TL 이음 3개 (Local Resistance, Elbow, Area Change). Pipe Bend (TL)은 열 저장이 있어 관 작업 501로 옮긴다.
- 500c G·MA 이음 3개 (Elbow (G), Elbow (MA), Local Resistance (MA)). Pipe Bend (G), (MA)는 내부 체적과 열 저장이 있어 관 작업 501로 옮긴다.
- 500j 접합부 (T/Y/Cross, IL·TL·MA)와 Hydraulics 이음 6개: `.ssc`를 받은 뒤.
- 501 굽은 관 (Pipe Bend TL, G). 끝남.
- 501b Pipe Bend (MA). 끝남 (미량 기체·물방울 없음).
- 501c Pipe (IL) 강체 벽, 501d 유연 벽과 EL, G 입력. 끝남.
- 501e~ 관 (Pipe (IL/TL), Partially Filled Pipe, 3-Zone Pipe, Hydraulics 관, 저압 블록). 원문이 암호화라 문서 식 + Simscape 비교.
- 502 작동기 (단동·복동·회전, 쿠션, 마찰), 모든 분야. 502: 작동기 (IL) 4종 (단동, 복동, 단동·복동 회전) 끝남 (Simscape 6e-7). 502b: 단동·복동 (TL, G, MA) 6종 끝남 (Simscape 5e-6). 502c: 복동 (G-IL, TL-G) 끝남 (Simscape 1e-8). 502d: 회전 단동 작동기, 회전 관, 원심 힘 (IL) 끝남 (Simscape 대기). 502e: 실린더 마찰 (IL, TL, IL-PB) 끝남 (Simscape 대기).
- 503 펌프·모터 (고정·가변 용량, 원심, 제트, 사판). 503: 고정 용량 펌프·모터 (IL) 끝남 (Simscape M1 1e-12, M2 9e-9). 503b: 가변 용량 펌프·모터 (IL) 끝남 (Simscape V1 2e-11, V2 5e-7). 503c: 고정 용량 펌프·모터 (TL) 끝남 (Simscape H1 1e-12, H2 3e-9). 503d: 가변 용량 펌프·모터 (TL) 끝남 (Simscape W1 2e-12, W2 1e-8).
- 501h: Pipe (IL) Simscape 대조 끝 (P1 7.5e-10, P2 1.6e-9). 표 마찰은 국부 저항 없음, 유연 벽은 변형 단면으로 마찰.
- 501i: Fluids Pipe (TL) 1차 (분할 = Foundation 관 연결, Simscape 1e-8). 501j: 공칭·표 마찰, 손실 계수, 높이 (Simscape J1–J3 3e-8). 남은 선택지 (다른 열전달, 유연 벽, 압축성 없음)는 501k로 미룸.
- 504 탱크·축압기. 504: 기체 충전·스프링 축압기 (IL), Tank (IL) 끝남 (Simscape A1 2e-8, T1 1.5e-9). 504b: 기체 충전 축압기 (TL), Tank (TL) 끝남 (Simscape C1 5e-8). 504c: Tank (G-IL), Tank (G-TL) 끝남 (Simscape GL1 2e-9, GL2 6e-9).
- 505 유체 인터페이스 5개, 물성 블록 (Predefined Properties).
- 506 터보 기계 (압축기, 터빈, 팬, 이젝터) G, MA, 2P. 506: G 5종 끝남 (Simscape 압축기 6e-4, 이젝터 2e-6, 나머지 1e-11 이하). 506b: MA 5종 (PC 자료 받음).
- 507 열교환기 기본 부품 (E-NTU, Specific Dissipation, 인터페이스) → 508~ 열교환기 26개, 냉동 사이클.

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| Simscape Fluids (Hydraulics) | Accumulators | - | 2 |
| Simscape Fluids (Hydraulics) | Hydraulic Cylinders | - | 10 |
| Simscape Fluids (Hydraulics) | Hydraulic Utilities | - | 2 |
| Simscape Fluids (Hydraulics) | Local Hydraulic Resistances | - | 6 |
| Simscape Fluids (Hydraulics) | Low-Pressure Blocks | - | 8 |
| Simscape Fluids (Hydraulics) | Pipelines | - | 3 |
| Simscape Fluids (Hydraulics) | Pumps and Motors | - | 10 |
| Simscape Fluids | Fluid Network Interfaces | - | 5 |
| Simscape Fluids | Gas | Actuators | 3 |
| Simscape Fluids | Gas | Pipes & Fittings | 2 |
| Simscape Fluids | Gas | Turbomachinery | 5 |
| Simscape Fluids | Heat Exchangers | Fundamental Components | 6 |
| Simscape Fluids | Heat Exchangers | Gas | 5 |
| Simscape Fluids | Heat Exchangers | Moist Air | 1 |
| Simscape Fluids | Heat Exchangers | Thermal Liquid | 6 |
| Simscape Fluids | Heat Exchangers | Thermal Liquid - Moist Air | 3 |
| Simscape Fluids | Heat Exchangers | Thermal Liquid - Gas | 3 |
| Simscape Fluids | Heat Exchangers | Two-Phase Fluid | 1 |
| Simscape Fluids | Heat Exchangers | Two-Phase Fluid - Gas | 2 |
| Simscape Fluids | Heat Exchangers | Two-Phase Fluid - Moist Air | 2 |
| Simscape Fluids | Heat Exchangers | Two-Phase Fluid - Thermal Liquid | 3 |
| Simscape Fluids | Isothermal Liquid | Actuators / Auxiliary Components | 6 |
| Simscape Fluids | Isothermal Liquid | Actuators | 8 |
| Simscape Fluids | Isothermal Liquid | Pipes & Fittings | 9 |
| Simscape Fluids | Isothermal Liquid | Pumps & Motors / Auxiliary Components | 2 |
| Simscape Fluids | Isothermal Liquid | Pumps & Motors | 7 |
| Simscape Fluids | Isothermal Liquid | Tanks & Accumulators | 4 |
| Simscape Fluids | Isothermal Liquid | Utilities | 1 |
| Simscape Fluids | Moist Air | Actuators | 2 |
| Simscape Fluids | Moist Air | Pipes & Fittings | 6 |
| Simscape Fluids | Moist Air | Turbomachinery | 5 |
| Simscape Fluids | Thermal Liquid | Actuators / Auxiliary Components | 2 |
| Simscape Fluids | Thermal Liquid | Actuators | 3 |
| Simscape Fluids | Thermal Liquid | Pipes & Fittings | 9 |
| Simscape Fluids | Thermal Liquid | Pumps & Motors | 6 |
| Simscape Fluids | Thermal Liquid | Tanks & Accumulators | 3 |
| Simscape Fluids | Thermal Liquid | Utilities | 1 |
| Simscape Fluids | Two-Phase Fluid | Fluid Machines | 6 |
| Simscape Fluids | Two-Phase Fluid | Pipes & Fittings | 1 |
| Simscape Fluids | Two-Phase Fluid | Tanks & Accumulators | 1 |
| Simscape Fluids | Two-Phase Fluid | Thermodynamic Cycles | 1 |
| Simscape Fluids | Two-Phase Fluid | Utilities | 1 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 500 IL 이음 (Local Resistance, Elbow, Area Change, Pipe Bend) | 4 | 병합 | F1 2.3e-12, F2 5.6e-8 |
| 500b TL 이음 (Local Resistance, Elbow, Area Change) | 3 | 병합 | T1 5.7e-11 |
| 500c G·MA 이음 (Elbow (G), Elbow (MA), Local Resistance (MA)) | 3 | 병합 | G1 8.2e-12, M1 5.0e-12 |
| 501, 501b, 501f Pipe Bend (TL, G, MA) | 3 | 병합 | B1 2e-10, B2 4e-9 |
| 501c, 501d, 501h Pipe (IL) 강체·유연 벽 | 1 | 병합 | P1 7.5e-10, P2 1.6e-9 |
| 501i Pipe (TL) 1차 | 1 | 병합 | T1 4.9e-9, T3 1.1e-8 |
| 503 고정 용량 펌프·모터 (IL) | 2 | 병합 | M1 1.2e-12, M2 9.4e-9 |
| 503b 가변 용량 펌프·모터 (IL) | 2 | 병합 | V1 1.7e-11, V2 5.0e-7 |
| 503c 고정 용량 펌프·모터 (TL) | 2 | 병합 | H1 1.0e-12, H2 3.2e-9 |
| 503d 가변 용량 펌프·모터 (TL) | 2 | 병합 | W1 2.4e-12, W2 1.3e-8 |
| 504 축압기 (기체 충전, 스프링), Tank (IL) | 3 | 병합 | A1 2.2e-8, T1 1.5e-9 |
| 504b 기체 충전 축압기 (TL), Tank (TL) | 2 | 병합 | C1 5.1e-8 (PC 분석으로 식 5곳 고침) |
| 504c Tank (G-IL), Tank (G-TL) | 2 | 병합 | GL1 2.1e-9, GL2 5.8e-9 (1 mm 열용량 항 2개 추가) |
| 501j Pipe (TL) 선택지 (공칭·표 마찰, 손실 계수, 높이) | 0 (Pipe (TL)은 501i에서 셈) | 병합 | J1 2.1e-8, J2 2.5e-10, J3 3.2e-8 |
| 502 작동기 (IL) (단동, 복동, 단동·복동 회전) | 4 | 병합 | L1 5.8e-7, L2 2.3e-7, R1 1.8e-8, R2 7.9e-9 |
| 502b 단동·복동 작동기 (TL, G, MA) | 6 | 병합 | T1 2.6e-7, T2 3.1e-9, G1 4.9e-8, G2 4.8e-8, M1 1.1e-8, M2 4.7e-6 |
| 502c 복동 작동기 (G-IL, TL-G) | 2 | 병합 | X1 8.6e-10, X2 1.2e-8 |
| 502d 회전 단동 작동기, 회전 관, 원심 힘 (IL) | 3 | 병합 | 대기 |
| 502e 실린더 마찰 (IL, TL, IL-PB) | 3 | 병합 | 대기 |
| 506 기체 터보 기계 (Compressor, Turbine, Fan, PD Compressor, Ejector (G)) | 5 | 병합 | 압축기 π 6.0e-4, τ 4.4e-4, 터빈 2.2e-12, 팬 5.2e-12, 용적형 7e-15, 이젝터 2.0e-6 |

## 인수인계 (다음 AI가 이것만 읽고 시작한다)

마지막 갱신: 2026-12-23, 502e 실린더 마찰 (IL, TL, IL-PB) 병합. 502d, 502e Simscape는 PC 대기.
분담 (2026-12-23, 코디네이터): 506 터보 기계 10종과 507 열교환기 기본 부품 6종은 Driveline 스레드가 맡는다. 이 스레드는 작동기, 실린더 쿠션·마찰, 그 밖의 나머지.
506·507 (Driveline 스레드 담당, 2026-12-23 갱신): 506 G 5종 병합. 다음 순서:
1. 506b MA 5종: PC CSV 6개 (ma_comp, ma_turb, ma_turb_cond, ma_fan, ma_pdc, ma_ej)는 Simscape 내장 습공기 표로 돌렸다
   (Nuri 표 아님, 단위 Phi kW, p MPa). 습도 보정 식은 PC 탐침 중. G 식 (`turbomachinery_gas.jl`)을 혼합 물성으로 돌려 쓴다.
2. 506 남은 차이 (docs/tasks/506-turbomachinery-gas.md "알려진 차이"): 압축기 κ 정확한 꼴, 이젝터 혼합 속도 전환 구간.
3. 507 열교환기 기본 부품 6종 (E-NTU, Specific Dissipation, 인터페이스 G·TL).
방침 (2026-12-22, 코디네이터 제안, 사용자 방침 "일단 만들고 최적화"): 끝난 블록의 추가 선택지 (501k 등)는 미루고 아직 없는 블록을 먼저 만든다.

다음 작업 순서:

1. 502d Simscape 대조: PC에서 `simscape_lib_fluid_systems_rotating_actuators()`를 돌린다. 추정: 포트 순서, 회전 관 오리피스 위치
   (p_A와 p_B − P 사이), 원심 힘 방향과 크기 (문서 식이 압력 적분의 2배다), 매개변수 이름 (channel_area, r_B, area_fluid 등).
   CSV가 오면 `bench_rotating_actuators.jl`의 `ROTATING_ACTUATORS_SIMSCAPE_LIMIT`를 정한다.
   참고: G-IL 블록 경로는 Isothermal Liquid/Actuators, 포트 LConn [C p H], RConn [R A B].
2. 502e Simscape 대조: PC에서 `simscape_lib_fluid_systems_cylinder_friction()`를 돌린다 (502 L2, 502b T2 모델에 마찰 블록을 더함).
   추정: 마찰 블록 포트 순서 (LConn [A C], RConn [B R]), 매개변수 단위 이름. CSV가 오면 `bench_cylinder_friction.jl`의
   `CYLINDER_FRICTION_SIMSCAPE_LIMITS`를 정한다.
3. 작동기 나머지: Cylinder Cushion (IL, TL, IL-PB) (문서에 면적 식만 있다: S(x) = S_leak → S_max, 길이 L_plunger, 폭 D/4.
   쿠션 오리피스·체크 밸브·틈 누설의 연결은 PC .ssc 확인), IL-PB 작동기 2종, Air Muscle Actuator (G).
   PC에 IL-PB 작동기 내부 연결과 공압 근육 부피 식 조사를 맡겼다 (2026-12-23). 답이 오면 그 구조로 만든다.
3. 503 나머지 펌프 (원심, 제트, 사판 등), 505 유체 인터페이스·물성, 506 터보 기계, 507~ 열교환기.
4. 미룸: 501k Pipe (TL) 다른 열전달·유연 벽·압축성 없음, Tank 표 부피·빈 탱크 Simscape 확인, Partially Filled Pipe,
   Hydraulics (SH) 블록 (PC의 .ssc 확인 필요), 500j 접합부, Receiver Accumulator (2P).

문서 식은 WebFetch로 읽는다 (www.mathworks.com/help/hydro/ref/<블록 이름 소문자 붙여 씀>.html, 예: tankil.html).

작업 방법:

- 한 묶음 = 구현 + 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/`) + 독립 기준해 벤치마크 (`benchmarks/lib_fluid_systems/`, 기준해는 문서 식을 따로 다시 써서 이분법 또는 NuriODE DOPRI5 rtol 1e-12)
  + MATLAB 기록 스크립트 (`benchmarks/matlab/simscape_lib_fluid_systems_*.m`, 큐 `benchmarks/matlab/queue/lib_fluid_systems.txt`) + `docs/tasks|reports/5NN-*.md`.
- 시험: `julia --project=. test/run_changed.jl`. 작업 폴더 밖 공통 파일은 고치지 않는다 (전체 시험 2시간).
- Simscape 기록: 사용자 PC 원격 세션 (worktree `C:\Users\miziyo\Desktop\nuri_fs`, 사용자 main 브랜치는 건드리지 않음)에서 스크립트를 돌려 CSV를 PC 브랜치로 푸시한다.
  클라우드는 그 브랜치에서 `git checkout FETCH_HEAD -- <파일>`로 가져오고 PC PR은 닫는다. 한계는 측정 최대의 4배를 한 자리로 올림.
- 문서에 없는 식은 추정으로 적고 Simscape 대조로 확인한다. 지금까지 대조로 찾은 규칙은 각 `docs/tasks/5NN-*.md`의 추정 표와 `docs/reports/5NN-*.md`의 겪은 문제 표에 있다.
  예: 고정 용량 기계의 손실 표 마찰은 ω에 홀함수이고 tanh(4ω/ω_th)를 곱하지만, 가변 용량 기계는 곱하지 않는다.
  열액체 기계의 평균 점성은 μ̄ = ρ̄ ν̄다 (두 포트 μ의 평균이 아니다).
  탱크 상태는 질량이고 동압 밀도는 ρ(P)이며 빈 탱크는 멈춘다.
  Tank (TL) 에너지는 (M + ρ A 1 mm)(∂u/∂T)Ṫ = ΣΦ + Q − (h + gL)Σṁ, 열액체 축압기 상태는 p_L이고 에너지 부피 항은 ρ h V̇다.
  Tank (G-IL/G-TL)은 기체 Ṫ_G 계수에 c_v ρ_G(p₀, T₀) V(1 mm), 액체 열용량은 c_p (M_L + ρ_L V(1 mm))다 (Tank (TL)과 달리 c_p, 문서 높이 항).
  PC 세션은 기록을 Nuri 벤치와 비교해 식 차이까지 찾아 준다. 스크립트에 추정을 적어 두면 PC가 확인한다. 축압기 기본 압력은 절대압 1 MPa다 (문서 표기와 다름).
- Simscape 시작값: 원하는 변수만 High로 두고 나머지 시작값 변수는 None으로 내린다 (탱크 liquid_volume, level 기본 High).
  탱크 입력 P처럼 단위 없는 압력 신호는 MPa로 읽으니 원천에 단위 Pa를 준다.
- Simscape 블록 이름·열거형·포트는 같은 종류라도 IL과 TL이 다르다. 스크립트는 실패 문구에 대화 상자 이름을 남기게 쓴다.
- 시험 회로가 물리적으로 떨어진 묶음 여럿이면 묶음마다 물성 블록이 필요하다 (없으면 기본 물을 쓴다). Simscape도 묶음마다 풀이기 설정 블록이 필요하다.
- .ssc 원본과 MathWorks 파일은 커밋하지 않는다. `docs/progress.md`, `docs/handoff.md`, `docs/plan.md`는 고치지 않는다.
- 묶음이 끝나면 이 절을 고쳐 PR에 함께 넣는다.
