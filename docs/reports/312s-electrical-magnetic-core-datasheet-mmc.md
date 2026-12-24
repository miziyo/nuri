# 312s 보고서: Magnetic Core 자기 특성·BH 표 방식, Modular Multilevel Converter 3종

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/magnetic_core_fit.jl`: Magnetic Core의 두 매개변수화.
  - `parameterization=:magnetic_characteristics`: 데이터시트 B_r, H_c, B_m, H_m에서 JA 값을 맞춘다. M_s = B_m/μ₀,
    c = 0.001 (Simscape가 맞춘 값과 같음, PC 측정), α = 0, a와 k는 H_m까지 도는 포화 고리가 (0, B_r)과 (−H_c, 0)을
    지나도록 Newton으로 푼다. 기본 데이터시트 값 (0.68 T, 151 A/m, 1.25 T, 3000 A/m) → a 53.57, k 184.6, 0.7 초.
  - `parameterization=:bh_curve`: 포화 고리의 내려가는 가지 B(H) 표 (Simscape 기본 표 12점)에서 a, k, α를 Gauss-Newton으로
    맞춘다 (점마다 (B_model − B)/B_m의 제곱합). 기본 표 → a 74.6, k 177.8, α 9.0e-5.
  - 고리 적분 (`ee_core_rising_branch`)은 `MagneticCore`와 같은 기울기 dM/dH = max(S, P)를 RK4 (가지마다 2000걸음)로 푼다.
  - 기본은 312r과 같은 `:jiles_atherton`이다 (아래 "명세와 다른 점").
- `packages/NuriNetwork/src/lib_electrical/modular_multilevel.jl`: `ModularMultilevelConverterArm`,
  `ModularMultilevelConverterLeg`, `ModularMultilevelConverterThreePhase` (합성 부품 `ModularMultilevelConverter`).
  - 토폴로지 하프·풀 브리지, 충실도 3개: `:detailed` (`SwitchingDevice` + 보호 다이오드 + 커패시터·ESR로 펼침, 소자
    선택지는 `BuckConverter`와 같음), `:pwm_equivalent` (부분 모듈마다 `EEMMCSubmodule`: v = s v_c, C dv_c/dt = s i, 게이트가
    없는 다리는 이상 다이오드), `:waveform_equivalent` (팔마다 `EEMMCArmAverage`: v = m Σ v_k, C_k dv_k/dt = m i).
  - 커패시터 전압 출력 (`capacitor_voltages=:instrumented`), 커패시터 값은 스칼라 또는 부분 모듈마다 벡터.
- 케이스 파일 키: `magnetic_core`에 parameterization, remanence_T, coercivity_A_m, saturation_flux_density_T,
  saturation_field_A_m, bh_fields_A_m, bh_densities_T. 새 이름 `modular_multilevel_converter_arm`, `…_leg`,
  `…_three_phase`.
- 벤치마크 `benchmarks/lib_electrical/bench_mmc.jl` (fixture `mmc_fixtures.jl`). 단위 시험
  `packages/NuriNetwork/test/lib_electrical/magnetic_core_fit.jl` (21개), `modular_multilevel.jl` (47개).

## 테스트 결과
| 비교 | 오차 |
|---|---|
| 고리 적분 vs Simscape 고리 (Simscape가 맞춘 JA 값, PC 측정 B_r 0.7188 T, H_c 138.6 A/m) | B_r 1e-5 T, H_c 0.02 A/m |
| 데이터시트 맞춤: 고리의 B_r, H_c vs 목표 | 1e-9 |
| 데이터시트 맞춤 값으로 `MagneticCore` 1 Hz 준정적 모의: B_r, H_c | 1e-3 안 |
| BH 표 맞춤: 표 12점과의 차이 (B_m 대비) | 최대 2.3 % (고리 끝), 제곱 평균 1.5 % |
| MMC PWM 등가 (하프 2모듈, 풀 1모듈) vs 이상 스위칭 함수 기준해 | 1.3e-9 |
| MMC 상세 모델 vs 같은 기준해 (소자 R_on 1 mΩ, ESR, 누설 1e-5 S 차이) | 1.4e-3 |
| MMC 다리·3상 파형 제어 등가 vs 기준해 | 1.3e-9 |
| 게이트를 모두 끈 하프 브리지 팔: 다이오드 이어받음 → 막힘, 상세 vs 등가 | 2e-3 안 |

## 명세와 다른 점
- Magnetic Core: Simscape도 두 방식에서 수치 최적화로 JA 값을 맞추지만 기준을 알 수 없다. 맞춘 고리가 목표를 지나지 않고
  (기본값 B_r 0.7188 T, H_c 138.6 A/m vs 목표 0.68 T, 151 A/m) 비율에 따라 값이 매끄럽지 않게 뛴다 (PC 측정
  docs/problems/312r-pc-probe.md 1절). 그래서 Nuri는 목표 B_r, H_c를 정확히 지나는 값을 맞추고, Simscape와 같은 모의가
  필요하면 JA 값을 직접 넣는다 (`:jiles_atherton`). Simscape 기본은 자기 특성 방식이지만 같은 JA 값이 나오지 않으므로
  Nuri 기본은 `:jiles_atherton` (312r과 같음)으로 둔다. 데이터시트 맞춤은 α = 0이다: α > 0이면 고리 끝 B(H_m)가 B_m에서
  더 멀어진다 (α = 1e-4: 1.217 T, α = 0: 1.230 T). B_m은 M_s로만 들어가고 고리 끝에서 정확히 맞추지 않는다.
- MMC: 문서는 회로를 그림으로만 보여 주고 등가 모델 식, 게이트·ref 순서, 팔 인덕터 위치가 없다. 아래는 표준 MMC 가정이라
  PC Simscape 확인이 필요하다 (다음 작업): 부분 모듈 내부 연결과 게이트 순서 [S1, S2] / [S1..S4], 팔 = + → 모듈 1 → … → −,
  다리 = 위 팔 → 인덕터 → a → 인덕터 → 아래 팔, 입력·출력 순서 위 팔 다음 아래 팔 (3상은 a, b, c), ref = 삽입 비율
  (하프 [0, 1], 풀 [−1, 1]로 자름), vc = ESR 강하를 포함한 커패시터 단자 전압, 위아래 스위치가 같이 켜진 다리는 Q 쪽으로 봄.
  등가 모델의 꺼짐 상태는 i = G_off v (G_off = diode_off_conductance_S, 직렬 모듈의 가운데 마디를 정하려고 둠).
- 상세 모델의 다이오드 동특성 (charge dynamics), Averaged Switch, 게이트 계단 근사 정수 K는 없다.

## 다음 작업
- PC에 MMC Simscape 측정 요청: 위 가정 (게이트 순서, 등가 모델 식, ref 뜻, vc 정의, 막힘 동작) 확인과 기록 CSV.
- 312s PC 측정 (N-Channel IGBT, N/P-Channel LDMOS, SPICE NIGBT) 결과로 반도체 4종.
