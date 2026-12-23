# 510c 2상 터보 기계 (압축기, 용적형 압축기, 터빈)

작업 폴더 lib_fluid_systems. 대상: Compressor (2P), Positive-Displacement Compressor (2P), Turbine (2P).
원본은 .sscp라서 PC Simscape 탐침 (PR 242: benchmarks/data/probe_510_*.csv, 대화 상자 probe_510_dialogs.txt)으로 식을 찾았다.
파일: `packages/NuriNetwork/src/lib_fluid_systems/two_phase_turbomachines.jl`.

## 공통

- 포트: (A 질량, A 에너지, B 질량, B 에너지, R, C). Simscape 압축기·용적형 LConn [A C], RConn [B R], 터빈 LConn [A R], RConn [B C].
- 내부 미지수: ṁ, Φ_A, Φ_B, ht_I (용적형은 출구 u_2를 더한다). 에너지 Φ_A + Φ_B + ṁ w = 0, 포트 대류는 2상 공통 식.
- 등엔트로피 상태: s(u_2s, p_B) = s(u_A, p_A) (물성표 엔트로피, 이분법 60번, 이중수는 음함수 정리).
  Δh_s = ht(u_2s, p_B) − ht(u_A, p_A), ht = u + p v + (v ṁ / S)² / 2. 출구 속도는 등엔트로피 상태의 v를 쓴다.
- 보정값: T_A는 포트 A 절점 온도. ṁ_c = ṁ √(T_A / T_ref) p_ref / p_A, N_c = N / √(T_A / T_ref), 기준 0.101325 MPa, 373.15 K.

## 터빈 (2P)

- ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n), u = 1 − r⁻², r = p_A / p_B, ε = 1e-3 (기체 터빈과 같은 꼴).
- w = η Δh_s, 축 P = −η_m ṁ w, 토크 τ = −2P / (ω + √(ω² + 4ω₀²)), ω₀ = π/60 rad/s.
- 기본값: ṁ_n 0.48 kg/s, r_n 2, η 0.8, η_m 0.9, 면적 0.01 m².

## 용적형 압축기 (2P)

- ṁ v_A = η_v V ω / (2π), η_v = 1 + C − C r^(1/n), C = (1 − η_v,n) / (r_n^(1/n) − 1).
- 출구 T_2 = T_A r^((n−1)/n), u_2는 T(u_2, p_B) = T_2를 푸는 내부 미지수 (시작 3 MJ/kg, 과열 증기).
- w = ht(u_2, p_B) − ht(u_A, p_A). 토크 τ = n/(n−1) η_v p_A V (r^((n−1)/n) − 1) / (2π η_m).
- 기본값: V 130 cm³/rev, n 1.2, η_v,n 0.95, r_n 5, η_m 0.9.

## 압축기 (2P)

- 지도·효율은 기체 압축기 (506, `CompressorG`)와 같은 함수다. 기본값은 Simscape 2P 대화 상자 값
  (N_D 25000 rpm, π_D 2.2, ṁ_D 0.2 kg/s, 해석 효율, η_max 0.887, η_min 0.5, ṁ_max,η 0.19, π_max,η 2.1).
- w = Δh_s / η, τ = ṁ w / (η_m ω), N_c < 0.03 N_D이면 τ = 0.

## 없음

표 지도·표 효율, 가변 노즐, 용적형의 등엔트로피 모델과 공칭 유량 지정, 서지·증기 검사.

## 합격 기준

1. 단위 시험 (test/lib_fluid_systems/two_phase_turbomachines.jl): 탐침 점 대조 (터빈 일률 6e-6, 용적형 유량 9e-5,
   압축기 지도 1e-3), 등엔트로피 상태, 야코비안, 시험 모델 K1–K3.
2. 벤치마크 K1–K3 (two_phase_turbomachines_fixtures.jl): 기준해 BDF rtol 1e-12. Simscape는 PC 큐
   `simscape_lib_fluid_systems_two_phase_turbomachines()` 결과가 오면 한계를 정한다.
3. 케이스 파일 type: compressor_2p, positive_displacement_compressor_2p, turbine_2p.
