# 작업 501n: 3-Zone Pipe (2P)

작업 폴더 lib_fluid_systems. 블록: SimscapeFluids_lib/Two-Phase Fluid/Pipes & Fittings/3-Zone Pipe (2P).
원본은 .sscp다. 식은 공개 문서의 뼈대와 PC Simscape 탐침에서 찾았다
([501n 탐침 보고](../reports/501n-three-zone-pipe-2p-probe.md)). 결과는 [501n 보고](../reports/501n-three-zone-pipe-2p.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/three_zone_pipe_2p.jl: `ThreeZonePipe2P`, `three_zone_rates`, 영역 물성·길이·열 함수.
- packages/NuriNetwork/test/lib_fluid_systems/three_zone_pipe_2p.jl: 매개변수, Simscape 기록 5개 (Z1, Z2, K1, G1, G2), 케이스 파일.
- 케이스 파일 type: three_zone_pipe_2p (case_registry_fluid_systems.jl).

## 포트와 미지수

포트 (A, A 에너지, B, B 에너지, H). H는 환경 온도이고 벽은 블록 안에 있다. Simscape 포트는 LConn [A H], RConn [B Z]다.
출력은 길이 분율 (z_L, z_M, z_V) 셋이다 (Simscape Z 신호).
상태 13개: p, u_in, u_out, M, ṁ_f, U_L,f, U_M,f, U_V,f, z_L,f, z_V,f, T_WL, T_WM, T_WV.
내부 미지수 7개: 포트마다 [ṁ_X, Φ_X, u*_X]와 Q_H.

## 식

식은 ThreeZonePipe2P docstring과 탐침 보고서의 "식" 절과 같다. 요약:

- 입구·출구 두 상태 (u_in, u_out)로 영역 셋의 양 끝 물성을 정한다. "입구"는 흐름이 들어오는 쪽이다.
- 영역 길이는 가상 벽 온도 y 하나의 단조 식 Σ z_i(y) = 1의 근이다 (ln y 이분법). 단상 NTU는 15에서 자른다.
- 길이를 정하는 유량과 열 계수는 1 s 거름 상태다. 그래서 길이는 상태만의 함수이고 대수 고리가 없다.
- 열 계수: Gnielinski (단상) + Cavallini–Zecchin꼴 적분 (혼합), 또는 Colburn. 벽 두께가 있으면 벽 온도 세 개를 적분한다.
- 운동량은 관성 없는 Pipe (2P) 꼴이다. 포트 비체적 v*_X는 내부 미지수 u*_X로 푼다.
- 압력 식은 혼합물 밀도 식과 질량 되돌림 항 (M − V Σ z ρ)/(1 s)이다.

## 추정

- Simscape 시작 ṁ_f는 t = 0 순간 유량이다. Nuri는 매개변수 initial_mass_flow_kg_s로 받는다.
- 역류 (R1)와 흐름 없음 (N1)은 PC 탐침 식을 그대로 썼다. N1은 길이 분율만 비교했다.
