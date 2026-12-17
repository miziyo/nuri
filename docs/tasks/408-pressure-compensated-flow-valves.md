# 408 — 압력 보상 유량, 온도 제어, 카트리지 밸브 (10개)

## 범위

- Pressure-Compensated Flow Control Valve (IL), Pressure-Compensated 3-Way Flow Control Valve (IL).
- Pressure-Compensated Flow Control Valve, Pressure-Compensated 3-Way Flow Control Valve (H).
- Temperature Control Valve (G, TL, MA).
- Cartridge Valve Insert (IL), Cartridge Valve Insert, Cartridge Valve Insert with Conical Seat (H).
- 나머지 (Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P), Hydraulically Operated Remote
  Control Valve (H))는 H 문서가 열리지 않거나 2P 물성·건도 지연이 얽혀 .ssc를 본 뒤 한다.

## 식의 출처 (Simscape Fluids 문서)

- 2방향: Orifice (IL)와 Pressure Compensator Valve (IL)를 직렬로 잇는다. 보상 밸브는 상시 열림이고, 오리피스 차압이
  설정값 (0.6 MPa)에 이르면 닫히기 시작한다 (조절 범위 0.1 MPa).
- 3방향: 오리피스 A → B와 릴리프 A → R. 릴리프 제어 압력은 p_A − p_B다.
- 기본값 (문서): 행정 5e-3 m, 최대 면적 8e-5 m², 보상 최대 면적 1.2e-4 m², 누설 1e-10 m², C_d 0.64, Re_c 150, 매끈함 0.01.

## 구현 방법

- 2방향 밸브의 중간 압력 p_M은 회로망 미지수로 두지 않고 부품 안에서 푼다 (Newton과 이분법).
  회로망 미지수로 두면 보상 밸브 면적이 조절 범위 안에서 급히 바뀌어 회로망 Newton이 수렴하지 않았다.
- 유량 기울기는 음함수 정리로 구한다.

## 가정 (확인 대기)

- H 블록은 IL 식 (계기압, C_d 0.7, Re_cr 12)을 썼다.
- 3방향 릴리프의 최대 면적은 2방향 보상 밸브와 같은 1.2e-4 m²로 두었다.

## 시험

- 잔차를 손으로 쓴 오리피스 식과 비교 (1e-10), 중간 압력에서 두 유량이 같음 (1e-8), 야코비안 (IL, H, 2·3방향).
- 망: 공급 압력 3 MPa와 6 MPa에서 유량 차이 1 % 이내 (실제 0.14 %).

## 온도 제어 밸브 (G, TL, MA)

- 면적: T̂ = (T_S − T_act)/ΔT_range, 열림 S = S_leak + T̂_s (S_max − S_leak), 닫힘은 반대. 면적 규칙은 압력 제어 밸브 규칙을 온도 단위로 쓴다.
- 감지: 입구 온도 (T_A + T_B)/2 (기본), 같은 분야 감지 포트, 열 포트. 감지 동역학 dT_S/dt = (T_in − T_S)/τ (τ = 1.5 s, 0이면 없음).
- 기본값 (문서): T_act 330 K, ΔT 8 K, S_max 1e-4 m², 누설 1e-6 S_max, 포트 면적 0.01 m².
- 가정: G와 MA는 면적 매개변수화만 한다 (문서 기본은 Cv). 감지 동역학의 시작 온도는 293.15 K로 두었다.
- 시험: 고정 면적 국부 조임과 잔차 같음, 감지 온도 열의 야코비안, 동역학 미분, 망에서 다 열린 밸브 = 같은 면적 국부 조임 (차이 1e-18 이하).

## 카트리지 밸브 삽입체 (IL, H, H 원뿔)

- 힘: F̂ = (p_A A_A + p_B A_B − p_X A_X − F_pre)/(k x_stroke), A_X = A_A/비, A_B = A_X − A_A (문서 식).
- 임의 자리: S = S_leak + F̂_s (S_max − S_leak). 원뿔 자리: h = F̂ x_stroke, S = S_leak + S_stem(min(h, h_max)) (404의 줄기 포핏 식)을 51점 표로 보간한다.
- 기본값 (IL 문서): d 0.01 m, 120°, 행정 5e-3 m, S_max 1e-4 m², A_A 1e-4 m², 비 0.5, F_pre 25 N, k 15e3 N/m.
- 가정: H 두 블록은 IL 식과 H 유량 식 (C_d 0.7, Re_cr 12, 누설 1e-12 m²)을 썼다. 원뿔 자리 표 보간 오차는 1e-4 이하.
