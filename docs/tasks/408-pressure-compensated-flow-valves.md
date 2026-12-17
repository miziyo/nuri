# 408 — 압력 보상 유량 제어 밸브 (1차분 4개)

## 범위

- Pressure-Compensated Flow Control Valve (IL), Pressure-Compensated 3-Way Flow Control Valve (IL).
- Pressure-Compensated Flow Control Valve, Pressure-Compensated 3-Way Flow Control Valve (H).
- 408의 나머지 (Flow Divider, Flow Divider-Combiner, Temperature Control Valve G·TL·MA, Thermostatic Expansion Valve 2P,
  Cartridge Valve Insert, Hydraulically Operated Remote Control Valve)는 뒤 작업에서 한다.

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
