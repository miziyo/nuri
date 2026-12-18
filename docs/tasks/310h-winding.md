# 310h Electrical Winding

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Winding | `Winding` (합성 부품) | +, −, N, S |

## 식 (MathWorks 문서)

F = N i, v = −N dφ/dt + (N²/ℛ_l) di/dt + R_w i. 병렬 컨덕턴스 G_p는 단자 사이에 있다.

## 구성

+ → R_w (Resistor) → L_l = N²/ℛ_l (Inductor) → Foundation `ElectromagneticConverter` (N 권선) → −, + − 사이 G_p.
ℛ_l = ∞이면 누설이 없고 R_w = 0이면 저항이 없다.

## 가정

- 처음 자속 φ₀는 변환기 자속 (문서 v = −N dφ/dt의 φ)이다. 바깥 핵의 N → S 자속은 −φ₀다.

빠진 선택지: 권선 고장 (단락·개방·지락), 열 포트.

## 시험 모델 (`benchmarks/lib_electrical/winding_fixtures.jl`)

W1 기본값, W2 누설 없음 + G_p + 처음 자속. 핵 릴럭턴스 1e6 1/H로 닫는다. 기준해는 직렬 사슬 전류 ODE (DOPRI5 rtol 1e-12).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10, atol 1e-17)가 기준해와 상대 오차 1e-8 안.
