# 310q SPICE NJFET, SPICE PJFET

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| SPICE NJFET | `SpiceNJFET` (합성 `SpiceJFET`) | G, D, S |
| SPICE PJFET | `SpicePJFET` | G, D, S |

## 식 출처

MathWorks 문서 (spicenjfet, spicepjfet). ee_lib 원본은 암호화되어 있다. PJFET 문서는 같은 식을 v_sg, v_sd, I_sd로
쓰고 VTO 기본값도 −2 V다. 그래서 PJFET은 극성만 바꾼다.

## 식

- 채널 (v_ds ≥ 0): 차단 0, 포화 β (v_gs − VTO)² (1 + λ v_ds), 선형 β v_ds (2 (v_gs − VTO) − v_ds) (1 + λ v_ds).
  v_ds < 0이면 v_gd와 −v_ds로 바꾼 식 (부호 반대).
- 게이트 접합: I = IS (exp(v/U) − 1) + GMIN v, U = N k T/q, v > 80 U에서 접선 연장. G–s, G–d 두 접합.
- 전하 (선택): Q_gs, Q_gd는 SPICE 공핍 전하 (CGS, CGD, VJ, M, FC).
- 면적: BETA, IS, CGS, CGD ×AREA·SCALE, RD, RS ÷AREA·SCALE. 온도: IS(T), β(T) = β r, VJ(T), C(T)는 문서 식.

## 시험 모델 (`benchmarks/lib_electrical/spice_jfet_fixtures.jl`)

공통 소스 회로 (사인 1 kHz + 바이어스, 원천 10 kΩ, 부하 3 kΩ, V_dd 10 V). J1 NJFET 정적 (세 영역), J2 면적 2·350 K·
게이트 순방향, J3 NJFET 전하 (µF 용량), P1 PJFET 정적, P2 PJFET 전하.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 2e-9 안.
- 케이스 파일 type `spice_njfet`, `spice_pjfet`.
