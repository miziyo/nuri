# 작업 폴더 lib_fluid_systems

범위: Fluids와 Fluids (Hydraulics)의 밸브 밖 부품. 작업 번호 500–599. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 172 |
| 끝난 블록 | 171 |
| Simscape 비교 대기 | 없음 |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 500 IL 이음 4개 (Local Resistance, Elbow, Area Change, Pipe Bend). 문서 식으로 구현.
- 500b TL 이음 3개 (Local Resistance, Elbow, Area Change). Pipe Bend (TL)은 열 저장이 있어 관 작업 501로 옮긴다.
- 500c G·MA 이음 3개 (Elbow (G), Elbow (MA), Local Resistance (MA)). Pipe Bend (G), (MA)는 내부 체적과 열 저장이 있어 관 작업 501로 옮긴다.
- 500j 접합부 (T/Y/Cross, IL·TL·MA)와 Hydraulics 이음 6개: `.ssc`를 받은 뒤.
- 501 굽은 관 (Pipe Bend TL, G). 끝남.
- 501b Pipe Bend (MA). 끝남 (미량 기체·물방울 없음).
- 501c Pipe (IL) 강체 벽, 501d 유연 벽과 EL, G 입력. 끝남.
- 501e~ 관 (Pipe (IL/TL), Partially Filled Pipe, 3-Zone Pipe, Hydraulics 관, 저압 블록). 원문이 암호화라 문서 식 + Simscape 비교.
- 502 작동기 (단동·복동·회전, 쿠션, 마찰), 모든 분야. 502: 작동기 (IL) 4종 (단동, 복동, 단동·복동 회전) 끝남 (Simscape 6e-7). 502b: 단동·복동 (TL, G, MA) 6종 끝남 (Simscape 5e-6). 502c: 복동 (G-IL, TL-G) 끝남 (Simscape 1e-8). 502d: 회전 단동 작동기, 회전 관, 원심 힘 (IL) 끝남 (Simscape 1.4e-9). 502e: 실린더 마찰 (IL, TL, IL-PB) 끝남 (Simscape 1.2e-8). 502f: 위치 기반 작동기 (IL-PB) 2종 끝남 (Simscape 3e-7). 502g: 실린더 쿠션 (IL, IL-PB) 끝남 (Simscape 9.3e-9). 502h: 실린더 쿠션 (TL) 끝남 (Simscape 2.7e-9).
- 503 펌프·모터 (고정·가변 용량, 원심, 제트, 사판). 503: 고정 용량 펌프·모터 (IL) 끝남 (Simscape M1 1e-12, M2 9e-9). 503b: 가변 용량 펌프·모터 (IL) 끝남 (Simscape V1 2e-11, V2 5e-7). 503c: 고정 용량 펌프·모터 (TL) 끝남 (Simscape H1 1e-12, H2 3e-9). 503d: 가변 용량 펌프·모터 (TL) 끝남 (Simscape W1 2e-12, W2 1e-8).
- 501h: Pipe (IL) Simscape 대조 끝 (P1 7.5e-10, P2 1.6e-9). 표 마찰은 국부 저항 없음, 유연 벽은 변형 단면으로 마찰.
- 501i: Fluids Pipe (TL) 1차 (분할 = Foundation 관 연결, Simscape 1e-8). 501j: 공칭·표 마찰, 손실 계수, 높이 (Simscape J1–J3 3e-8). 남은 선택지 (다른 열전달, 유연 벽, 압축성 없음)는 501k로 미룸.
- 501l: Partially Filled Pipe (IL) 끝남 (식은 PC 탐침 12개, docs/reports/501l-partially-filled-pipe-probe.md; Simscape PF1 5e-12, PF2 2.3e-8).
- 501m: Partially Filled Pipe (TL) 끝남 (식은 PC 탐침 12개, docs/reports/501m-partially-filled-pipe-tl-probe.md; Simscape TPF1 4.6e-9, TPF2 3.7e-8, 온도 3.2e-6 K).
- 504 탱크·축압기. 504: 기체 충전·스프링 축압기 (IL), Tank (IL) 끝남 (Simscape A1 2e-8, T1 1.5e-9). 504b: 기체 충전 축압기 (TL), Tank (TL) 끝남 (Simscape C1 5e-8). 504c: Tank (G-IL), Tank (G-TL) 끝남 (Simscape GL1 2e-9, GL2 6e-9).
- 505 유체 인터페이스 5개, 물성 블록 (Predefined Properties).
- 506 터보 기계 (압축기, 터빈, 팬, 이젝터) G, MA, 2P. 506: G 5종 끝남 (Simscape 압축기 6e-4, 이젝터 2e-6, 나머지 1e-11 이하). 506b: MA 5종 끝남 (Simscape 압축기 2.4e-4, 이젝터 1.5e-5, 나머지 1e-8 이하).
- 507 열교환기 기본 부품 6종 끝남 (docs/tasks/507-heat-exchanger-fundamentals.md) → 508~ 열교환기 26개 (기본 부품 조립), 냉동 사이클.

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
| 501k Pipe (TL) 남은 선택지 (열전달 4, 단면 모양, 유연한 벽, 관성, 압축성 없음) | 0 (Pipe (TL)은 501i에서 셈) | 병합 | K1 6.7e-9, K2 1.3e-8, K3 7.9e-10, K4 1.35e-8, 탐침 66개 1.3e-10 |
| 502 작동기 (IL) (단동, 복동, 단동·복동 회전) | 4 | 병합 | L1 5.8e-7, L2 2.3e-7, R1 1.8e-8, R2 7.9e-9 |
| 502b 단동·복동 작동기 (TL, G, MA) | 6 | 병합 | T1 2.6e-7, T2 3.1e-9, G1 4.9e-8, G2 4.8e-8, M1 1.1e-8, M2 4.7e-6 |
| 502c 복동 작동기 (G-IL, TL-G) | 2 | 병합 | X1 8.6e-10, X2 1.2e-8 |
| 502d 회전 단동 작동기, 회전 관, 원심 힘 (IL) | 3 | 병합 | W1 1.4e-9, W2 1.1e-9 |
| 502e 실린더 마찰 (IL, TL, IL-PB) | 3 | 병합 | F1 1.2e-8, F2 1.9e-9 |
| 502f 단동·복동 작동기 (IL-PB) | 2 | 병합 | P1 2.6e-7, P2 3.2e-7 |
| 502g 실린더 쿠션 (IL) | 1 | 병합 | K1 9.3e-9 |
| 502g 실린더 쿠션 (IL-PB) | 1 | 병합 | 강제 기록으로 식 확인 (1.2e-13), K2 기준해 9.7e-11 |
| 502h 실린더 쿠션 (TL) | 1 | 병합 | K3 2.7e-9 |
| 502i Air Muscle Actuator (G) | 1 | 병합 | U1 3.6e-9, U2 5.0e-9 |
| 503e 원심 펌프 (IL, TL) | 2 | 병합 | 탐침 19개 1.3e-12, C1 4e-10, C2 2.5e-9, C3 1.1e-8, C4 3.6e-10 |
| 503f 사판, 밸브판 오리피스 (IL) | 2 | 병합 | 탐침 7개 (사판 1e-14, 오리피스 면적 3e-9), S1 1.6e-8, S2 1.2e-8, V1 5.2e-11, V2 5.2e-11 |
| 503g 압력 보상 펌프 (IL) | 1 | 병합 | 탐침 8개 (D 6e-12, ṁ 7e-12), P1 1.1e-9, P2 5.0e-10, P3 1.2e-9 |
| 503h 제트 펌프 (IL) | 1 | 병합 | 탐침 392행 (하한 포함) 1.1e-10, J1 1.1e-10, J2 5.2e-11, J3 2.3e-10 |
| 503h 제트 펌프 (TL) | 1 | 병합 | 탐침 250행 3.4e-5 (Simscape 기본 물 표 차이), J4 7.3e-12 |
| 501l 부분 충전 관 (IL) | 1 | 병합 | 탐침 11개 운동량 식 6e-6 Pa, PF1 5.1e-12, PF2 2.3e-8 |
| 501m 부분 충전 관 (TL) | 1 | 병합 | 탐침 5개 재현 3.4e-9, TPF1 4.6e-9, TPF2 3.7e-8 (온도 3.2e-6 K) |
| 505h SH 국부 저항 (Elbow, Local Resistance, Gradual·Sudden Area Change, T-junction, Pipe Bend) | 6 | 병합 | 탐침 129 변형 유량 3.9e-14, 표 1.4e-15, Pipe Bend 9.1e-11, 압축성 p_A 2.6e-5 Pa |
| 504d Receiver Accumulator (2P) | 1 | 병합 | 탐침 15개 식 잔차 (에너지 2.4e-6 W, D2 작은 유출 8.3 W), RA1 1.5e-7, RA2 3.3e-7 |
| 501n 3-Zone Pipe (2P) | 1 | 병합 | Simscape Z1 1.3e-5, 탐침 K1·G1·G2·E1·C1·W1·N1 1.8e-4 안, Z2 9.5e-3 (기체 영역이 생기는 순간) |
| 505i SH Pumps and Motors (고정·가변 용량, 압력 보상, 원심, 제트, 사판, 포트판, 각 센서) | 10 | 병합 | 정적 탐침 1.2e-12, 동적 기록 9개 회로망 1e-8 (사판 4.9e-7) |
| 505j SH 실린더 10종 (단동·복동, 회전, H-G, 단순, 쿠션, 마찰, 원심력), 축압기 2종, Reservoir | 13 | 병합 | 식 탐침 4.8e-14, 속도 강제 회로 3.6e-7, 동적 기록 9개 회로망 4.2e-7 |
| 505k SH Low-Pressure 8종 (관 LP 5, 탱크 2, 수직관), Pipelines 3종 (관로 2, 회전 관), Hydraulic Fluid | 12 | 병합 | 식 탐침 5.4e-12, 동적 기록 8개 회로망 2.7e-8 |
| 505l Hydraulic Fluid 유체 24가지 공개 물성 표 (sh_fluid_properties.jl, 블록 수는 505k에 셈) | 0 | 검토 | 측정점 1e-15, Simscape 차이는 PC 큐 대기 |
| 506 기체 터보 기계 (Compressor, Turbine, Fan, PD Compressor, Ejector (G)) | 5 | 병합 | 압축기 π 6.0e-4, τ 4.4e-4, 터빈 2.2e-12, 팬 5.2e-12, 용적형 7e-15, 이젝터 2.0e-6 |
| 506b 습공기 터보 기계 (Compressor, Turbine, Fan, PD Compressor, Ejector (MA)) | 5 | 병합 | 압축기 p_B 1.6e-4, τ 2.4e-4, 터빈 8e-15, 팬 9e-12, 용적형 8e-9, 이젝터 ṁ_S 1.5e-5 |
| 507 열교환기 기본 부품 (E-NTU, Specific Dissipation 열전달, HX·SD 인터페이스 G·TL) | 6 | 병합 | 열전달 Q 3e-14, 인터페이스 G C 3.2e-6·T_H 5e-9 K, TL C 9.1e-6·T_H 8e-11 K, SD 1e-10 (아주 작은 유량 행 3e-3) |
| 508a 열교환기·비소산 열교환기 (G-G, TL-TL, G-TL, G, TL) | 10 | 병합 | Simscape 170행 Q 최대 6.9e-6 (SD G-TL 작은 유량), 나머지 3e-7 이하 |
| 508b System-Level Heat Exchanger (G-G, TL-TL, TL-G) | 3 | 병합 | Simscape 107행: 명목 G-G 9.1e-5, TL-TL 1.5e-5; 탈명목 G-G 8.2e-3, TL-TL 2.3e-2 (낮은 유량 Nu 추정) |
| 508c Plate Heat Exchanger (TL-TL) | 1 | 병합 | Simscape 70행 Q 최대 1.8e-5, 포트 압력 손실 5.1e-6 |
| 508c System-Level Heat Exchanger (MA-MA, TL-MA) | 2 | 병합 | Simscape 66행: 명목 Q 4.6e-5; 탈명목 MA-MA 4.4e-3, TL-MA 1.9e-2; 응결 W 5.3e-2 |
| 505 유체 망 인터페이스 (TL-IL, 2P-TL, 2P-G, G-MA, 2P-MA) | 5 | 병합 | I1 2.9e-11, I2 8.2e-14, I3 2.9e-11, I4 2.9e-11, I5 6.6e-14 (추정 모두 맞음) |
| 505b 미리 정한 물성 (IL, TL, 2P) | 3 | 병합 | 없음 (MathWorks 표 대신 독립 자료: 냉매 12종 CoolProp, 물 IAPWS-IF97), CoolProp T_sat 0.094 K |
| 509 T-Junction (IL) (Crane, Custom, Constant) | 1 | 병합 | 탐침 60점 난류 1.6e-11, 층류 8.4e-8 (Constant 3.6e-4), τ 전환 8.7e-6 |
| 509b T-Junction (TL, MA) | 2 | 병합 | TL 온도 2.3e-9 K, 압력 0.012 Pa; MA 0.2 kg/s 압력 7.8e-4, 1 kg/s 1.6e-2 (원인 미확인) |
| 509c Y-Junction (IL, TL, MA) | 3 | 병합 | IL 촘촘한 탐침 1.8e-5 (TL·MA는 T와 같은 틀, 시험만) |
| 509c Cross-Junction (IL, TL, MA) Custom 꼴 | 3 | 병합 | IL 14 모드 22점 4.7e-11 (TL·MA는 같은 틀, 시험만) |
| 509c Cross-Junction Idelchik 꼴 | 0 | 병합 | C 공통 42점 4.4e-6 (흐름 비 처리 두 곳이 문서와 다름) |
| 510a 고정·가변 용량 펌프 (2P) | 2 | 병합 | 기준해 Q1 2.6e-10, Q2 3.9e-10; Simscape Q1 5.0e-7, Q2 4.8e-7 (평균 꼴은 PR 237에서 고침) |
| 510b 원심 펌프 (2P) | 1 | 병합 | 기준해 Q3 6.7e-10 (BDF, NDF); Simscape Q3 1.2e-6 |
| 510c 압축기·용적형 압축기·터빈 (2P) | 3 | PR | Simscape K1 5.3e-8, K2 7.4e-8, K3 3.9e-8 (블록 안 입구 상태 u_in, 압축기 지도·효율 꼴은 PC simlog로 찾음) |
| 508e System-Level Heat Exchanger (2P-2P), System-Level Condenser Evaporator (2P-TL, 2P-G, 2P-MA) | 4 | PR | Simscape 162행 (docs/reports/508e): 255에서 식을 고침 (docs/reports/255): 기본 포트 명목 ≤7.7e-3, 탈명목 ≤3.3e-2, 작은 포트 ≤4.4e-2 |
| 508e Condenser Evaporator (2P-G) + 2상 열교환기 인터페이스 | 1 | PR | Simscape 36행 (docs/reports/256): 35행 ≤ 1.5e-3, 2상 0.01 kg/s 행 2.0e-2 (B 포트 유량의 흔들림) |
| 508e Condenser Evaporator (TL-2P) | 1 | PR | Simscape 36행 (docs/reports/256): 35행 ≤ 8.7e-4, 2상 0.01 kg/s 행 2.7e-2 (B 포트 유량의 흔들림) |
| 508e Condenser Evaporator (2P-MA) | 1 | PR | Simscape 39행 (docs/reports/256): 마른 행 ≤ 9.4e-4, 젖은 증발 행 ≤ 8.2e-3, 2상 0.01 kg/s 1.3e-2 |
| 508e Plate Condenser Evaporator (TL-2P) | 1 | PR | Simscape 30행 (docs/reports/256): 29행 ≤ 2.6e-3, 물 0.05 kg/s 행 1.1e-2 |

## 509 접합부의 풀지 못한 문제 (2026-12-23 기록, 밸브 스레드)

| 문제 | 크기 | 아는 것 | 다음 할 일 |
|---|---|---|---|
| T-Junction (MA) 큰 유량 압력 차이 | 1 kg/s에서 상대 1.6e-2 (0.2 kg/s는 7.8e-4) | 유량 제곱에 비례. ρ̄는 부품 안 상태 p̄/(R_I T_I)일 때 작은 유량에서 0.1 % 안. simlog에 내부 변수 없음 | 운동 에너지·압축성 항이 ρ̄ 정의에 들어가는지 PC 탐침 (속도 바꾸기) |
| T-Junction (MA) 포트 온도 차이 | 1 kg/s에서 1.05 K (0.2 kg/s 0.042 K) | 유량 제곱에 비례. 접합부보다 유량원·저장조 포트의 운동 에너지 관례 차이로 보임 | 유량원 + 저장조만 있는 MA 회로를 Simscape와 비교 |
| T-Junction (MA) B_0 기본값 | 모름 (0.999995로 추정) | 탐침 점은 모두 모드가 분명해 영향 없음 | PC 대화 상자 목록에서 확인 |
| T-Junction (MA) Constant 꼴 | 탐침 없음 | 국부 저항 (MA) 꼴로 추정 | PC 탐침 |
| T-Junction (TL) 합류 모드 압력 | 손실 2.5–40 Pa에 0.012 Pa | 분기 모드는 1e-6 Pa. ρ̄ 후보 4가지 모두 같은 크기 | 포트 온도를 같게 한 합류 탐침 |
| Rennels 계수 | 문서 식에 0.2 하한만 둔 비를 넣으면 K 차이 최대 0.04 (f = 0.01), 0.34 (f = 0.1) | 촘촘한 탐침 (나뉨 A): 비마다 자기 하한 0.2에서만 포화한다 (주관 ṁ2/ṁ1, 가지 ṁ3/ṁ1, 위쪽 0.8 포화 없음). 식에 넣는 비 R′ = g_f(R)는 R ≤ 0.2에서 0.2, 위에서는 R과 다르고 f에 비선형이다 (f = 0.1: 0.25 → 0.2467, 0.5 → 0.5135, 0.8 → 0.8636, 0.95 → 0.9927). Y의 비 늘임 식과 다름. 관성 I = L/S (L = 다른 관 지름/2) | g_f 꼴 찾기 (f를 0, 0.05, 0.2로 바꾼 탐침이 있으면 좋음) |
| Cross Custom 두 번째 계수 | 쓰이는 조건 모름 | 22점 모두 첫 원소만 씀 | 문서 다시 읽기 |

## 인수인계 (다음 AI가 이것만 읽고 시작한다)

마지막 갱신: 2026-12-25, 256 응축기·증발기 4종과 HX (TL-MA)의 정확도 (아래 508e 절). 그 전: 255 System-Level 열교환기 9종의 정확도. 그 전: 508e Plate Condenser Evaporator (TL-2P)로 508e 끝 (아래 506·507·508 절). 그 전: 508e Condenser Evaporator (2P-G, TL-2P, 2P-MA). 그 전: 508e System-Level 2상 열교환기. 그 전: 501k Fluids Pipe (TL) 남은 선택지 (tl_pipe_sections.jl, 식은 PC 탐침 보고 docs/reports/501k-tl-pipe-probe.md).
501k: `FluidsPipeTL`이 선택지에 따라 `PipeTL` (기본), `FluidsPipeSegmentTL` (마찰·높이), `FluidsPipeSectionTL` (다른 열전달, 유연한 벽, 비원형 층류 값), `FluidsPipeIncompressibleTL` (압축성 없음)로 갈린다.
501k 결정: Simscape가 방식 조합에 따라 무시하는 매개변수 (거칠기, 공칭 열전달 유량, Re_lam/Re_tur)를 Nuri는 준 값대로 쓴다. 공칭 열전달 유량은 `heat_nominal_mass_flow_kg_s`로 따로 받는다. 기본 거칠기는 commercial 1.52e-6 m (Simscape 기본).
501k 주의: 압축성 없는 관의 숨은 압력 p*는 `initial_pressure_Pa`에서 시작한다 (Simscape는 시작 시각 p_I). `FluidsPipeIL`의 직사각형 층류 표와 면적 표 아래 끝 외삽은 TL과 다를 수 있다 (IL은 확인 안 함).
다음 할 일: 505l Simscape 차이 CSV가 오면 문서에 적기. 그 밖에 이 작업 폴더의 블록은 모두 끝났다 (미룸 목록은 아래 "다음 할 일" 절).
그 전: 2026-12-24, 505l Hydraulic Fluid 공개 물성 표 (sh_fluid_properties.jl, 출처는 docs/tasks/505l).
505l: `HydraulicFluidSH(; fluid, temperature_C)`가 공개 자료 표에서 ρ, ν, β를 읽는다 (ρ, ν, β를 주면 그 값). MathWorks 표는 쓰지 않았다.
Simscape와의 차이는 PC 큐 `simscape_lib_fluid_systems_sh_fluids_505l()` 결과 (유체마다 최대·중앙 상대 차이만)를 기다린다. 표를 Simscape 값에 맞추지 않는다.
그 전: 505k SH 저압 블록 8종·관로 3종·Hydraulic Fluid (sh_low_pressure.jl, 식은 docs/tasks/505k와 PC 탐침 보고, Simscape 2.7e-8 안).
SH (Hydraulics) 블록은 이것으로 모두 끝났다. 관 7종은 한 부품 `SHPipe{E}` (저항 관 N + 1개, 체적실 N개, 구간 관만 관성)이고 생성 함수로 나눈다.
505k 주의: Simscape 유체 표 (MathWorks 자료)는 저장소에 넣지 않는다. PC의 `simscape_lib_fluid_systems_sh_low_pressure_probe('fluids', 폴더)`가 local/에만 만든다.
505k 주의: 탱크 포트 유량은 국부 저항 식을 거꾸로 푼 닫힌 식 (`tank_port_pressure`)이다. 유량 식 q(p)로 두면 탱크와 유량 원천만 있는 회로에서 시작 Newton이 √ 꼴 때문에 오간다.
505k에 없는 것: 탱크 표의 Simscape 기본 16점 (끝점만 앎, 표 방식은 사용자가 표를 줘야 함), fluid_level_check, 구간 4개 이상 관의 Simscape 기록.
그 전: 505j SH 실린더 10종·축압기 2종·Reservoir 병합 (sh_cylinders.jl, 식은 docs/tasks/505j와 탐침 보고, Simscape 4.2e-7 안).
505j 정지 장치: 행정 끝에서 시작하는 Hard Stop 문제는 공통 코드에서 고쳐졌다 (PR 271, `crosses_from_rest`). SH 실린더의 감싸개 SHHardStop은 없앴다.
505j에 없는 것: 완전한 실린더의 위치 입력 방식 (InputSignal).
그 전: 505i SH Pumps and Motors 10종 병합 (sh_pumps_motors.jl, 식은 docs/tasks/505i와 탐침 보고, Simscape 1e-8).
방법은 505i와 같다: PC에 블록 묶음 탐침 (포트·매개변수 이름, 강제 정적 탐침, 동적 모델)을 맡기고 식 함수 → 회로망 시험.
IL 확인 거리: IL 고정 용량 손실 표 마찰이 ω < 0에서도 양 (tanh 곱). SH는 음. ω < 0인 IL Simscape 기록으로 확인할 것.
그 전: 501n 3-Zone Pipe (2P) 병합 (three_zone_pipe_2p.jl, 식은 docs/tasks/501n과 탐침 보고, Simscape Z1 1.3e-5).
501n 남은 것: Z2 기체 영역이 생기는 순간 9.5e-3 (PC 독립 적분은 6.2e-4), 시간에 따라 바뀌는 입력 경우 (E2, K4, R1)는 시험에 없다.
그 전: 504d Receiver Accumulator (2P) 병합 (receiver_accumulator_2p.jl, 식은 docs/tasks/504d, Simscape RA1·RA2 3.3e-7 안).
주의 (2상 공통, 고치지 않음): 에너지 절점 시작값 1.5e6 J/kg에서 건도 0.01 이하의 흐름이 Local Restriction (2P)을 지나면 시작 Newton이 수렴하지 않는다.
시험 회로는 NetworkBlock의 initial_algebraic에서 그 절점을 5e5로 시작한다 (receiver_accumulator_2p 시험). 2상 용량 펌프 막힘과 같은 원인일 수 있다.
그 전: 505h SH 국부 저항 6종 병합 (sh_local_resistances.jl, sh_pipe_bend.jl, 식은 docs/tasks/505h, Simscape 탐침과 1e-10 안).
SH 블록 공통: 유체는 회로망의 Custom Hydraulic Fluid (`with_domain_parameters`), 압력은 게이지, 층류 경계는 압력비 (p_avg + p_atm 사용) 또는 Re_cr.
다음 SH 블록도 PC 탐침 (압력 강제 곡선) → 식 맞추기 순서가 빠르다 (원본 모두 .sscp, 문서 식은 그림).
그 전: 508b System-Level 열교환기 3종 (Driveline 스레드), 501m 부분 충전 관 (TL) (Simscape TPF2 3.7e-8), 케이스 파일 (CLI) 등록, 501l 부분 충전 관 (IL). 503 펌프 묶음도 Simscape 대조까지 끝났다.
CLI 등록 (Codex 검토 지적 반영): case_registry_fluid_systems.jl이 이 폴더 부품 62종을 케이스 파일 type으로 등록한다 (터보·열교환기는
case_registry_turbomachinery.jl). 케이스 키 = 생성자 키워드, type = 타입 이름의 snake_case (예: jet_pump_tl, tank_g_il, double_acting_actuator_il_pb).
숫자 배열은 Vector{Float64}, 행 배열은 행렬로 바꾼다. 습공기 묶음 (moist_air)은 아직 케이스 키가 없다. 새 부품을 만들면 이 파일에 한 줄 더하고
test/lib_fluid_systems/case_registry.jl 표에도 더한다.
분담 (2026-12-23, 코디네이터): 506 터보 기계 10종과 507 열교환기 기본 부품 6종은 Driveline 스레드가 맡는다. 이 스레드는 작동기, 실린더 쿠션·마찰, 그 밖의 나머지.
506·507·508 (Driveline 스레드 담당, 2026-12-23 갱신): 506 G 5종, 506b MA 5종, 507 열교환기 기본 부품 6종 병합, 508a 열교환기 10종 (docs/tasks/506b-*, 507-*, 508-heat-exchangers.md). 다음 순서:
1. 508a 열교환기·비소산 열교환기 10종 끝 (docs/tasks/508-heat-exchangers.md, heat_exchangers.jl). 조립은 한 부품
   (`TwoFluidHeatExchanger`, `SingleFluidHeatExchanger`) 안에서 507 인터페이스 식을 부분 LocalView로 부른다 (회로망에 신호 연결이 없음).
   T_H는 부모 내부 미지수, 두 유체의 물성 묶음은 공통 훅 `port_parameter_group`으로 나눈다.
   508b System-Level G-G, TL-TL, TL-G 끝 (docs/tasks/508b-system-level-heat-exchangers.md, system_level_heat_exchangers.jl).
   한 부품 `SystemLevelHeatExchanger{S1, S2}`, 쪽 타입 `SystemLevelSide{F}` (F = GasProperties 또는 ThermalLiquidFluid)로 물성 함수만 나눈다.
   MA 쪽은 side_density/side_enthalpy/… 와 포트 행 (`system_level_port_rows`), 저장 (`system_level_rates`)을 더하면 된다.
   G 맞춤은 정상 3구간 모델 (`system_level_steady_heat`)로 한다. 그 모델은 회로망 정상 상태와 TL 1e-5 안에서 같아서 Nu 꼴을 빨리 고르는 데 쓴다
   (탈명목 행 Q를 몇 초 만에 다시 셈). 기체 큰 유량 (ṁ = 10)은 운동 에너지 때문에 정상 모델이 틀리니 회로망으로 본다.
   남은 것 (docs/tasks/508b "알려진 차이"): 낮은 유량 Nu 꼴 (TL 탈명목 2.3%), 교차 흐름 배치, 벽 열용량. [TL-G Simscape 기록 12행](../reports/508b-tlg-comparison.md)은 2026-12-28에 추가했다. 1% 유량에서 6.86% 차이가 남았다.
   비교 자료 원본 (PC 기록)과 분석 메모: 프로젝트 파일 fluid-hx508/ (저장소 밖).
   508c Plate HX (TL-TL) 끝 (docs/tasks/508c-plate-heat-exchanger.md, plate_heat_exchangers.jl). 508a 조립에 쪽 유동 모델
   `PlateFlowModel`만 바꿔 끼웠다 (인터페이스 TL의 유동 모델 훅: heat_exchanger_pressure_loss, heat_exchanger_heat_coefficient,
   heat_exchanger_port_area, tl_interface_threshold, tl_interface_reference_flow, add_tl_interface_momentum!).
   두 노드 사이 전도는 TwoFluid 훅 `add_heat_exchanger_conduction!`. ENTU 배열에 :counter, :parallel (방향 무관) 추가.
   Simscape 70행 Q 1.8e-5, Δp 5.1e-6. 식 찾는 요령: 정상 상태 CSV의 T_in, T_out, p로 평균 물성을 만들어 f·Re를 역산하면
   층류 (상수), 섞음, 난류 구간이 바로 보인다 (몇 초).
   508c System-Level MA-MA, TL-MA 끝 (docs/tasks/508c-system-level-moist-air.md, system_level_heat_exchangers_ma.jl).
   508b 회로망 부분을 쪽 종류별 함수 (system_level_side_rows!, system_level_side_derivatives!, system_level_side_heats,
   system_level_offsets 등)로 나누었다. 새 쪽 종류 (2P)는 SystemLevelSide{매질}에 이 함수들과 정상 모델
   (system_level_steady_side!), 맞춤 (system_level_unit_conductance)만 더하면 된다. 508b 결과는 같다.
   식 찾는 요령: 정상 3구간 모델을 따로 써서 (몇 초) 구간 식 변형을 CSV 전 행과 비교한 뒤 부품으로 옮겼다.
   주의: 습공기 벽 식은 이슬점에서 꺾여 시작 Newton이 두 값을 오간다 → 이슬점 건너는 벽 걸음을 반씩 줄이는 제한
   (system_level_limit_walls!). 2P 응축·증발 쪽도 같은 꺾임이 있을 수 있다.
   남은 10종: System-Level 4종 (2P-2P, Condenser Evaporator 2P-G/2P-MA/2P-TL),
   HX (TL-MA), Cooling Tower (TL-MA), Condenser Evaporator (2P-G, 2P-MA, TL-2P), Plate Condenser Evaporator (TL-2P).
   508d HX (TL-MA) 끝 (docs/tasks/508d-heat-exchanger-tl-ma.md, heat_exchanger_tl_ma.jl). 쪽 기하 (관·관군·일반)는
   `HeatExchangerGeometry` 하나로, 507 TL 인터페이스의 유동 모델 훅 (pressure_loss, heat_coefficient)을 구현한다.
   습공기 쪽은 이 부품 안 체적. Simscape 41행: 256에서 식을 고친 뒤 마른 Q 9.4e-4, 젖은 Q 1.2e-2, 응결 1.4e-2, 관군 압력 손실 6.3e-3.
   PC 탐침 기록: benchmarks/data/simscape_lib_fluid_systems_508d_{inventory.txt, hx_tlma.csv, cooling_tower.csv}.
   inventory.txt에 남은 9종의 포트·대화 상자 이름이 있다.
   508d Cooling Tower (TL-MA) 끝 (docs/tasks/508d-cooling-tower.md, cooling_tower_tl_ma.jl, 입력 신호 방식만).
   Simscape 32행 Q·E 명목 4e-5, 대부분 1.3e-4, 냉각탑 열량 지정 4e-3 (알려진 차이 4가지는 문서).
   요령: 입력 신호 방식은 Simscape 내장 기본 습공기 표를 쓴다 (Moist Air Properties 블록이 닿지 않음) → PC가 받아 적은
   표 (benchmarks/data/simscape_lib_fluid_systems_simscape_default_moist_air.txt)를 벤치의 simscape_default_moist_air()로
   읽어 비교한다. 같은 표로 바꾸자 c_s (입구·수조 온도 사이 포화 엔탈피 기울기)가 기록 CR과 1e-4로 맞았다.
   남은 것: 습공기 포트 방식 (공기 체적 24 m³; Nuri 표 기록 508d_cooling_tower_nuri.csv 16행 있음).
   508e System-Level 2P-2P, Condenser Evaporator (2P-TL, 2P-G, 2P-MA) 끝 (docs/reports/508e-two-phase-system-level.md,
   system_level_heat_exchangers_2p.jl). 2상 쪽 = `SystemLevelSide{SystemLevelTwoPhase}` (상태 p, u₁..₃, 영역 가중 UA,
   4 × 4 질량 일관 동역학). 공통 훅 추가: system_level_steady_initial, system_level_inlet_temperature,
   system_level_steady_step_limits (G·TL·MA 결과 그대로). 벤치 bench_system_level_two_phase.jl은 약 15분 걸린다
   (BENCH_TAGS, BENCH_PRINT_ROWS, BENCH_ROWS_ONLY 환경 변수로 행만 돌린다).
   255 (2026-12-25): System-Level 9종의 식을 Simscape 기록으로 확정했다 (docs/reports/255-system-level-two-phase-accuracy.md).
   핵심: Re는 포트 면적 S와 D = √(4S/π), 층류 바닥 (3.66^2.5 + Nu^2.5)^(1/2.5), 두 쪽의 비는 명목 입구 → 출구 한 구간의 UA,
   2상은 구간 사이에도 역류 섞임. 2상 유량 문턱은 명목의 1e-2 (1e-4면 적분이 멈춘다). 비교 회로의 유량원은 `power_spec=:none`.
   남은 것: 명목의 1~3%인 유량 (G 11.5%, TL 6.3%), 2P-TL 출구 지정 행 3.3%, 교차 흐름, 벽 열용량, 응결수 날림.
   508e Condenser Evaporator (2P-G) 끝 (condenser_evaporators_2p.jl, docs/reports/508e-condenser-evaporator.md).
   2상 쪽 = 새 2상 인터페이스 `TwoPhaseHeatExchangerInterface` (heat_exchanger_interface_2p.jl, 507 틀: 상태 p, u, ρ_c,
   운동량 p_X − p_I = Δp/2, 열 포트 T_H = T_I). 기체 쪽 = 507 기체 인터페이스에 508d 쪽 기하. 블록이 TL-MA처럼
   부분 LocalView로 두 인터페이스를 부르고 영역 E-NTU 열 + 체적 사이 전도를 열 포트 절점에 흘린다 (기울기는 중앙 차분).
   열 식 요점: 2상 영역 A = √(ρ_SL/ρ_SV) − 1 (문서 글과 다름), 전도 R_cond의 k는 포화 증기 k_SV, 단상 물성은 입구·체적
   평균. Simscape 37행 2분. 주의: (1) 2상 관 Pipe2P를 쓰지 마라 — 포트 손실 ≈ 1e-3 Pa라 작은 유량에서 시간 걸음이
   1e-8 s까지 준다 (인터페이스도 허용 오차 1e-7이면 같다 → 벤치 1e-3). (2) 건도 평균 식은 폭이 작으면 전개식
   (빼기 잡음이 시작 Newton을 두 점 사이로 오가게 했다).
   508e Condenser Evaporator (TL-2P) 끝. 두 블록은 한 타입 `CondenserEvaporator2P{O}` (O = 다른 쪽 인터페이스,
   two_phase_first로 쪽 순서). 다른 쪽 물성은 `ce_other_properties(other, p, T_in, T_volume)` 한 함수만 더하면 된다.
   부품 안 번호는 `ce_layout` (쪽 1 먼저). 열액체 관군 행의 차이는 256에서 고쳤다.
   508e Condenser Evaporator (2P-MA) 끝. 따로 된 타입 `CondenserEvaporator2PMA` (공통 상위 AbstractCondenserEvaporator2P,
   영역 걷기 `ce_2p_convection`을 건조·습윤 두 번). 습공기 쪽은 TL-MA에서 뽑은 `ma_side_*` 함수 (습공기 쪽 LocalView:
   포트 절점 6, 내부 7 = 포트마다 ṁ, Φ, ṁ_w + Q, 상태 3). 젖은 증발 행 +1 %는 원인 모름.
   벤치 주의: PC 기록 회로는 유량원이 언제나 A2 쪽 (공기가 B2로 들어가면 B2가 입구 저장조에 바로 붙음).
   508e Plate Condenser Evaporator (TL-2P) 끝. 이것으로 508 열교환기 26종 끝. `CondenserEvaporator2P{O}`의 별칭
   (O = 판 유동 모델의 TL 인터페이스). 2상 인터페이스는 유동 모델 F에 대해 일반화 (`TwoPhaseHeatExchangerInterface{F}`),
   `PlateFlowModel`에 전열 면적·φ·오염. 판은 영역마다 열액체 온도가 바뀐다.
   256 (2026-12-25): 응축기·증발기 4종과 HX (TL-MA)의 식을 Simscape 기록으로 확정했다
   (docs/reports/256-condenser-evaporator-accuracy.md). 핵심: NTU와 C_r에 바닥값 c₀ = (k₁S₁/D₁ + k₂S₂/D₂)/2, 열전달 Re는
   √(Re² + 10²), 2상 쪽 단상 물성은 평균 비내부에너지의 상태에서, 판의 영역 열은 영역 엔탈피 변화의 비로 나눈다
   (`ce_2p_share_heat`), 관군 압력 손실에 줄 수 항. 판의 2상 0.01 kg/s 행은 정상 상태까지 약 4000 s가 걸리니 비교는 20000 s까지 푼다.
   남은 것: 벽·판 열용량 (wall_thermal_mass, plate_thermal_mass), 젖은 공기 등가 비열의 정확한 식 (1.7%),
   판 증기 영역의 길이 (1~9%), 관 블록 2상 0.01 kg/s 행 2~3% (포트 손실이 0.001 Pa라 B 포트 유량이 흔들린다).
   빠른 실험: 기록 상태 (u_in, u_out, T_in, T_out)로 `ce_2p_heat`를 부르면 30행이 몇 초다.
   PC 기록은 benchmarks/data/simscape_lib_fluid_systems_508e_*.csv (행 목록 508e_notes.txt).
   MA·2P 쪽은 507에 인터페이스가 없다 → PC 탐침으로 MA·2P 인터페이스 구조부터 (응결, 상변화). System-Level은 명목 운전점에서 맞추는 꼴이라 따로 탐침.
   508a 남은 것: 벽 열용량 (wall_thermal_mass, 벽 두 마디 mass_wall 1 kg, cp_wall 490). Nusselt 표 기체 쪽·HX (G) 셸 2 행은 Simscape가 끝내지 못해 비교 자료에 없다.
   주의 (507에서 배움): Simscape 비교 회로의 저장조·유량원 면적은 100 m²로 둔다 (기본 0.01이면 포트 마디 온도가 블록 안쪽에 끌려 T_H가 수십 K 틀림). 열액체는 Nuri 물 표 (IF97, 공기 0)를 Thermal Liquid Settings에 넣어 돌린다 (기본 물 표는 c_p 5e-4 다름). 벤치는 노드 상태를 기록값에 두고 시작 시각 대수 해로 비교한다 (bench_heat_exchanger_interfaces.jl의 air_free_water, interface_outputs).
   표 열전달: Colburn Nu = j(Re) Re* Pr^(1/3), Nusselt Nu(Re, Pr) (Re*는 곱하는 수에만). HX (TL) 풍상 문턱은 숨은 2 μ_I S/D_h.
2. 507 남은 것: E-NTU 벽 열용량, TL 압축성 없음 모드, SD 인터페이스 ṁ ≈ 0 근처 (탐침 안 함).
3. 506 남은 차이 (압축기 κ는 정확한 꼴로 해결, 2026-12-23): 이젝터 혼합 속도 전환 구간 (506 문서 "알려진 차이"), Turbine (MA) 응결 모델 (자료 ma_turbine_condensation.csv 있음).
505 (밸브 작업 폴더 스레드 담당, 2026-12-23): 인터페이스 5종 병합 (docs/tasks/505-fluid-interfaces.md, 파일 fluid_interfaces.jl).
   Simscape 대조 끝 (최대 2.9e-11, 포트 순서·humidity_spec 열거형·2P 물성 매개변수 추정 모두 맞음). 상태 없는 회로라 Simscape는 국소 풀이기 (0.01 s)로 돈다. 습공기 유량 센서는 energy_flow_measure 끄기.
   505b 병합 (docs/tasks/505b-predefined-fluid-properties.md, 파일 predefined_fluid_properties.jl, 표 predefined_fluids/*.csv).
   물성 블록 원본과 표는 MathWorks 자료라 커밋 금지. 냉매 표는 generate_two_phase_tables.py (CoolProp, MIT)로 다시 만든다.
   IL·TL은 물만, 2P는 물 + 냉매 12종. 남은 것: R454B (CoolProp에 없음), 기름·글리콜·바닷물 (CoolProp 비압축 자료로 가능), Simscape 대조 스크립트.
   주의: 2P와 기체 포트 대류의 역류 문턱 유량이 커서 (2P q_rev, 기체 Mach_rev ρ a S) 작은 유량에서 전엔탈피가 섞인다.
   기준해는 그 섞임을 식에 넣거나 저장조 온도를 같게 둔다.
509 접합부 (밸브 작업 폴더 스레드 담당, 2026-12-23): T-Junction (IL) 병합 (명세 docs/tasks/509-fluid-junctions.md, 탐침으로 찾은 식과 명세 수정 제안은 docs/reports/509-fluid-junctions.md, 파일 fluid_junctions.jl).
   원본 9개 모두 .sscp. PC 탐침 CSV benchmarks/data/probe_509_*.csv (T IL 4모델, 계단·증가, T TL·MA Custom, Y·Cross IL).
   찾은 규칙: ρ̄ = 세 포트 밀도 평균, 손실 문턱 Re_c, 모드 문턱 Re_0, K는 τ 1차 필터, Crane 20/60 f_T, Constant = 국부 저항 셋.
   509b: TJunctionTL (fluid_junctions_tl.jl), TJunctionMA (fluid_junctions_ma.jl). 탐침 probe_509b_*.csv (Nuri 물 표 공기 0, Nuri 습공기 표).
   MA 문턱은 S_min √(2ρ̄p̄(1−B_lam)), ρ̄ = p̄/(R_I T_I) (PC 진단). 큰 유량 (1 kg/s)에서 압력 1.6 %, 포트 온도 1 K 차이가 남는다
   (둘 다 유량 제곱에 비례, 원인 미확인: 운동 에너지 관례 추정). B_0 기본 0.999995는 추정. MA Constant는 탐침 없음.
   남은 509 일: Rennels (문서 식과 K가 x의 2차식만큼 다름, ±0.013; probe_509b_t_il_rennels_fine.csv로 맞출 수 있음, 관성 I = L/S),
   케이스 파일 type: t_junction_il/tl/ma, y_junction_il/tl/ma, cross_junction_il/tl/ma (case_registry_fluid_systems.jl 끝).
   509c: Y-Junction (IL·TL·MA) 병합. TL·MA는 `JunctionTL{L}`, `JunctionMA{L}` (L = T/Y/CrossJunctionIL)로 공통이고
   포트 수 n (`junction_port_count`)에 대해 일반이다. 새 접합부 법칙은 junction_port_count, junction_port_areas,
   junction_critical_reynolds, junction_zero_flow_reynolds, junction_time_constant, junction_mode_from_flows,
   junction_loss_targets, junction_has_modes를 정의하면 TL·MA가 붙는다.
   Y 흐름 비 x′ = clamp(½ + (x − ½)/(1 − f/2), s, 1 − s) (f = smoothing_factor 0.01, s = saturation_ratio 0.2, PC 탐침).
   509c Cross: CrossJunctionIL/TL/MA (fluid_junctions_cross.jl) Custom 꼴만. 14 모드: 기준 포트 K = 0, 맞은편 직진, 나머지 꺾임
   (수직은 X+1 꺾여 들어옴, X+3 꺾여 나감). 계수 벡터 [주관, 가지]는 탐침에서 첫 원소만 쓰여 첫 원소를 쓴다.
   Cross Idelchik (`loss_model=:idelchik`, C 공통 모임·나뉨만): 식은 CrossJunctionIL docstring. 문서와 다른 점 (탐침으로 찾음):
   모임 가지의 D/B 비 y = x′(|ṁ_D|/|ṁ_B|) 하나를 B (g = 1 + y), D (g = 1 + 1/y)가 함께 쓴다; 나뉨 가지는 A′(R)(1 + R²)/R²
   (문서 (1/R + 1)²와 다름). 다른 모드는 K = 1 (탐침 없음, 추정).
   다음 509 일: Rennels (위 "풀지 못한 문제" 표).
510 2상 유체 기계 (밸브 작업 폴더 스레드 담당, 2026-12-23): 명세 docs/tasks/510-two-phase-machines.md, 보고서 docs/reports/510-two-phase-machines.md.
   510a 용량 펌프 2종 (two_phase_displacement_pumps.jl): IL 기계 식 + 점성 배율 + 2P 포트 대류. 포트 밀도·점성은 ũ ≤ 0으로 잘라 읽는다
   (자르지 않으면 2상 절점 시작값에서 t = 0 Newton이 수렴하지 않는다). Simscape Q1, Q2는 PC 큐 (포트 순서 추정).
   510b 원심 펌프 (two_phase_centrifugal_pump.jl, 명세 docs/tasks/510b): 503e 곡선 + ρ_A. 체적실 없는 회로는 시작 Newton 실패
   (명세 "알려진 한계"), 시험 회로는 b에 체적실. Q3 DOPRI5는 특이 행렬이라 BDF·NDF만.
   510a 평균 꼴 (PC simlog): ρ̄ = 1/((v_A+v_B)/2), μ̄ = (μ_A+μ_B)/2 (μ 표 = 격자점 ν/v). Simscape 2P 펌프 포트는 IL 펌프 꼴 LConn [(D) B], RConn [R C A].
   510c 탐침 (PR 242, benchmarks/data/probe_510_*.csv, 대화 상자 probe_510_dialogs.txt): 압축기·터빈 Δh_s = ht(u_s, p_B) − ht(u_A, p_A),
   s(u_s, p_B) = s(u_A, p_A) (물성표 엔트로피), ht = u + p v + (v ṁ/S)²/2, 출구 속도는 등엔트로피 상태의 v (터빈 1.5e-6, 압축기 7e-5).
   압축기 축 일 = fluid_power/η_m, 터빈 = fluid_power·η_m. 보정 ṁ_c = ṁ√(T_A/T_ref)/(p_A/p_ref), ω_c = ω/√(T_A/T_ref) (기준 0.101325 MPa, 373.15 K).
   터빈 ṁ_c = ṁ_nom √((1 − 1/r²)/(1 − 1/r_nom²)), r = p_A/p_B (두 점 확인). 용적형 압축기 ṁ = D ω η_v/v_A, η_v = 1 + c − c r^(1/n),
   T_B = T_A r^((n−1)/n), 축 일 = 폴리트로프 일 n/(n−1) p_A v_A (r^((n−1)/n) − 1)/η_m. 압축기 해석 지도·효율은 기체 압축기와 같음 (탐침 9e-4).
   포트: 압축기·용적형 LConn [A C], RConn [B R], 터빈 LConn [A R], RConn [B C].
   510c 끝 (two_phase_turbomachines.jl, 명세 docs/tasks/510c): 등엔트로피 도구 two_phase_isentropic_state (엔트로피 이분법 + 음함수 정리 이중수),
   two_phase_isentropic_total_work. 세 기계 모두 블록 안 입구 상태 u_in을 내부 미지수로 둔다 (ht(u_in, p_A) + w = ht_I, 포트 A 대류만 절점 u).
   이것이 Simscape 차이 (K2 2.3e-2 → 7e-8)의 원인이었다 (PC simlog, PR 256). 압축기 (2P)는 공통 지도·효율 함수를 부른다
   (P(Ñ, n) = Ñ (Ñ² + 0.01²)^((n−1)/2), 효율 X = p̃/((m̃+0.01)(m̃²+0.01²)^((e−2)/2)) − m̃; 이 탐침에서 찾아 PR 259에서 G·MA에도 넣음).
   용적형은 출구 u_2도 내부 미지수 (T(u_2, p_B) = T_in r^((n−1)/n)), 시작 3 MJ/kg (2상 영역이면 온도 식 특이).
   시험 회로 K1–K3은 과열 수증기, b에 체적실 1e-3 m³. 압축기는 체적실 시작 압력이 속도선 최대 압력비를 넘으면 해가 없다 (서지).
   Simscape 저장조는 temperature_spec = VaporTemperature여야 한다 (기본은 증기 온도를 포화 액체로 자름).
   남은 일: 용적형 등엔트로피 모델·공칭 유량 지정, 표 지도, 압축기 초크 처리 (탐침과 다름).
   510 6종 끝. 다음: Rennels (509, PC 탐침 probe_509d 대기), 3-Zone Pipe (2P) 등 아래 4번.
방침 (2026-12-22, 코디네이터 제안, 사용자 방침 "일단 만들고 최적화"): 끝난 블록의 추가 선택지 (501k 등)는 미루고 아직 없는 블록을 먼저 만든다.

다음 작업 순서:

1. 503e 원심 펌프는 끝났다 (곡선 식은 docs/tasks/503e). Simscape 유량 센서 (TL)는 에너지 유량 출력을 꺼야 신호 포트가 하나다.
   주의 (원인 확인됨, 모델 설정 문제): 부피 없는 TL 고리가 같은 저장조로 돌아오면 저장조로 드나드는 알짜 유량이 0이다.
   그러면 펌프 일 P = ṁΔp/ρ가 저장조 포트 열전도 (G = k/c·A/L ≈ 1.3e-5 kg/s)로만 빠져 ΔT = P/(G c_v)가 된다.
   C4 운전점 (약 200 W)에서는 수천 K라 Newton이 멈춘다. 낮은 속도 재현에서 이 식과 4e-4 안에서 맞아 공통 코드는 맞다.
   TL 시험 회로는 출구를 다른 저장조로 보내거나 열용량 있는 체적실을 둔다.
2. 503 남은 펌프 (식은 PC 탐침으로 모두 확인됨, PR 158의 탐침 스크립트 머리 주석과 기록 CSV에 있다):
   - 503f 사판·밸브판 오리피스는 끝났다 (Simscape S1–V2 최대 6.3e-8).
     주의: MATLAB 도우미 set_initials는 시작값 변수를 모두 지정하면 빈 반복으로 오류가 났다 (pump_auxiliary.m에서 고침, 새 스크립트는 그 판을 복사).
   - 503g Pressure-Compensated Pump (IL): 끝났다 (VariableDisplacementPumpIL 감싸기, 문턱 D_min/2). Simscape P1–P3 1.2e-9.
     미룬 것: displacement_dynamics (제어 압력 1차 지연, 정상 상태 시작; 탐침 기록 dynamics*.csv 있음), 입력 효율·손실 방식.
   - 503h Jet Pump (IL)는 끝났다 (jet_pump.jl, 식은 docs/tasks/503h). Newton은 p_N 하한과 유량 보정량 한도가 있어야 수렴한다.
     J1, J2 동적 기록은 흡입이 거의 늘 역류한다 (PC 관찰). 흡입 정방향은 J3이 확인한다.
     Simscape Pressure Source (IL) 포트는 LConn [A 신호], RConn [B].
   - Jet Pump (TL)도 만들었다 (JetPumpTL, 내부 미지수 12개). 물성은 표 밖에서 선형 외삽 (`tl_extrapolated_property_dual`).
     ν̄ = (ν_A + ν_N)/2는 추정이다 (PC 탐침과 J4가 구별하지 못함, 점성 보정이 약 4e-9).
   - 503 펌프 묶음에서 미룬 것: 압력 보상 펌프 용량 동특성·입력 손실 방식, Air Muscle 짧은 끝 확인.
   - 501l Partially Filled Pipe (IL) 끝 (partially_filled_pipe.jl). ρ₀ 압력은 매개변수 density_pressure_Pa (Simscape는 시작 평균 압력).
   - 501m Partially Filled Pipe (TL) 끝 (partially_filled_pipe_tl.jl, 식은 docs/tasks/501m). 상태 [l, T, p̃]. 숨은 압력 p̃의 시작값은
     initial_pressure_Pa (Simscape는 시작 평균 압력). 부분 충전인 채 잠기면 Simscape처럼 Φ_A를 관 에너지에서 뺀다 (물리적으로는 틀림).
     확인 못 한 것: 빈 관 다시 채우기 (Simscape도 못 풂), 짧은 관 포트 길이 척도 (Nuri는 L/2, 5 D_h 한계).
4. 다음 (분담 2026-12-23: 509 접합부 9개는 밸브 스레드): 2상 기계 6종 (고정·가변 용량 펌프, 원심 펌프, 압축기, 용적형 압축기, 터빈 (2P)),
   3-Zone Pipe (2P)는 501n으로 끝, Receiver Accumulator (2P)는 504d로 끝,
   Hydraulics (SH) 나머지 블록 (국부 저항 6종은 505h로 끝), 501k.
   2상 용량 펌프 초안이 프로젝트 파일 lib_fluid_systems/wip/two_phase_displacement_pumps.jl에 있다 (저장소 밖. 식은 TL 기계와 같고 ρ̄ = 포트 절점 밀도 평균). 막힌 곳: 시험 회로 시작 Newton이
   "증기, ṁ → 0" 가짜 해로 끌려간다 (2상 영역 시작값 u = 1.5e6에서 ρ(u)가 작아 ṁ = ρ̄ D ω가 0으로 감).
   포트 절점 u 걸음 위한도 (포화 액체), ṁ 부호 뒤집힘 제한을 넣어도 아직 수렴하지 않았다. 다음 시도: 공통 시작값 대신
   부품이 액체 쪽 시작을 주는 방법, 또는 펌프 입구를 체적실 (상태)로 두는 시험 회로.
3. 505 유체 인터페이스·물성 (Predefined Properties)은 밸브 작업 폴더 스레드가 맡는다 (코디네이터 배정, 2026-12-23).
   작동기 묶음 (502–502i)은 끝났다. Air Muscle 짧은 끝 Simscape 확인은 미룸.
   밸브 공용 smoothed_opening_fraction이 Simscape 식으로 바뀌었다 (PR #132). 쿠션의 같은 식을 그 함수로 바꿀 수 있다 (미룸).
   쿠션 (IL, IL-PB, TL)은 모두 끝났다. 아래 TL·IL-PB 메모는 참고용이다.
   IL-PB (참고): 경로 .../Auxiliary Components/Cylinder Cushion (IL-PB). 포트 피스톤 F 쪽 (기본) LConn [B Af Bf], RConn [F], 피스톤 B 쪽이면
   LConn [B Bf Af] (Af, Bf 순서가 바뀜). 배치는 ComponentPath와 SourceFile을 둘 다 ...cylinder_cushion_F_IL_PB / _B_IL_PB로.
   매개변수는 IL과 같고 x0, mech_orientation은 없다. 플런저 위치 x = x_F − x_B (두 배치 같은 부호), λ = (x − L_pl)/(D/4).
   체크 밸브는 Af → Bf로 열린다 (IL의 A, B 자리에 Af, Bf). 시작값 변수 없음.
   TL: 경로 Thermal Liquid/Actuators/Auxiliary Components/Cylinder Cushion (TL), 포트 LConn [C A], RConn [R B], IL 이름에 piston_area
   (0.01 m², 세 저항의 포트 면적, 유량에 1/√(1 − (S/A_p)²))가 더 있다. C_d 0.64, Re_c 150, 회복 없음.
   고정 오리피스는 Local Restriction (TL) 꼴 Δp = ½ρ̄(1 − r²) v √(v² + v_c²), v_c = Re_c ν̄ √(π/(4S))/C_d.
   플런저 틈과 체크 밸브는 IL 꼴 ṁ = C_d S √(2ρ̄/(1 − r²)) Δp/(Δp² + Δp_c²)^(1/4) (Nuri OrificeTL을 그대로 쓰면 작은 누설에서 2.3% 틀림).
   에너지: 저항마다 Φ_A + Φ_B = 0 (저장·열 손실 없음).
   주의: 유량이 정해진 마디에 √Δp 꼴 저항을 이으면 Newton이 Δp 부호를 뒤집으며 돈다 → limit_newton_step! (쿠션 파일 참고).
   Simscape 이름 (PC 확인): Cylinder Cushion (IL) 경로 Isothermal Liquid/Actuators/Auxiliary Components, 포트 LConn [C A],
   RConn [R B], area_plunger 1e-4, length_plunger 1e-3, x0 0, mech_orientation (foundation.enum.MechOrientationTranslational),
   area_cushion_orifice 1e-6, area_leak_plunger 1e-7, p_crack_differential 0.01 MPa, press_max_differential 0.1 MPa,
   check_valve_area_max 1e-4, check_valve_area_leak 1e-10, smoothing_factor 0.01, 시작값 변수 없음.
   Air Muscle (G) Gas/Actuators, 포트 LConn [A C H], RConn [R]: actuator_length_init 0.575, braid_length_nom 0.65, turn_count 4.7,
   model_stretch (fluids.gas.actuators.enum.BraidStretching.Inelastic/Elastic), num_braids 80, braid_strands 3, D_strand 0.25 mm,
   E 3 GPa, t_k 0.75 mm, area_A 0.01, pressure_spec (fluids.gas.actuators.enum.PressureSpecification), environment_pressure,
   braid_stiff 1e6, braid_damp 1e4, 시작값 p_I, T_I (High), rho_I (None).
   Simscape 스크립트에서 피스톤 쪽 배치를 바꾸려면 ComponentPath와 SourceFile을 둘 다 바꾸고 그 뒤에 매개변수를 준다.
   주의: 열액체 포트가 있는 부품은 port_domains에 ThermalLiquidEnergy 칸과 port_node_suffixes (#T)를 함께 둔다.
   주의: 구조체와 필드 수가 같은 위치 인자 바깥 생성자는 기본 생성자를 덮어써 NuriNetwork 미리 컴파일을 깨뜨린다.
2. Cylinder Cushion (IL, TL, IL-PB) (PC 조사, 2026-12-23): A–B 사이 병렬 3개 (C_d 0.64, Re_c 150, 포트 면적 ∞, 회복 없음):
   고정 Local Restriction (area_cushion_orifice), 플런저 틈 Orifice 선형 (S_leak = area_leak_plunger → area_plunger,
   λ = (o x − L_plunger)/(D/4), D = √(4 area_plunger/π)), Check Valve A → B (λ = (p_A − p_B − p_crack)/(p_max − p_crack),
   면적 check_valve_area_leak → max). x = x_R − x_C (시작 x0), 힘 없음. 포트 LConn [C A], RConn [R B].
   λ_s는 Simscape 조각 다항식 (f = 매끈 계수, w = f/2: λ²/(2w(1−w)), (λ − w/2)/(1 − w), 1 − (1−λ)²/(2w(1−w))).
   Nuri의 lib_fluid_valves smoothed_opening_fraction은 이 식과 다르다 (코디네이터를 거쳐 밸브 스레드에 알림). 쿠션은 이 폴더 안에
   Simscape 식을 따로 둔다. 그다음 Air Muscle Actuator (G).
   IL-PB 작동기 (PC 조사, 2026-12-23): casing Spacer (길이 stroke), rod Spacer (rod_length), 방 (단동 1, 복동 2),
   Hard Stop (PB) 2개 (수축: 간격 x, 신장: 간격 stroke − x). L = x_F − x_B = x + rod_length, 0 ≤ x ≤ stroke.
   부피 = 사체적 + 면적 × 방 길이. 복동 기본 (피스톤이 F 쪽): casing B ~ B + stroke, rod 피스톤 ~ F, 방 Af는 B와 피스톤 사이
   (길이 x), 방 Bf는 피스톤과 casing F 끝 사이 (stroke − x). 피스톤이 B 쪽이면 뒤집힌다 (casing F − stroke ~ F, rod B ~ 피스톤).
   단동 (피스톤 F 쪽): Extension 방 = Af 자리, Retraction 방 = Bf 자리. 단동 "피스톤 B 쪽"은 확인 못 함.
   포트 단동 LConn [B Af], RConn [F], 복동 LConn [B Af Bf], RConn [F]. Hard Stop은 smooth, full_undamped, full_damped만.
   Air Muscle (G) (PC 조사): D = √(l*² − L²)/(nπ), V = π D² L/4 (두께 빼지 않음), F = (π D_M² P/4)(3 (L/l*)² − 1)
   + π P (t (2D − D_M²/D) − t²), D_M = l/(nπ) (l*가 아니라 l), 양수가 수축. L < l/√3에서 힘 0 (불연속).
   행정 끝 수축 L = l/√3, 신장 L = l cos 20°, 멈춤 1e6 N/m, 1e4 N·s/m. 최소 부피는 신장 끝 부피의 10%로 보임.
   포트 LConn [A C H], RConn [R]. 기본 l 0.65 m, n 4.7, t 0.75 mm, 길이 0.575 m (매개변수).
3. 503 나머지 펌프 (원심, 제트, 사판 등), 505 유체 인터페이스·물성, 506 터보 기계, 507~ 열교환기.
4. 미룸: 501k Pipe (TL) 다른 열전달·유연 벽·압축성 없음, Tank 표 부피·빈 탱크 Simscape 확인, Partially Filled Pipe,
   Hydraulics (SH) 블록 (PC의 .ssc 확인 필요), 500j 접합부, Receiver Accumulator (2P).

문서 식은 WebFetch로 읽는다 (www.mathworks.com/help/hydro/ref/<블록 이름 소문자 붙여 씀>.html, 예: tankil.html).

작업 방법:

- 한 묶음 = 구현 + 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/`) + 독립 기준해 벤치마크 (`benchmarks/lib_fluid_systems/`, 기준해는 문서 식을 따로 다시 써서 이분법 또는 NuriODE DOPRI5 rtol 1e-12)
  + MATLAB 기록 스크립트 (`benchmarks/matlab/simscape_lib_fluid_systems_*.m`, 큐 `benchmarks/matlab/queue/lib_fluid_systems.txt`) + `docs/tasks|reports/5NN-*.md`.
- 시험: `julia --project=. test/run_changed.jl`. 작업 폴더 밖 공통 파일은 고치지 않는다 (전체 시험 2시간).
- Simscape 기록: 사용자 PC 원격 세션 (worktree `nuri_fs`, 사용자 main 브랜치는 건드리지 않음)에서 스크립트를 돌려 CSV를 PC 브랜치로 푸시한다.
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
