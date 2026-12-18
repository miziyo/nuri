# 작업 폴더 lib_fluid_systems

범위: Fluids와 Fluids (Hydraulics)의 밸브 밖 부품. 작업 번호 500–599. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 172 |
| 끝난 블록 | 16 |
| Simscape 비교 대기 | 501c, 501d (Pipe (IL), P1 직사각형 층류 차이 조사, P2 다시 실행). 500, 500b, 500c, 501, 501b (Pipe Bend TL, G, MA)는 2026-12-18 통과 |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 500 IL 이음 4개 (Local Resistance, Elbow, Area Change, Pipe Bend). 문서 식으로 구현.
- 500b TL 이음 3개 (Local Resistance, Elbow, Area Change). Pipe Bend (TL)은 열 저장이 있어 관 작업 501로 옮긴다.
- 500c G·MA 이음 3개 (Elbow (G), Elbow (MA), Local Resistance (MA)). Pipe Bend (G), (MA)는 내부 체적과 열 저장이 있어 관 작업 501로 옮긴다.
- 500j 접합부 (T/Y/Cross, IL·TL·MA)와 Hydraulics 이음 6개: `.ssc`를 받은 뒤.
- 501 굽은 관 (Pipe Bend TL, G). 끝남.
- 501b Pipe Bend (MA). 끝남 (미량 기체·물방울 없음).
- 501c Pipe (IL) 강체 벽, 501d 유연 벽과 EL, G 입력. 끝남.
- 501e~ 관 (Pipe (IL/TL), Partially Filled Pipe, 3-Zone Pipe, Hydraulics 관, 저압 블록). 원문이 암호화라 문서 식 + Simscape 비교.
- 502 작동기 (단동·복동·회전, 쿠션, 마찰), 모든 분야.
- 503 펌프·모터 (고정·가변 용량, 원심, 제트, 사판). 503: 고정 용량 펌프·모터 (IL) 끝남 (Simscape M1 1e-12, M2 9e-9).
- 501h: Pipe (IL) Simscape 대조 끝 (P1 7.5e-10, P2 1.6e-9). 표 마찰은 국부 저항 없음, 유연 벽은 변형 단면으로 마찰.
- 501i: Fluids Pipe (TL) 1차 (분할 = Foundation 관 연결, Simscape 1e-8). 남은 선택지는 501j.
- 504 탱크·축압기.
- 505 유체 인터페이스 5개, 물성 블록 (Predefined Properties).
- 506 터보 기계 (압축기, 터빈, 팬, 이젝터) G, MA, 2P.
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
