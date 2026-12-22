# 작업 폴더 lib_fluid_systems

범위: Fluids와 Fluids (Hydraulics)의 밸브 밖 부품. 작업 번호 500–599. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 172 |
| Simscape 비교 기록이 있는 블록 | 172 (기존 17개와 로컬 155개). 초기값·정격점·일부 조건만 비교한 블록도 포함한다. |
| 남은 검증 | 507a 원본 4건은 미달로 유지했다. 510a·513a 과도응답과 512a 다구역 공존은 추가 검증이 필요하다. 각 보고서에서 비교한 범위만 인정한다. |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 500 IL 이음 4개 (Local Resistance, Elbow, Area Change, Pipe Bend). 문서 식으로 구현.
- 500b TL 이음 3개 (Local Resistance, Elbow, Area Change). Pipe Bend (TL)은 열 저장이 있어 관 작업 501로 옮긴다.
- 500c G·MA 이음 3개 (Elbow (G), Elbow (MA), Local Resistance (MA)). Pipe Bend (G), (MA)는 내부 체적과 열 저장이 있어 관 작업 501로 옮긴다.
- 접합부 9개 (T/Y/Cross, IL·TL·MA)는 별도 검증한다.
- 501 굽은 관 (Pipe Bend TL, G). 끝남.
- 501b Pipe Bend (MA). 끝남 (미량 기체·물방울 없음).
- 501c Pipe (IL) 강체 벽, 501d 유연 벽과 EL, G 입력. 끝남.
- 501e~ 관 (Pipe (IL/TL), Partially Filled Pipe, 3-Zone Pipe, Hydraulics 관, 저압 블록). 원문이 암호화라 문서 식 + Simscape 비교.
- 502 작동기 (단동·복동·회전, 쿠션, 마찰), 모든 분야.
- 502a 회전 통로와 실린더 힘 (IL) 검증 완료. 회전 단동 액추에이터에 쓰는 보조 부품이다.
- 502b 실린더 마찰 (IL, IL-PB, TL) 단일 유체 검증 완료. 두 유체를 분리한 회로는 남아 있다.
- 502c 실린더 쿠션 (IL, IL-PB, TL) 검증 완료. TL은 압력차 10 Pa까지 대조했다.
- 502d 단동·복동 회전 작동기 (IL) 검증 완료. 내장 각도 계산, 압축성, 양방향과 상한 접촉을 확인했다.
- 502e 단동·복동 직선 작동기 (IL) 검증 완료. 내장 변위 계산, 압축성, 양방향, 접촉, 마찰, 누설과 쿠션을 확인했다.
- 502f 단동·복동 위치 기반 직선 작동기 (IL-PB) 검증 완료. 로드 길이, 양 끝단, 수축형과 쿠션을 확인했다.
- 502g 회전 단동 실린더 (IL) 검증 완료. 각속도 부호, 무회전, 상한 접촉과 회전 통로의 압력차를 확인했다.
- 502h 등온 액체·기체 복동 작동기 (G-IL) 검증 완료. 독립 주변 압력과 R2026a에서 관측한 기준 압력 동작을 구분했다.
- 502i 단동·복동 열액체 작동기 (TL) 검증 완료. 압축성, 공칭 밀도, 열, 접촉, 마찰과 양쪽 쿠션을 확인했다.
- 502j 열액체·기체 복동 작동기 (TL-G) 검증 완료. 주변 압력과 두 열 포트를 분리했다.
- 502k 기체·습공기 단동·복동 작동기 (G, MA) 검증 완료. 반대 방향·접촉·열 및 수증기 유량과 물성 연결을 확인했다.
- 502l 공압 인공근육 (G) 검증 완료. 편조 신장·두께·장력, 압력차와 양 끝 접촉을 확인했다.
- 503 펌프·모터 (고정·가변 용량, 원심, 제트, 사판). 503: 고정 용량 펌프·모터 (IL) 끝남 (Simscape M1 1e-12, M2 9e-9).
- 503b 가변 용량 펌프·모터 (IL) 해석 손실 모델 검증 완료. 표와 외부 손실 신호는 남아 있다.
- 503c 고정·가변 용량 펌프와 모터 (TL) 해석 손실을 검증했다. 고온 입구 모터의 다중해는 별도 조사 중이다.
- 503d 등온 액체와 열액체 원심 펌프의 해석 곡선과 직렬 저항 회로를 검증했다.
- 503e 제트 펌프 (IL, TL)의 흡입, 역류, 노즐 압력 제한과 정지 열전도를 검증했다.
- 503f 2상 유체 원심 펌프의 과냉수 조건, 저속과 유량 반전을 검증했다.
- 503g 고정·가변 용량 2상 유체 펌프를 과냉수 회로에서 검증했다. 역류 전후의 시간 간격, 순서와 초기값을 바꿔 대조했다.
- 503h 기체·습공기 팬의 정압 곡선을 정지, 역회전, 유량 반전과 직렬 저항에서 검증했다.
- 503i 사판 2종과 구형 각도 센서를 검증했다. 피스톤 오프셋이 있는 구형의 반력·동력 차이를 분리했다.
- 503j 등온 액체와 구형 유압 밸브판에서 회전 위상, 한 바퀴 통과, 전이 홈과 누설을 검증했다.
- 503k 구형 유압 고정·가변 펌프와 모터 4종. 해석 손실, 제어표, 역회전과 누설을 134회로에서 확인했다.
- 503l 압력 보상 펌프. 역방향 동력의 호환 모드와 기본 모델을 분리하고 24회로에서 조절 압력 전후를 비교했다.
- 503m 유압 제트 펌프. 흡입 역류와 배관 저항을 33회로에서 비교하고 목 절대압을 검사했다.
- 503n 구형 유압 원심 펌프. 46회로에서 다항식과 역회전을 검증했다. 영차압 한 시점의 토크 차이를 기록했다.
- 503o 등온 액체 압력 보상 펌프. X−Y 조절 차압의 완화와 필터 지연, 역회전을 46회로에서 비교했다.
- 500j 구형 유압의 국부 저항, 엘보, 급격·점진 단면 변화와 비압축성 굽은 관을 검증했다.
- 500k 구형 유압 티의 여섯 방향과 세 포트 보존을 검증했다.
- 500l 등온 액체·열액체·습공기 T·Y·십자 이음의 고정 배치와 혼합. 150회로를 비교했다.
- 501e 저압 저항관 2종의 고정·가변 높이, 역류, 원형·비원형 단면과 천이를 검증했다.
- 501f 일반·저압 관 5종의 압축성, 탄성 벽, 가변 고도와 분할 관성을 80회로에서 대조했다.
- 501g 저압 부분 충전 수직관의 양쪽 유량, 액면, 배출 정지와 재충전을 대조했다.
- 501h 등온·열액체 부분 충전 관의 수위, 재충전, 열팽창 압력과 에너지 유량을 검증했다.
- 502m 구형 회전관과 환형 피스톤 원심력의 각속도, 압력비와 방향을 확인했다.
- 502n 구형 유압 실린더의 마찰과 쿠션을 검증했다.
- 502o 단순 실린더 2종의 역방향 설치와 비탄성 끝단을 검증했다.
- 502p 압축성 유압 실린더의 끝단 사건과 혼입 공기를 검증했다.
- 502q 회전 작동기 2종의 누설과 첫 10 ms 축 토크를 검증했다.
- 502r 유압·기체 복동 작동기. 압력 기준, 두 설치 방향과 변위 표시, 압축성, 접촉을 R2026a 17회로에서 비교했다.
- 501h: Pipe (IL) Simscape 대조 끝 (P1 7.5e-10, P2 1.6e-9). 표 마찰은 국부 저항 없음, 유연 벽은 변형 단면으로 마찰.
- 501i: Fluids Pipe (TL) 1차 (분할 = Foundation 관 연결, Simscape 1e-8). 남은 선택지는 501j.
- 504 탱크·축압기.
- 504a 기체식·스프링식 축압기 (IL) 검증 완료. 압축성, 공기 혼입, 충전과 방전, 두 끝 접촉과 저항 회로를 대조했다.
- 504b 열액체 기체식 축압기 (TL) 검증 완료. 열원 부호, 상단 접촉·감쇠, 무유량 가열과 소량 잔액까지 대조했다. 완전 배출은 제외한다.
- 504c 등온 액체·열액체 탱크 검증 완료. 1·2·6포트, 수위 표, 수면 압력 입력, 열유량과 잔량 0.5 mm를 대조했다.
- 504d 완전 기체 가압 탱크 (G-IL, G-TL) 검증 완료. 밀폐·가스 교환, 가열, 수위 표, 양쪽 액체 입구, 잔량 1.5 mm를 대조했다.
- 504e 구형 유압 축압기 2종. 충전·방전과 접촉 감쇠를 R2026a 40회로에서 대조하고 스프링 상한 접촉을 독립 해로 검산했다.
- 504f 고정 수두 및 일반 저압 탱크. 수두 하한과 체적 표, 접속관 압력 손실을 62회로에서 검증했다.
- 505 유체 인터페이스 5개, 물성 블록 (Predefined Properties).
- 505a 인터페이스 (TL-IL, 2P-TL, 2P-G, G-MA, 2P-MA) 검증 완료. 양방향, 유량 반전, 온도·습도 입력 및 다섯 습도 지정을 대조했다.
- 505b 구형 유압 저장조. 회수 배관 손실, 양쪽 유량의 합과 음수 잔량을 R2026a 24회로에서 비교했다.
- 505c 유압 유체 24종의 온도별 물성. 관의 압력 손실과 체적실 압력을 52회로에서 비교했다.
- 506 터보 기계 (압축기, 터빈, 팬, 이젝터) G, MA, 2P.
- 506a 기체·습공기·2상 유체 터빈의 해석식, 압력비 표, 가변 노즐과 축 토크를 159회로에서 비교했다.
- 506b 용적식 압축기 3종의 체적·등엔트로피 효율 표와 폴리트로픽 축 일을 144회로에서 비교했다.
- 506c 압축기 3종의 속도선·효율·서지 여유·축 일을 전진 운전 144회로에서 비교했다.
- 506d 기체·습공기 이젝터의 양쪽 질식과 디퓨저 압력 회복을 64회로에서 비교했다.
- 507a 유용도·비방열량의 열전달과 벽 열용량을 115회로에서 비교했다. 원본 58·59번은 기준 적분 오차로 네 건이 미달했다. 적분법을 바꾼 60·61번과 같은 ode15s의 상대 허용치를 줄인 62·63번은 통과했다.
- 507b 기체와 열액체의 열교환기 유로 네 개를 압축성·층류·천이·유동 반전 포함 128회로에서 비교했다.
- 508a 기체·열액체 열교환기 10종의 양단 상태, 영유량 한도 및 벽의 축열을 225회로에서 비교했다.
- 508b 두 열액체 사이의 판형 열교환기를 정지·역류·전도·판 열용량 포함 36회로에서 확인했다.
- 508c 정격 운전점으로 크기를 정하는 열교환기 3종. 역류·병류·교차류, 벽 열용량, 정지와 역류를 96회로에서 대조했다.
- 509a 물 물성 원천 3종. 등온·열액체의 공기 혼입 및 용해, 2상 과냉·포화·과열을 확인했다. 다른 유체는 제외한다.
- 509b 습공기 정격 열교환기 2종. 비응축 정격에서 크기를 구하고 운전 중 응축수와 벽 열량을 비교했다.
- 509c 열액체·습공기 일반 열교환기. 두 유로의 에너지와 응축수, 압력차가 없는 과도 응답을 대조했다.
- 509d 신호 입력 냉각탑. 조밀·희소 66회로에서 수조·보충수와 외기 유량·습도·팬 입력을 비교했다. 2개 조건은 저유량 전이를 추정하는 데 썼다.
- 2026-12-22에 510a~513a의 11개를 R2026a에서 비교했다. 510a 정격형과 513a는 설계 열량을 비교했으며 실제 운전 중 순간 출력과 다를 수 있다.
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
| 501·501b 굽은 관 (TL, G, MA) | 3 | 병합 | B1 2.10e-10, B2 4.11e-9, B3 1.88e-9 |
| 501c·501d·501h 관 (IL), 강체·유연 벽 | 1 | 병합 | P1 7.54e-10, P2 1.65e-9 (한계 7e-9) |
| 501i 관 (TL) 1차, Haaland·Gnielinski·강체 벽 | 1 | 병합 | T1 4.90e-9, T3 1.08e-8 (한계 5e-8) |
| 503 고정 용량 펌프·모터 (IL) | 2 | 병합 | M1 1.17e-12, M2 9.44e-9 (한계 4e-8) |
| [502a 회전 통로·실린더 힘 (IL)](../reports/502a-rotating-il.md) | 2 | 로컬 | 유량 3.42e-15, 힘 6.27e-16 |
| [502b 실린더 마찰 (IL, IL-PB, TL)](../reports/502b-cylinder-friction.md) | 3 | 로컬 | 단일 유체, 힘 3.03e-16 이하 |
| [502c 실린더 쿠션 (IL, IL-PB, TL)](../reports/502c-cylinder-cushion.md) | 3 | 로컬 | 유량·에너지 1.74e-9 이하 |
| [502d 단동·복동 회전 작동기 (IL)](../reports/502d-rotary-actuator.md) | 2 | 로컬 | 접촉 토크 9.39e-7 이하, 나머지 4.03e-9 이하 |
| [502e 단동·복동 직선 작동기 (IL)](../reports/502e-linear-actuator.md) | 2 | 로컬 | 접촉력 1.28e-8 이하, 나머지 4.74e-9 이하 |
| [502f 단동·복동 직선 작동기 (IL-PB)](../reports/502f-position-actuator.md) | 2 | 로컬 | 접촉력 3.56e-8 이하, 나머지 5.31e-9 이하 |
| [502g 회전 단동 실린더 (IL)](../reports/502g-rotating-single.md) | 1 | 로컬 | 유량·힘·변위 1.66e-9 이하 |
| [502h 등온 액체·기체 복동 작동기 (G-IL)](../reports/502h-gas-liquid-actuator.md) | 1 | 로컬 | 기체 유량 1.87e-8 이하, 접촉력 1.89e-8 이하 |
| [502i 단동·복동 열액체 작동기 (TL)](../reports/502i-thermal-actuator.md) | 2 | 로컬 | 접촉력 3.67e-8 이하, 나머지 3.66e-9 이하 |
| [502j 열액체·기체 복동 작동기 (TL-G)](../reports/502j-thermal-gas-actuator.md) | 1 | 로컬 | 8개 신호 최대 1.65e-8 |
| [502k 단동·복동 공압 작동기 (G, MA)](../reports/502k-pneumatic-actuator.md) | 4 | 로컬 | 최대 7.91e-8, 수증기 유량 1.66e-8 이하 |
| [502l 공압 인공근육 (G)](../reports/502l-air-muscle.md) | 1 | 로컬 | 최대 5.44e-8 |
| [503b 가변 용량 펌프·모터 (IL)](../reports/503b-il-variable-displacement.md) | 2 | 로컬 | 펌프 3.28e-16 이하, 모터 3.33e-16 이하 |
| [504a 등온 액체 축압기 2종](../reports/504a-accumulator-il.md) | 2 | 로컬 | 최대 3.81e-9 미만 |
| [504b 열액체 축압기](../reports/504b-accumulator-tl.md) | 1 | 로컬 | 최대 1.30e-8 미만 |
| [504c 등온 액체·열액체 탱크](../reports/504c-tanks.md) | 2 | 로컬 | 최대 8.42e-10 미만 |
| [504d 기체 가압 탱크](../reports/504d-pressurized-tanks.md) | 2 | 로컬 | 최대 4.02e-9 미만 |
| [504e 구형 유압 축압기](../reports/504e-accumulator-h.md) | 2 | 로컬 | 최대 5.32×10⁻⁹ 미만 |
| [504f 저압 탱크](../reports/504f-tanks-lp.md) | 2 | 로컬 | 최대 3.69×10⁻¹⁰ 미만 |
| [503c 열액체 펌프·모터](../reports/503c-tl-machines.md) | 4 | 로컬 | 최대 3.05e-11 미만 |
| [503d 원심 펌프](../reports/503d-centrifugal.md) | 2 | 로컬 | 최대 5.88e-10 미만 |
| [503e 제트 펌프](../reports/503e-jet-pumps.md) | 2 | 로컬 | 최대 1.77e-11 미만 |
| [503f 2상 유체 원심 펌프](../reports/503f-centrifugal-2p.md) | 1 | 로컬 | 최대 5.88e-10 미만 |
| [503g 2상 유체 용적 펌프](../reports/503g-displacement-pumps-2p.md) | 2 | 로컬 | 최대 5.55e-13 미만 |
| [503h 기체·습공기 팬](../reports/503h-fans.md) | 2 | 로컬 | 최대 2.34e-12 미만 |
| [503i 사판과 각도 센서](../reports/503i-swash-plate.md) | 3 | 로컬 | 최대 4.02e-10 미만 |
| [503j 밸브판 오리피스](../reports/503j-valve-plate.md) | 2 | 로컬 | 최대 8.69e-11 미만 |
| [503k 구형 유압 용적 펌프·모터](../reports/503k-displacement-h.md) | 4 | 로컬 | 최대 1.11×10⁻¹³ 미만 |
| [503l 구형 유압 압력 보상 펌프](../reports/503l-pressure-compensated-h.md) | 1 | 로컬 | 호환 최대 1.12×10⁻⁹ 미만 |
| [503m 구형 유압 제트 펌프](../reports/503m-jet-pump-h.md) | 1 | 로컬 | 호환 최대 7.79×10⁻¹² 미만 |
| [503n 구형 유압 원심 펌프](../reports/503n-centrifugal-h.md) | 1 | 로컬 | 42번 0.34 s 토크 1.8874 N·m 차이, 다른 채널 7.40×10⁻¹¹ 미만 |
| [503o 등온 액체 압력 보상 펌프](../reports/503o-pressure-compensated-il.md) | 1 | 로컬 | 최대 7.60×10⁻⁹ 미만 |
| [500j 구형 유압 이음](../reports/500j-hydraulic-fittings.md) | 5 | 로컬 | 최대 4.34e-10 미만 |
| [500k 유압 티](../reports/500k-hydraulic-tee.md) | 1 | 로컬 | 최대 1.97e-9 미만 |
| [500l T·Y·십자 이음 3유체](../reports/500l-junctions.md) | 9 | 로컬 | 1.10e-10 |
| [506a 터빈 3유체](../reports/506a-turbines.md) | 3 | 로컬 | 4.31e-11 |
| [506b 용적식 압축기 3유체](../reports/506b-pd-compressors.md) | 3 | 로컬 | 3.32e-12 |
| [506c 압축기 3유체](../reports/506c-compressors.md) | 3 | 로컬 | 6.20e-10 |
| [506d 기체·습공기 이젝터](../reports/506d-ejectors.md) | 2 | 로컬 | 3.61e-7 |
| [507a 유용도와 비방열량](../reports/507a-heat-transfer.md) | 2 | 로컬 | 원본 4건 미달, 62·63번 4.84×10⁻⁹ 미만 |
| [507b 기체·열액체 열교환기 유로](../reports/507b-heat-interfaces.md) | 4 | 로컬 | 7.60e-8 |
| [508a 기체·열액체 열교환기](../reports/508a-heat-exchangers.md) | 10 | 로컬 | 1.37e-8 |
| [508b 판형 열교환기](../reports/508b-plate-exchangers.md) | 1 | 로컬 | 3.91e-7 |
| [508c 정격 성능 열교환기](../reports/508c-system-exchangers.md) | 3 | 로컬 | 96회로, 3,390/3,390 |
| [509a 물 물성 선택](../reports/509a-water-presets.md) | 3 | 로컬 | 108회로, IF97·R2026a 대조. 2상 Pr 최대 0.610% |
| [509b 습공기 정격 열교환기](../reports/509b-humid-exchangers.md) | 2 | 로컬 | 80회로, 공개 물성표 최대 9.26×10⁻⁸ |
| [509c 열액체·습공기 열교환기](../reports/509c-wet-exchanger.md) | 1 | 로컬 | 40회로, 상대 기준 최대 1.30×10⁻⁷ |
| [509d 냉각탑](../reports/509d-cooling-tower.md) | 1 | 로컬 | 포트와 수위 8.82×10⁻⁷ 이하, 열전달률·증발률 0.0662% 이하 |
| [510a 2상 유체 열교환기](../reports/510a-phase-exchange.md) | 8 | 로컬 | 정격 4종 열부하. 기체·열액체·습공기(세분) 5조건과 판형 액체·증기 4조건은 101시점 비교. [판형 혼합물](../reports/510a-phase-plate.md) 미달 |
| [511a 2상 수액기](../reports/511a-receiver-2p.md) | 1 | 로컬 | 액체·증기 공존 12회로, 최대 3.071×10⁻¹⁰ 미만 |
| [512a 3구역 관](../reports/512a-three-zone-pipe.md) | 1 | 로컬 | 단일구역 12회로 및 세분화한 공존 7회로 통과. 10 ms 원본 5회로는 미달 |
| [513a 냉동 사이클](../reports/513a-refrigeration-cycle.md) | 1 | 로컬 | 5조건의 정격 열량·소비동력·성능계수 및 1,515개 측정 상태의 압축기 신호 |
| [501e 저압 저항관](../reports/501e-resistive-pipe-lp.md) | 2 | 로컬 | 최대 3.18e-10 미만 |
| [501f 유압 관과 분할 관](../reports/501f-pipelines-h.md) | 5 | 로컬 | 최대 1.96×10⁻⁹ 미만 |
| [501g 저압 부분 충전 수직관](../reports/501g-partial-lp.md) | 1 | 로컬 | 36회로, 최대 6.81e-10 미만 |
| [501h 등온·열액체 부분 충전 관](../reports/501h-partial-pipes.md) | 2 | 로컬 | 88회로, 최대 3.99e-8 미만 |
| [502m 구형 회전 부품](../reports/502m-rotating-h.md) | 2 | 로컬 | 최대 8.23e-11 미만 |
| [502n 유압 실린더 마찰과 쿠션](../reports/502n-cylinder-aux-h.md) | 2 | 로컬 | 최대 1.40×10⁻¹⁰ 미만 |
| [502o 단순 유압 실린더 2종](../reports/502o-simple-cylinders-h.md) | 2 | 로컬 | 최대 5.07×10⁻¹⁰ 미만 |
| [502p 압축성 유압 실린더 2종](../reports/502p-hydraulic-cylinders-h.md) | 2 | 로컬 | 최대 2.31×10⁻⁹ 미만 |
| [502q 유압 회전 작동기 2종](../reports/502q-hydraulic-rotary-h.md) | 2 | 로컬 | 최대 3.79×10⁻⁹ 미만, 정착 토크 절대 5.25×10⁻⁹ N·m 미만 |
| [502r 유압·기체 복동 작동기](../reports/502r-hydraulic-gas-actuator.md) | 1 | 로컬 | 최대 4.32×10⁻⁸ 미만 |
| [505a 유체 인터페이스 5종](../reports/505a-network-interfaces.md) | 5 | 로컬 | 최대 8.60e-12 |
| [505b 구형 유압 저장조](../reports/505b-reservoir-h.md) | 1 | 로컬 | 최대 5.56×10⁻⁹ 미만 |
| [505c 구형 유압 유체 24종](../reports/505c-hydraulic-fluid-h.md) | 1 | 로컬 | 최대 7.98×10⁻¹⁰ 미만 |

2026-12-19에 MATLAB R2026a에서 501~503의 대기 식 5개를 다시 실행했다. 생성한 CSV 10개는 줄바꿈을 통일하면 저장소 기록과 일치했다.
500~500c는 기존 CSV를 사용했다. 표의 값은 각 모델에서 비교한 풀이기 중 최대 상대오차다. 501i는 BDF만 Simscape와 비교했다.
