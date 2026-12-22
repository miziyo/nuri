# 213 SI Combustion Cylinder, Spark Ignition Engine

공개 `.ssc`를 PC가 제 말로 요약한 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

## SI Combustion Cylinder `SICombustionCylinder`

사건마다 값을 기억해야 해서 NuriSystem 블록 (가변 내부 상태 `SICylinderMode`)으로 만든다. 상태는 없다.

- 입력: fire, AFR (또는 분사 시간 [ms]), InVT [°], ExVT [°], Pim [Pa], 크랭크 위치 [°], ω [rad/s].
- 출력: CylPwr [W], Weo [W], V [m³], P [Pa], T [K], AFR, 공기 흐름 [kg/s], 연료 흐름 [kg/s].
- 모드 1~9 (느림), 10~18 (정상). 흡기 (1, 10), 압축·팽창 (2, 11), 배기 (3, 12), 양의 겹침 (4~6, 13~15),
  음의 겹침 (7~9, 16~18). 전환은 위상 (0~360°: 1, 360~720°: 2), 크랭크각과 밸브 각, ω와 5·10 rpm 문턱으로 정한다.
- 사건 (감시 함수 11개): 360° 통과, 720° → 0° 통과, IVO, IVC, EVO, EVC, 150°, 630°, ω < 5 rpm, fire 상승·하강.
  크랭크 위치는 720°에서 사건 없이 0°로 뛴다. 그래서 문턱 X의 감시 함수를 g = sin(π (θ − X) / 360)으로 둔다
  (뜀에서도 연속, 위로 지나는 영점은 θ = X 하나).
- 사건 값: IVO (시각, Pim, 배압), IVC (P_ivc = Pim, T_ivc = T_amb, 공기·연료 질량), EVO (시각, 온도),
  EVC (시각, P, T, V), 150° (내부 EGR), 점화 (θ_spa, V₂₃, ΔT, T₃, p₃), 630° (연소 끝).
- 점화 조건: ω < 한계, 5 kPa < P_c < 10 MPa, P_c / P_ivc > 2, T_c > 223.15 K, AFR > 10, 270° < θ < 450°.
- 다른 블록 사건으로 fire가 뛰면 `after_events!`에서 점화를 처리한다.
- 처음 모드: 시작 크랭크각 조건 목록에 없는 각 (예: 겹침 안의 0°)은 느린 흡기 (1)다 (MATLAB 탐침과 같다).
- 원본 특성 그대로: 공기 흐름에 ω [rad/s]를 그대로 쓴다 (물리 값의 2π배). 흡기 기체 상수 287.058,
  실린더 288.1965.

## Spark Ignition Engine `SparkIgnitionEngine`

크랭크축, SI 실린더 n개 (1~4), 점화기, 흡기, 배기 열 모델의 조립. 실린더가 NuriSystem 블록이라
`add_spark_ignition_engine!` (회로망 부품)과 `connect_spark_ignition_engine!` (블록과 신호 연결) 두 단계다.
바깥 입력 Thr, IgSw, SA, AfrCmd, InVT, ExVT는 이득 1 블록 `name_<입력>`의 입력 1에 잇는다.

## 미룸

- 분사 시간 입력 경로의 Simscape 비교, 2~4기통 Simscape 비교, 선택 출력 (AvrTrq, AvrSpd).
- 배압 입력 (원본 조립 블록도 실린더에 잇지 않는다).

## 시험

- 단위 `test/lib_driveline/si_engine.jl` (부피, 모드 차트, EGR, 점화 값, 조립).
- 벤치 E1 (`bench_si_engine`): 2000 rpm, 스로틀 0.3. Simscape 정상 사이클 표와 손 기준해.
