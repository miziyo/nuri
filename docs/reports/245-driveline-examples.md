# 245 보고서: Simscape Driveline의 공식 예제

명세 파일은 없다. 223, 228, 235~238, 243에 이은 일이다. 예제마다의 상태와 이어서 하는 법은 `docs/simscape-examples.md`에 있다.

## 결과

정답이 있는 모델 76개 가운데 47개가 1e-4 안에서 맞는다. 2개는 풀리지만 다르고, 27개는 풀지 못한다. 병합 직전의 소스로 모두 다시 푼 값이다.
예제마다의 차이와 까닭은 `docs/simscape-examples.md`의 "Driveline 예제" 절에 있다.

느린 예제: `VehicleWithDualClutchTransmission`은 약 18분, `RegenerativeFrictionBrakingControl`은 6분에 3 ms쯤만 나아가서 풀지 못한다.
`TorsenDifferential`은 허용 오차 1e-10이 필요하다.

추가 제품이 없는 128개도 다시 풀었다. 맞던 117개는 모두 그대로 맞는다. 이미 다르던 `PEMFuelCellSystem`의 차이는 1.3e-4에서 2.2e-4로
커졌다 (정답의 허용 오차는 1e-6). 사건 뒤의 모드를 고친 뒤의 값이고, 커진 까닭은 확인하지 않았다.

## 원인을 찾아 고친 것

### 풀이

- **사건 뒤의 모드** (`packages/NuriSystem/src/simulate_events.jl`): 앞 블록의 사건으로 뒤 블록의 입력이 뛰면, 입력이 달라진 블록의 모드를
  다시 정한다. 전에는 압력이 0으로 뛰었는데 클러치가 잠긴 채로 남거나, 반올림 블록이 정수로 뛴 입력에서 한 단 낮은 값에 머물렀다.
  뛴 입력이 문턱과 꼭 같을 때의 모드는 새 함수 `jump_mode!`가 정한다.
- **정상 상태에서 시작** (`packages/NuriSystem/src/steady_start.jl`): 다른 상태에 영향을 주지 않는 상태 (계속 도는 축의 각도)는 초기값에 둔다.
  전에는 각도까지 멈추는 상태를 찾다가 실패했다. 차분한 야코비안에서 반올림과, 상태의 구속에서 벗어나는 성분을 뺀다.
- **구속의 시작 검사** (`packages/NuriNetwork/src/dependent_states.jl`): 상대 한계를 1e-9에서 1e-7로 넓혔다. 다른 툴에서 옮긴 시작값과
  정상 상태 찾기의 걸음이 1e-8쯤 벗어나기 때문이다. 두 예제는 이것으로도 풀리지 않았다.
- **힘이 없는 고착 클러치** (`mode_settling.jl`): 멈춘 회로에서 누르는 힘이 0인 클러치가 여러 개 고착하면 식이 특이하다. 이런 클러치를 놓고 다시 푼다.
- **반올림으로 되풀이되는 모드**: 멈춤 장치는 상대 속도가 1e-20 m/s보다 작으면 방향을 바꾸지 않는다. 기어의 토크는 정격의 1e-20배보다 작으면 0으로 본다.

### 부품

- Generic Engine: 공회전 제어, 한계 회전 제어, 스로틀 지연, 연료 소비 모델 네 가지, 크랭크축 관성.
- 프로펠러: 전진비의 다항식과 전진각의 표, 기준 병진 포트. Tire (Magic Formula): 계수를 신호로 받기, 구름 저항의 지수.
- Longitudinal Vehicle: 잰 저항 계수, 경사 입력의 세 가지 뜻, 가속도 출력. Torque Converter: 표 밖의 직선 연장.
- Belt Pulley: 원심력, 벨트를 미는 힘. Variable Ratio Transmission: 효율과 점성 손실.
- Fundamental Friction Clutch와 Battery (System-Level): 열 포트.
- 웜 기어: 기하로 정한 역구동 효율이 음수이면 (스스로 잠기는 나사) 0을 쓴다. 이송 나사와, 효율을 직접 준 기어는 음수를 그대로 쓴다.
  웜 기어의 원본은 암호화되어 있다. 이 규칙은 전동 창문 예제의 정답 값에서 찾았다.

### 예제를 옮기는 도구

- 버스 신호, 직접 찾는 표 (Direct Lookup), 모델 작업 공간의 변수, 표로 준 현가장치를 옮긴다.
- `run_parallel.py` (여러 개를 나눠 풀기), `first_difference.jl` (처음 갈라지는 시각), `slx_extra.py` (`.slx`에서 버스와 Stateflow 뽑기),
  `extract/` (MATLAB으로 자료 만들기)를 더했다. `extract/extract_examples.py`는 가짜 MATLAB으로 흐름만 확인했다.

## 남은 것

- 마찰이 있는 정상 상태에서 시작하는 예제 2개, 매우 느린 예제 1개. 아는 것은 `docs/simscape-examples.md`의 "지금 상태"에 있다.
- 변환하지 못한 예제 24개. Stateflow, 켜고 끄는 하위 시스템, 예제가 만든 `.ssc` 기어, Simscape Fluids의 블록이 필요하다.

## 테스트 결과

main (PR 493 포함)을 합친 코드로 돌렸다. 모두 통과했다: NuriODE, NuriSystem, NuriNetwork (공통, Driveline, Electrical, 밸브, 유체 시스템),
NuriDiagram, NuriMultibody, 정리 규칙, Driveline과 기어의 벤치마크. 3D와 CAD의 시험, 다른 제품의 벤치마크는 돌리지 않았다.
