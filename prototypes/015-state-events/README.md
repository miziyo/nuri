# 015 시제품 (명세 전 확인용)

작업 015(이벤트 처리, ARGESIM C21 튀는 공)의 명세를 쓰기 전에 검수 에이전트가 만든 시제품이다.
패키지 코드가 아니다. 테스트와 벤치마크(`benchmarks/run.jl`)는 이 폴더를 읽지 않는다.
명세가 정해지면 기준해 생성기는 코드 규칙에 맞게 다시 써서 `benchmarks/`로 옮긴다.

## 파일

| 파일 | 내용 |
|---|---|
| `reference.jl` | 고정밀 기준해. 모든 구간을 닫힌 해로 풀고 구간 전환 시각만 BigFloat 근 찾기로 구한다 |
| `checks13.jl` | 기준해 검사 1(해석해 재현)과 검사 3(256비트와 512비트 비교) |
| `checks24.jl` | 기준해 검사 2(닫힌 해를 미분방정식에 대입)와 검사 4(구간별 에너지 수지) |
| `hybrid_proto.jl` | 풀이기와 무관한 이벤트 구동 드라이버 (DOPRI5 밀집 출력, BDF·NDF 기록 보간), 재시작 직후 δ 규칙 |
| `dump_reference.jl`, `bounces_*.csv` | 순간 충돌 모델의 튐 시각 (멈춤 규칙: 튐 직후 속도 < 1e-10 m/s) |
| `dump_continuous.jl`, `continuous_reference.csv` | 연속 접촉 모델의 사건 시각, 최대 높이, 최대 눌림 |
| `nuri_events_proto.jl` | NuriODE DOPRI5 위의 이벤트 처리 시제품 (순간 충돌) |
| `nuri_contact_proto.jl` | NuriODE DOPRI5 위의 이벤트 처리 시제품 (연속 접촉, 감시 함수 여러 개) |
| `matlab/check_drag_bounces.m`, `matlab/continuous_contact_check.m` | 기준해 검사 5 (`ode45` 1e-13 교차 확인), 접촉 중 공기 저항 가설 확인 |
| `matlab/event_contact_proto.m`, `matlab/continuous_proto.m` | MATLAB `ode45`, `ode15s` + `Events` (재시작 반복문) |
| `matlab/simulink_bounce_proto.m` | Simulink 순간 충돌 모델 (Heitmann 외 2021 그림 2, 제한 2차 적분기) |
| `matlab/c21_contact_model.m`, `matlab/simulink_contact_proto.m` | Simulink 연속 접촉 모델 (같은 논문 그림 4~6) |
| `matlab/simulink_fidelity.m` | 다시 만든 Simulink 모델을 논문 설정으로 실행해 표 2와 기준해에 비교 |
| `matlab/ode15s_stop_check.m` | `ode15s` 순간 충돌 실행이 일찍 끝나는 원인 확인 |

## 실행

```powershell
julia --startup-file=no prototypes\015-state-events\checks13.jl
julia --startup-file=no --project=. prototypes\015-state-events\nuri_events_proto.jl
```

MATLAB 함수는 `matlab` 폴더를 현재 폴더로 두고 이 폴더의 경로를 인자로 준다.
