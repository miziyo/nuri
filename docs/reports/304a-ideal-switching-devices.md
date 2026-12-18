# 304a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/switching_devices.jl`: `SwitchingDevice` (전환 요구 함수 하나, 방향 +1), `DeviceWithDiode`, `HalfBridge`, 블록별 생성 함수 5개.
- `packages/NuriNetwork/src/lib_electrical/case_registry_304a.jl`: 케이스 파일 type 6개 등록.
- `benchmarks/lib_electrical/switching_devices_fixtures.jl`, `bench_switching_devices.jl`: 시험 모델 D1~D4.
- `packages/NuriNetwork/test/lib_electrical/switching_devices.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 오차 (rtol 1e-10): DOPRI5, BDF 모두 1.5e-16 이하. 모드 바뀜 수가 기대값과 같다.

## 명세와 다른 점

- 사이리스터와 GTO는 게이트 신호가 있는 동안 유지 전류 대신 i > 0으로 켜짐을 유지한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| D1에서 "modes did not settle" | V_f 근처에서 켜지면 전류가 I_hold보다 작아 바로 꺼지고 다시 켜진다 | 게이트가 있으면 유지 전류를 요구하지 않는다 | 해결 |
| 전류 0 사건 뒤에도 켜짐이 남았다 | 방향 0 감시 함수에서 사건 점의 값이 아직 +4e-13이었다 | 감시 함수를 "전환 요구" 하나 (방향 +1, `next_mode` = 1 − mode)로 바꿨다 | 해결 |

## 질문

없음
