# 060b 문제 기록 — Multibody Interface 2개

| 번호 | 단계 | 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|---|---|
| 1 | 준비 | 관성을 인터페이스에 바로 이은 Simscape 해가 정확한 강체 연결 (관성을 더한 진자)과 달랐다 (2 s에 1.5e-2 rad) | Simscape가 속도 신호를 1차로 거른다 (Solver Configuration의 `FilteringTimeConstant`, 기본 1e-3 s). 거름을 넣은 식은 Simscape와 1e-9 안에서 같다 | 부품에 `velocity_filter_s`를 둠. 기본은 0 (거르지 않음)이고 사용자가 정한다 | 해결 |
| 2 | 설계 | 거름을 인터페이스 앞의 신호 블록으로 두면 관성을 여전히 풀 수 없다 | 회로망에는 입력 신호의 미분이 없다 (`dependent states driven by inputs`) | 걸러진 속도를 부품의 상태로 둠. 기존 종속 상태 줄이기가 관성을 푼다 | 해결 |
| 3 | 정확도 | 거름은 근사다. 토크가 τ만큼 늦게 전해진다 | 관절 가속도를 회로망이 모른다 | 명세와 docstring에 적음. 가속도 신호로 정확히 잇는 방법은 옵션 목록 ⑱ | 받아들임 |
| 4 | Simscape 모델 | 직선 관절에 `ForceActuationMode`가 없다는 오류 | 직선 관절도 매개변수 이름이 `TorqueActuationMode`다 | 이름을 고침 | 해결 |
| 5 | Simscape 모델 | 첫 기록이 기준해와 크게 달랐다 (상대 1 이상) | 힘·토크 원천의 R과 C를 바꿔 이었다. LConn(1)이 R, RConn(2)가 C다 | 선을 바꿈. 그 뒤 기준해와 5.0e-9 (MI1), 2.6e-9 (MI2) | 해결 |
| 6 | 저장소 | main의 Manifest.toml이 Project.toml과 맞지 않는다는 경고 | 3D 패키지를 더한 병합 뒤 `Pkg.resolve()`를 하지 않았다 | `Pkg.resolve()` 실행. 바뀐 것은 해시와 Julia 1.13.3 표준 라이브러리 판 번호다 | 해결 |

## 검수 수치

- 기준해와의 최대 상대 차이, rtol 1e-10: MI1 DOPRI5 1.5e-10, BDF 5.0e-9, NDF 5.0e-9. MI2 DOPRI5 1.6e-8, BDF 3.4e-9, NDF 2.0e-9.
- Simscape 기록과의 차이, rtol 1e-10: 가장 큰 값 1.6e-8 (MI2 DOPRI5).
- 사례 파일과 API의 차이: 0.
