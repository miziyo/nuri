# 404 — 유량 제어 밸브 (Ball, Gate, Needle, Poppet) 16개

## 범위

- IL: Ball Valve, Gate Valve, Needle Valve, Poppet Valve.
- H: Ball Valve, Gate Valve, Needle Valve, Poppet Valve.
- G: Ball Valve, Gate Valve, Poppet Valve. TL: Gate Valve, Poppet Valve. MA: Ball Valve, Gate Valve, Poppet Valve.
- 압력 보상 밸브와 유량 분배 밸브는 405로 옮긴다 (압력 평형 스풀 상태가 필요하다).

## 식의 출처 (Simscape Fluids 문서, IL 블록 페이지)

- 게이트: S_open = π d₀²/4 − (d₀²/2 acos(h/d₀) − h/2 √(d₀² − h²)), h_max = d₀.
- 니들: S_open = π h sin(θ/2) (d₀ − h/2 sin θ), h_max = d₀ (1 − √(1 − cos(θ/2)))/sin θ.
- 줄기 포핏: S_open = π h sin(θ/2) (d_s + h/2 sin θ), h_max = d_s (√(1 + cos(θ/2)) − 1)/sin θ.
- 공 포핏 (날카로운 시트, 원뿔 시트): 문서 식 그대로 (`valve_geometries.jl` docstring).
- 회전 볼: 문서의 겹친 원 식. 볼 구멍 중심 거리 l과 회전각 φ의 관계는 문서에 없어 l = (R_port + R_bore) cos φ로 가정했다.
- 열림은 h_s = h_max λ_s(h/h_max)로 (매끈하게) 자르고 S = S_open(h_s) + S_leak다.
- 유량: IL은 `liquid_orifice_mass_flow`, H는 `hydraulic_reynolds_orifice_flow`, G·TL·MA는 각 분야의 국부 조임.

## 확인 대기 (.ssc, PC 큐 매개변수 CSV)

- 회전 볼의 l(φ).
- 유압 (H) 블록의 기하 식 (문서 식이 그림이라 읽지 못했다). IL 식을 썼다. H 기본값 C_d = 0.7, Re_cr = 12.
- 게이트 문서의 Δl = S + S_min (부호). 여기서는 다른 블록처럼 h = u − u_closed를 썼다.
- G·MA 볼 밸브의 Cv, Kv, 음속 컨덕턴스 매개변수화는 아직 없다 (면적만).

## 시험

- 기하: h_max에서 구멍 면적과 이어짐 (상대 1e-9), h = 0에서 0, 단조 증가, 손으로 쓴 식과 비교.
- IL, H: 잔차가 손으로 쓴 오리피스 식과 같음 (1e-10), 야코비안 중앙 차분.
- G, TL, MA: 입력 일정 망을 같은 면적의 가변 국부 조임 망과 비교 (1e-9).
- 벤치마크 F1 (IL 4개 밸브), F2 (H 4개 밸브): 손으로 쓴 상태 방정식 DOPRI5 rtol 1e-12 기준해.
