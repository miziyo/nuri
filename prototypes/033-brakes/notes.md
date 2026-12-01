# 033 조사 메모 (2026-11-30, R2026a 소스, 커밋 전)

## 읽을 수 있는 소스 (모두 `toolbox/physmod/sdl/library/sdl/+sdl/`)

| 블록 | 파일 | 핵심 | 032와의 관계 |
|---|---|---|---|
| Disk Friction Clutch | `+clutches/disk_friction_clutch.ssc` | 입력 P [Pa]. s = (P − p_min)[P ≥ p_min] r_eff nS A d_f, tK = μ_k s, tP = μ_s s, tM = −μ_s s. 매개변수: r_eff 또는 고리 지름, nS (4), piston_area (0.001 m²), d_f (0 < d_f ≤ 1), pressure_min (100 Pa), mu_visc, unidirectional 선택 | 032 Fundamental 핵심을 그대로 쓰는 감싸개 (Loaded-Contact Rotational과 거의 같다) |
| Cone Clutch | `+clutches/cone_clutch.ssc` | r_eff = (d_o³ − d_i³)/(3 (d_o² − d_i²) sin θ). 선택: 변속 연결 (상태 x, 링-허브 틈 3 mm, 강성 1e6, 감쇠 1e3로 hard stop, 점성 100), N = F_stroke · direction | 핵심 + 직선 위치 상태와 구간 접촉 힘 (030 hard stop과 비슷) |
| Band Brake | `+brakes/+rotational/band_brake.ssc` | 입력 F [N]. 팔 = (exp(μ φ) − 1) r_drum. τ = F tanh(4 ω / ω_thr) 팔 (F > 0일 때만, 아니면 0) + b ω. 기본: r_drum 150 mm, φ 270°, μ 0.3, b 0.01, ω_thr 0.01 rad/s | 핵심을 쓰지 않는 매끄러운 마찰 (030 friction처럼 소스 공개, 잠김 없음) |
| Double-Shoe Brake | `+brakes/+rotational/double_shoe_brake.ssc` | 입력 F. M_N, M_F, a_T (소스 56~58, 99~104행), 팔 = μ a_T cyl_arm (1/(M_N − M_F) + 1/(M_N + M_F)), 자기 잠김 검사 locking_level < 1. τ = F tanh(4 ω / ω_thr) 팔 + b ω | 위와 같다 |

- 암호화: `disc_brake.sscp`, `rotational_detent.sscp`, `translational_detent.sscp`, `dog_clutch.sscp`, `two_way_clutch.sscp`, `one_way_clutch.sscp`. Synchronizer는 `.ssc`로 읽을 수 있다.
- 묶음 제안: 033 = Band Brake, Double-Shoe Brake (매끄러운, 쉬움) + Disk Friction Clutch (032 핵심 재사용). Cone Clutch의 변속 연결은 그다음.
- band/double-shoe의 `cylinder_arm`과 `theta_max` 정의는 소스 중간 (60~100행)을 더 읽어야 한다.
