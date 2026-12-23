# 작업 506: 기체 터보 기계 (Simscape Fluids Gas/Turbomachinery).
#
# 원본은 암호화 `.sscp`라 문서 식과 PC MATLAB 탐침 (2026-12-23)을 따른다.
# 공통 틀: 두 기체 포트 (A 입구, B 출구)와 축 R, 케이스 C. 블록 안 전엔탈피는 하나 (ht_I = 출구 전엔탈피)이고
# 두 포트가 Foundation 대류 식 (ṁ_rev 문턱 포함)으로 이 값에 이어진다 (탐침: Φ_A, Φ_B가 1 W 이내로 맞음).
# 에너지 수지는 Φ_A + Φ_B + ṁ w = 0이다. w [J/kg]는 기체가 받는 일 (압축기 양수, 터빈 음수)이고
# 블록 안 전엔탈피는 ht_I = ht_in + w다. 입구 정압 온도 T_in은 ht_in = h(T_in) + (ṁ / (S_A ρ(p_A, T_in)))² / 2로 푼다.

const COMPRESSOR_SPEED_THRESHOLD = 0.03
const COMPRESSOR_MAP_SPEED_SMOOTHING = 0.01
const COMPRESSOR_EXPONENT_CEILING = 30.0
const COMPRESSOR_CHOKE_LOG_FLOOR = 1e-3
# 효율 지도 X의 유량 어긋남 κ [-] (PC 탐침으로 맞춘 값, 정확한 꼴 미확인: 점마다 0.0089~0.0098).
const COMPRESSOR_INLET_TEMPERATURE_STEP_K = 5.0
const FAN_TORQUE_SMOOTHING_FACTOR = 0.1

"""
    CompressorG(; parameterization=:analytical, design_speed_rpm=10000, design_pressure_ratio=7.5,
                design_mass_flow_kg_s=33, efficiency_spec=:analytical, efficiency=0.8, maximum_efficiency=0.887,
                minimum_efficiency=0.5, maximum_efficiency_mass_flow_kg_s=30, maximum_efficiency_pressure_ratio=7,
                spine_shape=1.5, speed_line_spread=5, speed_line_roundness=0.03, orthogonal_flatness=3,
                spine_flatness=4, orthogonal_gradient=15, spine_gradient=1, reference_pressure_Pa=101325,
                reference_temperature_K=288.15, mechanical_efficiency=0.9, area_A_m2=1, area_B_m2=1)

Simscape Compressor (G), 해석 맵. 포트는 (A, B, R, C)다 (Simscape LConn [A C], RConn [B R]).

보정값: Ñ = N_c / N_D, N_c = N √(T_ref / T_in), m̃ = ṁ_c / ṁ_D, ṁ_c = ṁ √(T_in / T_ref) p_ref / p_A,
p̃ = (π − 1) / (π_D − 1), π = p_B / p_A. N = ω_R − ω_C [rpm].

속도선 (탐침 8000~10000 rpm에서 확인): p̃ = Ñ^(a b) + 2 Ñ k ln(1 − (m̃ − Ñ^b) / k).
역식은 m̃ = Ñ^b + k (1 − exp((p̃ − Ñ^(a b)) / (2 Ñ k)))다. 세 자리의 Ñ는 모두 Ñ_e = √(Ñ² + 0.01²)이다
(PC 탐침: 100~1000 rpm에서 ε = 0.0100). Ñ ≈ 1에서 p̃가 약 6e-5 남는다 (원인 모름).

효율: 상수, 또는 해석식 η = η_max (1 − C |X|^c − D |m̃ / m̃₀ − 1|^d) ≥ η_min,
X = p̃ / m̃^(a + Δa − 1) − m̃, Δa = ln p̃₀ / ln m̃₀ − a, m̃₀ = ṁ_max,η / ṁ_D, p̃₀ = (π_max,η − 1) / (π_D − 1).
탐침 η와 0.02까지 차이가 남는다: 원본은 X 대신 X − s sign(X), s = 0.003~0.014를 쓰는 것처럼 보인다 (출처 모름).

입구 온도 T_in: 입구 전엔탈피 ht_in = ht_I − w를 포트 A의 정압 상태로 푼 값 h(T_in) + (ṁ / (S_A ρ(p_A, T_in)))² / 2.
기체가 받는 일 w = Δh_t,s / η (`gas_isentropic_total_work`, 전-전 정의). 역류에도 같은 식을 쓴다.

축: P_mech = P_fluid / η_mech, τ = P_mech / ω (R이 받는 부하 토크). N_c < 0.03 N_D이면 τ = 0 (탐침: 매끈 함수 없음).
표 맵 (Tabulated), 서지 여유 출력은 아직 없다.

내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_in = ht_I − w (입구 전엔탈피), (5) T_outA, (6) T_outB, (7) T_in.
ht_I 대신 ht_in을 미지수로 두면 T_in 식이 압력비와 떨어져 Newton이 안정하다.
속도선 잔차는 압력 꼴 p̃ − p̃(m̃, Ñ)이고 초크 너머 (z < 1e-3)는 ln z를 접선으로 늘인다.
역식 m̃(p̃)은 초크 근처에서 ∂m̃/∂p̃ ≈ 0이라 유량을 정한 회로에서 첫 Newton 걸음이 특이해진다.
"""
struct CompressorG <: Component
    design_speed_rad_s::Float64
    design_pressure_ratio::Float64
    design_mass_flow_kg_s::Float64
    analytical_efficiency::Bool
    efficiency::Float64
    maximum_efficiency::Float64
    minimum_efficiency::Float64
    best_mass_flow::Float64
    efficiency_exponent::Float64
    spine_shape::Float64
    speed_line_spread::Float64
    speed_line_roundness::Float64
    orthogonal_flatness::Float64
    spine_flatness::Float64
    orthogonal_gradient::Float64
    spine_gradient::Float64
    reference_pressure_Pa::Float64
    reference_temperature_K::Float64
    mechanical_efficiency::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties{PerfectGas}
end

function CompressorG(; parameterization=:analytical, design_speed_rpm=10000, design_pressure_ratio=7.5,
        design_mass_flow_kg_s=33, efficiency_spec=:analytical, efficiency=0.8, maximum_efficiency=0.887,
        minimum_efficiency=0.5, maximum_efficiency_mass_flow_kg_s=30, maximum_efficiency_pressure_ratio=7,
        spine_shape=1.5, speed_line_spread=5, speed_line_roundness=0.03, orthogonal_flatness=3, spine_flatness=4,
        orthogonal_gradient=15, spine_gradient=1, reference_pressure_Pa=101325, reference_temperature_K=288.15,
        mechanical_efficiency=0.9, area_A_m2=1, area_B_m2=1)
    liquid_choice(parameterization, :parameterization, (:analytical,))
    efficiency_spec = liquid_choice(efficiency_spec, :efficiency_spec, (:constant, :analytical))
    design_ratio = positive_liquid_parameter(design_pressure_ratio, :design_pressure_ratio)
    if design_ratio <= 1
        throw(ArgumentError("design_pressure_ratio must be greater than 1"))
    end
    design_flow = positive_liquid_parameter(design_mass_flow_kg_s, :design_mass_flow_kg_s)
    best_ratio = positive_liquid_parameter(maximum_efficiency_pressure_ratio, :maximum_efficiency_pressure_ratio)
    best_flow = positive_liquid_parameter(maximum_efficiency_mass_flow_kg_s, :maximum_efficiency_mass_flow_kg_s) /
                design_flow
    best_pressure = (best_ratio - 1) / (design_ratio - 1)
    shape = positive_liquid_parameter(spine_shape, :spine_shape)
    # a + Δa = ln p̃₀ / ln m̃₀ (최고 효율점을 지나는 지수).
    exponent = best_flow == 1 ? shape : log(best_pressure) / log(best_flow)
    efficiencies = (efficiency, maximum_efficiency, minimum_efficiency, mechanical_efficiency)
    if any(value -> value <= 0 || value > 1, efficiencies)
        throw(ArgumentError("efficiencies must be in (0, 1]"))
    end
    if minimum_efficiency > maximum_efficiency
        throw(ArgumentError("minimum_efficiency must not exceed maximum_efficiency"))
    end
    return CompressorG(2pi / 60 * positive_liquid_parameter(design_speed_rpm, :design_speed_rpm), design_ratio,
        design_flow, efficiency_spec === :analytical, Float64(efficiency), Float64(maximum_efficiency),
        Float64(minimum_efficiency), best_flow, exponent, shape,
        positive_liquid_parameter(speed_line_spread, :speed_line_spread),
        positive_liquid_parameter(speed_line_roundness, :speed_line_roundness),
        positive_liquid_parameter(orthogonal_flatness, :orthogonal_flatness),
        positive_liquid_parameter(spine_flatness, :spine_flatness),
        positive_liquid_parameter(orthogonal_gradient, :orthogonal_gradient),
        positive_liquid_parameter(spine_gradient, :spine_gradient),
        positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa),
        positive_liquid_parameter(reference_temperature_K, :reference_temperature_K),
        Float64(mechanical_efficiency), positive_liquid_parameter(area_A_m2, :area_A_m2),
        positive_liquid_parameter(area_B_m2, :area_B_m2), DEFAULT_GAS)
end

function with_domain_parameters(component::CompressorG, port_parameters)
    fields = [getfield(component, name) for name in fieldnames(CompressorG)]
    fields[end] = port_parameters[1]
    return CompressorG(fields...)
end

"""
    TurbineG(; nominal_mass_flow_kg_s=48, nominal_pressure_ratio=2, efficiency=0.8, mechanical_efficiency=0.9,
             reference_pressure_Pa=101325, reference_temperature_K=288.15, area_A_m2=1, area_B_m2=1)

Simscape Turbine (G), 해석 유량식과 상수 효율. 포트는 (A 입구, B 출구, R 축, C 케이스)다
(Simscape LConn [A R], RConn [B C]: 압축기와 축·케이스 위치가 다르다).

유량 (탐침 π = 0.9~5에서 상대 1e-6, 회전수와 무관): π = p_A / p_B, u = 1 − π⁻², u_n = 1 − π_n⁻²,

    ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n),  ε = 1e-3,

ṁ = ṁ_c (p_A / p_ref) / √(T_in / T_ref). 역류 (π < 1)도 같은 식이다 (u < 0 → ṁ < 0).

일: 기체가 받는 일 w = η Δh_t,s (`gas_isentropic_total_work`, 팽창이면 음수), P_fluid = −ṁ w가 터빈이 빼내는 일률이다.
축: P_shaft = η_mech P_fluid, 부하 토크 τ = −2 P_shaft / (ω + √(ω² + 4 ω₀²)), ω₀ = π/60 rad/s (0.5 rpm, 고정).
ω ≫ ω₀이면 τ = −P_shaft / ω (R을 돌리는 쪽). 음의 속도에서는 식대로 매우 커진다 (Simscape와 같음).

"""
struct TurbineG <: Component
    nominal_mass_flow_kg_s::Float64
    nominal_flow_factor::Float64
    efficiency::Float64
    mechanical_efficiency::Float64
    reference_pressure_Pa::Float64
    reference_temperature_K::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties{PerfectGas}
end

const TURBINE_FLOW_SMOOTHING = 1e-3
const TURBINE_TORQUE_SPEED_RAD_S = pi / 60

function TurbineG(; nominal_mass_flow_kg_s=48, nominal_pressure_ratio=2, efficiency=0.8, mechanical_efficiency=0.9,
        reference_pressure_Pa=101325, reference_temperature_K=288.15, area_A_m2=1, area_B_m2=1)
    nominal_ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    if nominal_ratio <= 1
        throw(ArgumentError("nominal_pressure_ratio must be greater than 1"))
    end
    efficiencies = (efficiency, mechanical_efficiency)
    if any(value -> value <= 0 || value > 1, efficiencies)
        throw(ArgumentError("efficiencies must be in (0, 1]"))
    end
    # ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n)의 상수 ṁ_n / √u_n.
    nominal_u = 1 - nominal_ratio^-2
    flow = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    return TurbineG(flow, flow / sqrt(nominal_u), Float64(efficiency), Float64(mechanical_efficiency),
        positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa),
        positive_liquid_parameter(reference_temperature_K, :reference_temperature_K),
        positive_liquid_parameter(area_A_m2, :area_A_m2), positive_liquid_parameter(area_B_m2, :area_B_m2), DEFAULT_GAS)
end

function with_domain_parameters(component::TurbineG, port_parameters)
    fields = [getfield(component, name) for name in fieldnames(TurbineG)]
    fields[end] = port_parameters[1]
    return TurbineG(fields...)
end

"""
    FanG(; nominal_flow_rate_m3_s=0.12, nominal_pressure_Pa=5400, nominal_efficiency=0.4, maximum_pressure_Pa=6400,
         maximum_flow_rate_m3_s=0.24, reference_speed_rpm=3000, speed_threshold_factor=0.01, diameter_ratio=1,
         orientation=1, area_A_m2=0.01, area_B_m2=0.01)

Simscape Fan (G), Nominal 매개변수화와 효율 지정. 포트는 (A, B, R, C)다 (Simscape LConn [A C], RConn [B R]).
PC 탐침 (2026-12-23)으로 확인한 식이다. 기호: q_n, q_m (명목·최대 유량), Δp_n, Δp_max, ω_ref.

체적 유량 q = ṁ / ρ(p_A, T_in) (블록 안 입구 정압 상태, 압축기와 같은 T_in, 밀도 보정 없음). 문턱 속도 ω_th = 0.01 ω_ref로

    ω_eff = (ω + √(ω² + ω_th²)) / 2,  x = ω_eff / ω_ref,  q_r = q / (x D³),

정압 상승 p_B − p_A = x² D² Δp_ref(q_r). Δp_ref는 q_n에서 기울기가 이어지는 구간식이다:
q ≤ 0: Δp_max, 0 ≤ q ≤ q_n: Δp_max − (Δp_max − Δp_n)(q/q_n)², q_n ≤ q ≤ q_m: Δp_n + s₁(q − q_n) + c₂(q − q_n)²
(s₁ = −2(Δp_max − Δp_n)/q_n, c₂는 q_m에서 0이 되게), q > q_m: s₂(q − q_m), s₂ = s₁ + 2c₂(q_m − q_n).
ω = ω_ref에서도 x = 1 + (ω_th/ω)²/4라 Δp가 Δp_ref보다 상대 5e-5 크다 (탐침의 +0.33 Pa).

효율 η(q_r) = η_n (q_r/q_n)(2 − q_r/q_n) (0 < q_r < q_m, 밖에서는 0).
축 일률 P_ref(q_r) = q_r Δp_ref / η, 끝 값은 극한: q_r ≤ 0이면 Δp_max q_n / (2 η_n), q_r ≥ q_m이면 −s₂ q_n² / η_n.
부하 토크 τ = D⁵ P_ref(q_r) ω √(ω² + ε²) / ω_ref³, ε = 0.1 ω_th (홀함수, 탐침 10~40 rpm에서 맞음, ε는 추정).
ω ≫ ω_th이면 τ = P_mech / ω, P_mech = x³ D⁵ P_ref.

기체 일: w = (p_B − p_A) / ρ_A (q Δp를 기체에 넣는다, 탐침 T_B와 7자리 일치). 축 일률과 기체 일률의 차이는 버린다.
"""
struct FanG <: Component
    nominal_flow_rate_m3_s::Float64
    nominal_pressure_Pa::Float64
    nominal_efficiency::Float64
    maximum_pressure_Pa::Float64
    maximum_flow_rate_m3_s::Float64
    reference_speed_rad_s::Float64
    speed_threshold_rad_s::Float64
    diameter_ratio::Float64
    orientation::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties{PerfectGas}
end

function FanG(; nominal_flow_rate_m3_s=0.12, nominal_pressure_Pa=5400, nominal_efficiency=0.4, maximum_pressure_Pa=6400,
        maximum_flow_rate_m3_s=0.24, reference_speed_rpm=3000, speed_threshold_factor=0.01, diameter_ratio=1,
        orientation=1, area_A_m2=0.01, area_B_m2=0.01)
    nominal_flow = positive_liquid_parameter(nominal_flow_rate_m3_s, :nominal_flow_rate_m3_s)
    maximum_flow = positive_liquid_parameter(maximum_flow_rate_m3_s, :maximum_flow_rate_m3_s)
    nominal_pressure = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    maximum_pressure = positive_liquid_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    if maximum_flow <= nominal_flow
        throw(ArgumentError("maximum_flow_rate_m3_s must exceed nominal_flow_rate_m3_s"))
    end
    if maximum_pressure <= nominal_pressure
        throw(ArgumentError("maximum_pressure_Pa must exceed nominal_pressure_Pa"))
    end
    if nominal_efficiency <= 0 || nominal_efficiency > 1
        throw(ArgumentError("nominal_efficiency must be in (0, 1]"))
    end
    if orientation != 1 && orientation != -1
        throw(ArgumentError("orientation must be 1 or -1"))
    end
    reference_speed = 2pi / 60 * positive_liquid_parameter(reference_speed_rpm, :reference_speed_rpm)
    threshold = positive_liquid_parameter(speed_threshold_factor, :speed_threshold_factor) * reference_speed
    return FanG(nominal_flow, nominal_pressure, Float64(nominal_efficiency), maximum_pressure, maximum_flow,
        reference_speed, threshold, positive_liquid_parameter(diameter_ratio, :diameter_ratio), Float64(orientation),
        positive_liquid_parameter(area_A_m2, :area_A_m2), positive_liquid_parameter(area_B_m2, :area_B_m2), DEFAULT_GAS)
end

function with_domain_parameters(component::FanG, port_parameters)
    fields = [getfield(component, name) for name in fieldnames(FanG)]
    fields[end] = port_parameters[1]
    return FanG(fields...)
end

# 구간식 계수: (s₁, c₂, s₂).
@inline function fan_curve_coefficients(fan::FanG)
    nominal_flow = fan.nominal_flow_rate_m3_s
    span = fan.maximum_flow_rate_m3_s - nominal_flow
    first_slope = -2 * (fan.maximum_pressure_Pa - fan.nominal_pressure_Pa) / nominal_flow
    curvature = (-fan.nominal_pressure_Pa - first_slope * span) / span^2
    last_slope = first_slope + 2 * curvature * span
    return first_slope, curvature, last_slope
end

"""
    fan_reference_pressure(fan, flow_rate_m3_s)

기준 속도의 정압 상승 Δp_ref(q) [Pa] (구간식, q_n에서 기울기 연속)다.
"""
@inline function fan_reference_pressure(fan::FanG, flow_rate)
    nominal_flow = fan.nominal_flow_rate_m3_s
    first_slope, curvature, last_slope = fan_curve_coefficients(fan)
    if dual_value(flow_rate) <= 0
        return zero(flow_rate) + fan.maximum_pressure_Pa
    end
    if dual_value(flow_rate) <= nominal_flow
        return fan.maximum_pressure_Pa - (fan.maximum_pressure_Pa - fan.nominal_pressure_Pa) * (flow_rate / nominal_flow)^2
    end
    if dual_value(flow_rate) <= fan.maximum_flow_rate_m3_s
        offset = flow_rate - nominal_flow
        return fan.nominal_pressure_Pa + first_slope * offset + curvature * offset^2
    end
    return last_slope * (flow_rate - fan.maximum_flow_rate_m3_s)
end

"""
    fan_efficiency(fan, flow_rate_m3_s)

η(q) = η_n (q/q_n)(2 − q/q_n) (0 < q < q_m), 밖에서는 0이다.
"""
@inline function fan_efficiency(fan::FanG, flow_rate)
    if dual_value(flow_rate) <= 0 || dual_value(flow_rate) >= fan.maximum_flow_rate_m3_s
        return zero(flow_rate)
    end
    ratio = flow_rate / fan.nominal_flow_rate_m3_s
    return fan.nominal_efficiency * ratio * (2 - ratio)
end

"""
    fan_reference_power(fan, flow_rate_m3_s)

기준 속도의 축 일률 P_ref(q) = q Δp_ref(q) / η(q) [W]다. 끝 값은 0/0의 극한으로 둔다.
"""
@inline function fan_reference_power(fan::FanG, flow_rate)
    if dual_value(flow_rate) <= 0
        return zero(flow_rate) + fan.maximum_pressure_Pa * fan.nominal_flow_rate_m3_s / (2 * fan.nominal_efficiency)
    end
    if dual_value(flow_rate) >= fan.maximum_flow_rate_m3_s
        _, _, last_slope = fan_curve_coefficients(fan)
        return zero(flow_rate) - last_slope * fan.nominal_flow_rate_m3_s^2 / fan.nominal_efficiency
    end
    return flow_rate * fan_reference_pressure(fan, flow_rate) / fan_efficiency(fan, flow_rate)
end

# 팬 상사 법칙: (속도 비 x, 지름 비 D, 기준 유량 q_r, 회전 속도 ω [rad/s]).
@inline function fan_similarity(fan::FanG, variables)
    speed = fan.orientation * (variables[5] - variables[6])
    effective_speed = (speed + sqrt(speed^2 + fan.speed_threshold_rad_s^2)) / 2
    speed_ratio = effective_speed / fan.reference_speed_rad_s
    density_a = gas_density(fan.gas, variables[13], variables[1])
    flow_rate = variables[7] / density_a
    diameter = fan.diameter_ratio
    return speed_ratio, diameter, flow_rate / (speed_ratio * diameter^3), speed, density_a
end

"""
    PositiveDisplacementCompressorG(; displacement_m3_rev=130e-6, thermodynamic_model=:polytropic,
        polytropic_exponent=1.2, isentropic_efficiency=0.65, nominal_volumetric_efficiency=0.95,
        nominal_pressure_ratio=5, nominal_inlet_temperature_K=293.15, mechanical_efficiency=0.9,
        area_A_m2=0.01, area_B_m2=0.01)

Simscape Positive-Displacement Compressor (G), 배제 부피 지정과 해석 효율. 포트는 (A, B, R, C)다
(Simscape LConn [A C], RConn [B R]). PC 탐침 (2026-12-23)으로 확인한 식이다.

유량: f = ω / (2π) [rev/s], q = η_v V f, ṁ = ρ(p_A, T_in) q (블록 안 입구 정압 상태). pr = p_B / p_A.
폴리트로픽: η_v = 1 + C − C pr^(1/n), C = (1 − η_v,n) / (pr_n^(1/n) − 1) (1을 넘어도 자르지 않는다).
  기체 일 w = h(T_2) − h(T_in) + (v_2² − v_1²) / 2, T_2 = T_in pr^((n−1)/n), v_1 = ṁ / (ρ_1 S_A), v_2 = ṁ / (ρ(p_B, T_2) S_B).
  부하 토크 τ = n / (n − 1) η_v p_A V (pr^((n−1)/n) − 1) / (2π η_mech) (ω와 무관, 축 일률 ≠ 기체 일률: 차이는 열로 버림).
등엔트로피: η_v = 1 + C − C pr T_in / T_2 (T_2 = 실제 출구 정압 온도), C = (1 − η_v,n) / (vr_n − 1),
  vr_n = pr_n T_n / T_out,n, T_out,n = T_n (1 + (pr_n^(R/c_p) − 1) / η_s). 기체 일 w = Δh_t,s / η_s
  (`gas_isentropic_total_work`), 부하 토크 τ = ṁ w / (η_mech ω) = ρ_1 η_v V w / (2π η_mech).
배제 부피를 공칭 유량·속도로 주는 방식과 표 효율은 아직 없다.
"""
struct PositiveDisplacementCompressorG <: Component
    displacement_m3_rev::Float64
    isentropic::Bool
    polytropic_exponent::Float64
    isentropic_efficiency::Float64
    volumetric_coefficient::Float64
    nominal_pressure_ratio::Float64
    mechanical_efficiency::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties{PerfectGas}
end

function PositiveDisplacementCompressorG(; displacement_m3_rev=130e-6, thermodynamic_model=:polytropic,
        polytropic_exponent=1.2, isentropic_efficiency=0.65, nominal_volumetric_efficiency=0.95,
        nominal_pressure_ratio=5, nominal_inlet_temperature_K=293.15, mechanical_efficiency=0.9,
        area_A_m2=0.01, area_B_m2=0.01, gas=DEFAULT_GAS)
    thermodynamic_model = liquid_choice(thermodynamic_model, :thermodynamic_model, (:polytropic, :isentropic))
    exponent = positive_liquid_parameter(polytropic_exponent, :polytropic_exponent)
    if exponent <= 1
        throw(ArgumentError("polytropic_exponent must be greater than 1"))
    end
    nominal_ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    if nominal_ratio <= 1
        throw(ArgumentError("nominal_pressure_ratio must be greater than 1"))
    end
    efficiencies = (isentropic_efficiency, nominal_volumetric_efficiency, mechanical_efficiency)
    if any(value -> value <= 0 || value > 1, efficiencies)
        throw(ArgumentError("efficiencies must be in (0, 1]"))
    end
    isentropic = thermodynamic_model === :isentropic
    # η_v = 1 + C − C r의 계수 C (r = pr^(1/n) 또는 부피비).
    nominal_ratio_term = nominal_ratio^(1 / exponent)
    if isentropic
        heat_ratio = specific_gas_constant(gas.model) / gas_specific_heat(gas)
        nominal_inlet = positive_liquid_parameter(nominal_inlet_temperature_K, :nominal_inlet_temperature_K)
        nominal_outlet = nominal_inlet * (1 + (nominal_ratio^heat_ratio - 1) / isentropic_efficiency)
        nominal_ratio_term = nominal_ratio * nominal_inlet / nominal_outlet
    end
    coefficient = (1 - nominal_volumetric_efficiency) / (nominal_ratio_term - 1)
    return PositiveDisplacementCompressorG(positive_liquid_parameter(displacement_m3_rev, :displacement_m3_rev),
        isentropic, exponent, Float64(isentropic_efficiency), coefficient, nominal_ratio, Float64(mechanical_efficiency),
        positive_liquid_parameter(area_A_m2, :area_A_m2), positive_liquid_parameter(area_B_m2, :area_B_m2), gas)
end

function with_domain_parameters(component::PositiveDisplacementCompressorG, port_parameters)
    fields = [getfield(component, name) for name in fieldnames(PositiveDisplacementCompressorG)]
    fields[end] = port_parameters[1]
    return PositiveDisplacementCompressorG(fields...)
end

const GasTurbomachine = Union{CompressorG, TurbineG, FanG, PositiveDisplacementCompressorG}

port_domains(::GasTurbomachine) = (GAS_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::GasTurbomachine) = (GAS_TWO_PORT_SUFFIXES..., "", "")
component_internals(::GasTurbomachine) = 7
is_linear(::GasTurbomachine) = false

# 시작값: ṁ = 설계 (공칭) 유량 (ṁ = 0에서 선형화하면 대류 식이 ht_in을 거의 정하지 못해 첫 걸음이 크게 튄다).
function initial_internals(component::GasTurbomachine)
    start = vcat(gas_two_port_start(component.gas), component.gas.atmospheric_temperature_K)
    mass_flow = turbomachine_start_flow(component)
    start[1] = mass_flow
    start[2] = mass_flow * start[4]
    start[3] = -mass_flow * start[4]
    return start
end

turbomachine_start_flow(component::CompressorG) = component.design_mass_flow_kg_s
turbomachine_start_flow(component::TurbineG) = component.nominal_mass_flow_kg_s
# 용적형: 1000 rpm에서 배제 부피를 대기 밀도로 채운 유량.
function turbomachine_start_flow(component::PositiveDisplacementCompressorG)
    gas = component.gas
    density = gas_density(gas, gas.atmospheric_temperature_K, gas.atmospheric_pressure_Pa)
    return density * component.displacement_m3_rev * 1000 / 60
end
# 팬: 공칭 체적 유량 × 대기 밀도.
function turbomachine_start_flow(component::FanG)
    gas = component.gas
    density = gas_density(gas, gas.atmospheric_temperature_K, gas.atmospheric_pressure_Pa)
    return component.nominal_flow_rate_m3_s * density
end

function limit_newton_step!(component::GasTurbomachine, view, point, step)
    limit_gas_two_port_step!(step, component.gas, view)
    clip_newton_step!(step, view.internals[7], COMPRESSOR_INLET_TEMPERATURE_STEP_K)
    for port in 1:4
        limit_positive_ratio_step!(step, port_node(view, port), point.z)
    end
    for k in 5:7
        limit_positive_ratio_step!(step, view.internals[k], point.z)
    end
    return nothing
end

# 양수 미지수 (압력, 절대 온도)의 걸음을 새 값이 옛 값의 1/2 ~ 2배 안에 들게 자른다 (새 값 = 옛 값 − 걸음).
# 압력비의 거듭제곱과 √T가 음수에서 정의되지 않기 때문이다.
@inline function limit_positive_ratio_step!(step, index, values)
    if index == 0
        return nothing
    end
    value = values[index]
    if value > 0
        step[index] = clamp(step[index], -value, value / 2)
    end
    return nothing
end

"""
    gas_isentropic_total_work(gas, area_a_m2, area_b_m2, pressure_a, pressure_b, mass_flow, inlet_temperature_K)

A (입구)에서 B (출구)까지 등엔트로피 전엔탈피 변화 Δh_t,s [J/kg]다 (PC 탐침, 터빈 21점·압축기 16점 7자리 일치).
T_2s = T_1 (p_B / p_A)^(R / c_p), v_1 = ṁ / (ρ(p_A, T_1) S_A), v_2s = ṁ / (ρ(p_B, T_2s) S_B)일 때

    Δh_t,s = h(T_2s) − h(T_1) + v_2s² / 2 − v_1² / 2

이다. 출구 운동 에너지는 실제 출구 속도가 아니라 등엔트로피 출구 밀도의 속도로 계산한다.
압축이면 양수, 팽창이면 음수다.
"""
@inline function gas_isentropic_total_work(gas, area_a_m2, area_b_m2, pressure_a, pressure_b, mass_flow,
        inlet_temperature_K)
    exponent = specific_gas_constant(gas.model) / gas_specific_heat(gas)
    outlet_temperature_K = inlet_temperature_K * (pressure_b / pressure_a)^exponent
    inlet_velocity = mass_flow / (area_a_m2 * gas_density(gas, inlet_temperature_K, pressure_a))
    outlet_velocity = mass_flow / (area_b_m2 * gas_density(gas, outlet_temperature_K, pressure_b))
    static_work = gas_enthalpy(gas, outlet_temperature_K) - gas_enthalpy(gas, inlet_temperature_K)
    return static_work + outlet_velocity^2 / 2 - inlet_velocity^2 / 2
end

# 부품의 Δh_t,s (variables 순서는 `turbomachine_flow_and_work`와 같다).
@inline function turbomachine_isentropic_work(component, variables)
    return gas_isentropic_total_work(component.gas, component.area_a_m2, component.area_b_m2, variables[1],
        variables[3], variables[7], variables[13])
end

# T_in 식 [K]: (h(T_in) + (ṁ / (S_A ρ(p_A, T_in)))² / 2 − ht_in) / c_p.
@inline function turbomachine_inlet_equation(gas, area_a_m2, pressure_a, mass_flow, inlet_total_enthalpy,
        inlet_temperature)
    velocity = mass_flow / (area_a_m2 * gas_density(gas, inlet_temperature, pressure_a))
    return (gas_enthalpy(gas, inlet_temperature) + velocity^2 / 2 - inlet_total_enthalpy) / gas_specific_heat(gas)
end

@inline function evaluate!(residual, jacobian, component::GasTurbomachine, view, point, mode)
    gas = component.gas
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    flow_equation, work = turbomachine_flow_and_work(component, variables)
    mass_flow = variables[7]
    gas_power = mass_flow * work
    balance_equation = variables[8] + variables[9] + gas_power
    # 두 포트 대류는 블록 안 전엔탈피 ht_I = ht_in + w (출구 쪽 값) 하나를 쓴다.
    inner_total_enthalpy = variables[10] + work
    convection_variables = (variables[1], variables[2], variables[3], variables[4], variables[7], variables[8],
        variables[9], inner_total_enthalpy, variables[11], variables[12])
    energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_a_m2, component.area_b_m2,
        convection_variables)
    inlet_equation = turbomachine_inlet_equation(gas, component.area_a_m2, variables[1], mass_flow, variables[10],
        variables[13])
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b, outlet_a, outlet_b, inlet_equation))
    # 축 부하 토크: R이 받는 τ, 케이스 C는 반작용 −τ.
    torque = turbomachine_load_torque(component, variables, gas_power)
    add_dual_port_flow!(residual, jacobian, view, 5, columns, torque)
    add_dual_port_flow!(residual, jacobian, view, 6, columns, -torque)
    return nothing
end

# 이중수 흐름 하나를 포트 절점의 보존식에 더한다 (값과 국소 미분).
@inline function add_dual_port_flow!(residual, jacobian, view, port, columns, flow)
    add_flow!(residual, view, port, flow.value)
    node = port_node(view, port)
    for j in eachindex(columns)
        add_jacobian!(jacobian, node, columns[j], flow.partials[j])
    end
    return nothing
end

"""
    compressor_map_flow(compressor, normalized_speed, normalized_pressure)

속도선 역식 m̃ = Ñ_e^b + k (1 − exp(e)), e = (p̃ − Ñ_e^(a b)) / (2 Ñ_e k), Ñ_e = √(Ñ² + 0.01²)다.
e > 30이면 exp를 접선으로 늘인다. 회로망 식은 압력 꼴 `compressor_map_pressure`를 쓰고, 이 함수는 시험과 해석용이다.
"""
@inline function compressor_map_flow(compressor::CompressorG, normalized_speed, normalized_pressure)
    speed = sqrt(normalized_speed^2 + COMPRESSOR_MAP_SPEED_SMOOTHING^2)
    spread = compressor.speed_line_spread
    roundness = compressor.speed_line_roundness
    spine = compressor_speed_power(normalized_speed, compressor.spine_shape * spread)
    exponent = (normalized_pressure - spine) / (2 * speed * roundness)
    largest = COMPRESSOR_EXPONENT_CEILING
    # 접선 연장: exp e ≈ exp(e_max) (1 + e − e_max).
    growth = dual_value(exponent) < largest ? exp(exponent) : exp(largest) * (1 + exponent - largest)
    return compressor_speed_power(normalized_speed, spread) + roundness * (1 - growth)
end

"""
    compressor_map_pressure(compressor, normalized_speed, normalized_flow)

속도선 p̃ = P(Ñ, a b) + 2 Ñ_e k ln z, z = 1 − (m̃ − P(Ñ, b)) / k, Ñ_e = √(Ñ² + 0.01²),
P(Ñ, n) = Ñ (Ñ² + 0.01²)^((n − 1)/2)다 (`compressor_speed_power`).
초크 너머 (z < z_min = 1e-3)에서는 ln z를 접선 ln z_min + (z − z_min) / z_min으로 늘인다.
"""
@inline function compressor_map_pressure(compressor::CompressorG, normalized_speed, normalized_flow)
    speed = sqrt(normalized_speed^2 + COMPRESSOR_MAP_SPEED_SMOOTHING^2)
    spread = compressor.speed_line_spread
    roundness = compressor.speed_line_roundness
    spine = compressor_speed_power(normalized_speed, compressor.spine_shape * spread)
    log_argument = 1 - (normalized_flow - compressor_speed_power(normalized_speed, spread)) / roundness
    smallest = COMPRESSOR_CHOKE_LOG_FLOOR
    log_value = dual_value(log_argument) > smallest ? log(log_argument) :
                log(smallest) + (log_argument - smallest) / smallest
    return spine + 2 * speed * roundness * log_value
end

"""
    compressor_efficiency(compressor, normalized_flow, normalized_pressure)

등엔트로피 효율 η다 (상수 또는 해석식, η_min 아래로 자름).
해석식: η = η_max (1 − C|X|^c − D|m̃/m̃₀ − 1|^d), X = p̃ / ((m̃ + 0.01)(m̃² + 0.01²)^((e − 2)/2)) − m̃.
이 꼴은 2P 압축기 PC Simscape 탐침 (PR 256, 41점 2e-15)에서 찾았다. 예전의 맞춘 꼴 p̃ (m̃ − 0.00974) m̃^(−e)를 대신한다.
"""
@inline function compressor_efficiency(compressor::CompressorG, normalized_flow, normalized_pressure)
    if !compressor.analytical_efficiency
        return one(normalized_flow) * compressor.efficiency
    end
    if dual_value(normalized_flow) <= 0
        return one(normalized_flow) * compressor.minimum_efficiency
    end
    smoothing = COMPRESSOR_MAP_SPEED_SMOOTHING
    offset = normalized_pressure / ((normalized_flow + smoothing) *
             (normalized_flow^2 + smoothing^2)^((compressor.efficiency_exponent - 2) / 2)) - normalized_flow
    along = normalized_flow / compressor.best_mass_flow - 1
    value = compressor.maximum_efficiency * (1 - compressor.orthogonal_gradient * abs(offset)^compressor.orthogonal_flatness -
                                             compressor.spine_gradient * abs(along)^compressor.spine_flatness)
    if dual_value(value) < compressor.minimum_efficiency
        return one(normalized_flow) * compressor.minimum_efficiency
    end
    return value
end

"""
    compressor_speed_power(normalized_speed, n)

매끈한 거듭제곱 P(Ñ, n) = Ñ (Ñ² + 0.01²)^((n − 1)/2)다 (Ñ ≫ 0.01이면 Ñ^n). 2P 압축기 PC Simscape 탐침
(PR 256, 160점 5e-12)에서 찾은 꼴이다.
"""
@inline function compressor_speed_power(normalized_speed, n)
    return normalized_speed * (normalized_speed^2 + COMPRESSOR_MAP_SPEED_SMOOTHING^2)^((n - 1) / 2)
end

# 압축기 보정값 (Ñ, m̃, p̃)과 압력비 π = p_B / p_A.
@inline function compressor_corrected(compressor::CompressorG, variables)
    pressure_a = variables[1]
    temperature_ratio = sqrt(variables[13] / compressor.reference_temperature_K)
    normalized_speed = (variables[5] - variables[6]) / temperature_ratio / compressor.design_speed_rad_s
    corrected_flow = variables[7] * temperature_ratio * compressor.reference_pressure_Pa / pressure_a
    normalized_flow = corrected_flow / compressor.design_mass_flow_kg_s
    pressure_ratio = variables[3] / pressure_a
    normalized_pressure = (pressure_ratio - 1) / (compressor.design_pressure_ratio - 1)
    return normalized_speed, normalized_flow, normalized_pressure, pressure_ratio
end

"""
    turbomachine_flow_and_work(component, variables)

(유량 법칙 잔차 [-], 기체가 받는 일 w [J/kg])를 반환한다.
variables는 (p_A, T_A, p_B, T_B, ω_R, ω_C, ṁ, Φ_A, Φ_B, ht_in, T_outA, T_outB, T_in)의 이중수다.
압축기: 잔차 p̃ − p̃(m̃, Ñ), w = Δh_t,s / η (`gas_isentropic_total_work`).
"""
@inline function turbomachine_flow_and_work(compressor::CompressorG, variables)
    normalized_speed, normalized_flow, normalized_pressure, pressure_ratio = compressor_corrected(compressor, variables)
    flow_equation = normalized_pressure - compressor_map_pressure(compressor, normalized_speed, normalized_flow)
    efficiency = compressor_efficiency(compressor, normalized_flow, normalized_pressure)
    work = turbomachine_isentropic_work(compressor, variables) / efficiency
    return flow_equation, work
end

"""
    turbomachine_load_torque(component, variables, gas_power)

축 R이 받는 부하 토크 [N·m] (이중수)다. gas_power = ṁ w [W].
압축기: τ = P / (η_mech ω), 보정 속도 N_c < 0.03 N_D이면 0.
"""
@inline function turbomachine_load_torque(compressor::CompressorG, variables, gas_power)
    normalized_speed, _, _, _ = compressor_corrected(compressor, variables)
    if dual_value(normalized_speed) < COMPRESSOR_SPEED_THRESHOLD
        return zero(gas_power)
    end
    return gas_power / compressor.mechanical_efficiency / (variables[5] - variables[6])
end

"""
    turbine_corrected_flow(turbine, pressure_ratio)

보정 유량 ṁ_c = ṁ_n u / ((u² + ε²)^(1/4) √u_n), u = 1 − π⁻², π = p_A / p_B다.
"""
@inline function turbine_corrected_flow(turbine::TurbineG, pressure_ratio)
    u = 1 - 1 / pressure_ratio^2
    return turbine.nominal_flow_factor * u / sqrt(sqrt(u^2 + TURBINE_FLOW_SMOOTHING^2))
end

# 터빈: 잔차 (ṁ_c − ṁ_c(π)) / ṁ_n, w = η Δh_t,s (팽창이면 Δh_t,s < 0).
@inline function turbomachine_flow_and_work(turbine::TurbineG, variables)
    pressure_a = variables[1]
    pressure_ratio = pressure_a / variables[3]
    temperature_ratio = sqrt(variables[13] / turbine.reference_temperature_K)
    corrected_flow = variables[7] * temperature_ratio * turbine.reference_pressure_Pa / pressure_a
    flow_equation = (corrected_flow - turbine_corrected_flow(turbine, pressure_ratio)) / turbine.nominal_mass_flow_kg_s
    work = turbine.efficiency * turbomachine_isentropic_work(turbine, variables)
    return flow_equation, work
end

# 터빈: P_shaft = −η_mech ṁ w, τ = −2 P_shaft / (ω + √(ω² + 4 ω₀²)).
@inline function turbomachine_load_torque(turbine::TurbineG, variables, gas_power)
    speed = variables[5] - variables[6]
    shaft_power = -turbine.mechanical_efficiency * gas_power
    return -2 * shaft_power / (speed + sqrt(speed^2 + 4 * TURBINE_TORQUE_SPEED_RAD_S^2))
end

# 팬: 잔차 (p_B − p_A − x² D² Δp_ref(q_r)) / Δp_max, w = (p_B − p_A) / ρ_A.
@inline function turbomachine_flow_and_work(fan::FanG, variables)
    speed_ratio, diameter, reference_flow, _, density_a = fan_similarity(fan, variables)
    pressure_rise = variables[3] - variables[1]
    curve = speed_ratio^2 * diameter^2 * fan_reference_pressure(fan, reference_flow)
    flow_equation = (pressure_rise - curve) / fan.maximum_pressure_Pa
    work = pressure_rise / density_a
    return flow_equation, work
end

# 팬: τ = D⁵ P_ref(q_r) ω √(ω² + ε²) / ω_ref³, ε = 0.1 ω_th (축 방향 부호 포함).
@inline function turbomachine_load_torque(fan::FanG, variables, gas_power)
    _, diameter, reference_flow, speed, _ = fan_similarity(fan, variables)
    smoothing = FAN_TORQUE_SMOOTHING_FACTOR * fan.speed_threshold_rad_s
    reference_power = fan_reference_power(fan, reference_flow)
    torque = diameter^5 * reference_power * speed * sqrt(speed^2 + smoothing^2) / fan.reference_speed_rad_s^3
    return fan.orientation * torque
end

# 용적형: (η_v, ρ_1, pr, 기체 일 w).
@inline function displacement_state(machine::PositiveDisplacementCompressorG, variables)
    gas = machine.gas
    pressure_a = variables[1]
    pressure_ratio = variables[3] / pressure_a
    inlet_temperature = variables[13]
    inlet_density = gas_density(gas, inlet_temperature, pressure_a)
    coefficient = machine.volumetric_coefficient
    if machine.isentropic
        # 부피비 v_1 / v_2 = pr T_1 / T_2, T_2는 B 포트로 나가는 정압 온도 (T_outB).
        volumetric_efficiency = 1 + coefficient - coefficient * pressure_ratio * inlet_temperature / variables[12]
        work = turbomachine_isentropic_work(machine, variables) / machine.isentropic_efficiency
        return volumetric_efficiency, inlet_density, pressure_ratio, work
    end
    exponent = machine.polytropic_exponent
    volumetric_efficiency = 1 + coefficient - coefficient * pressure_ratio^(1 / exponent)
    mass_flow = variables[7]
    outlet_temperature = inlet_temperature * pressure_ratio^((exponent - 1) / exponent)
    inlet_velocity = mass_flow / (machine.area_a_m2 * inlet_density)
    outlet_velocity = mass_flow / (machine.area_b_m2 * gas_density(gas, outlet_temperature, variables[3]))
    work = gas_enthalpy(gas, outlet_temperature) - gas_enthalpy(gas, inlet_temperature) +
           (outlet_velocity^2 - inlet_velocity^2) / 2
    return volumetric_efficiency, inlet_density, pressure_ratio, work
end

# 용적형: 잔차 (ṁ − ρ_1 η_v V ω / (2π)) / (ρ_1 V × 1 rev/s).
@inline function turbomachine_flow_and_work(machine::PositiveDisplacementCompressorG, variables)
    volumetric_efficiency, inlet_density, _, work = displacement_state(machine, variables)
    speed = variables[5] - variables[6]
    swept_flow = inlet_density * machine.displacement_m3_rev
    flow_equation = (variables[7] - swept_flow * volumetric_efficiency * speed / (2pi)) / swept_flow
    return flow_equation, work
end

@inline function turbomachine_load_torque(machine::PositiveDisplacementCompressorG, variables, gas_power)
    volumetric_efficiency, inlet_density, pressure_ratio, work = displacement_state(machine, variables)
    displacement = machine.displacement_m3_rev
    if machine.isentropic
        return inlet_density * volumetric_efficiency * displacement * work / (2pi * machine.mechanical_efficiency)
    end
    exponent = machine.polytropic_exponent
    shaft_work = exponent / (exponent - 1) * volumetric_efficiency * variables[1] * displacement *
                 (pressure_ratio^((exponent - 1) / exponent) - 1)
    return shaft_work / (2pi * machine.mechanical_efficiency)
end
