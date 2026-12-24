# 작업 507: 열교환기 인터페이스 (G)와 비소산 열교환기 인터페이스 (G).
# 원본은 보호된 .sscp라 PC Simscape 블랙박스 탐침 (2026-12-23)으로 식을 맞췄다 (docs/tasks/507-heat-exchanger-fundamentals.md).
#
# 두 블록은 같은 틀이다. 부피 V의 기체 노드 I (상태 p_I, T_I)와 포트 A, B, 열 포트 H가 있다.
# - 질량·에너지: dM/dt = ṁ_A + ṁ_B, dU/dt = Φ_A + Φ_B + Q_H (`gas_chamber_rates`).
# - 압력 손실은 반씩 나눠 각 포트의 자기 유량에 건다: p_X − p_I = Δp(ṁ_X) / 2 (밀도 ρ_I).
#   `PipeG`의 속도 변화 항 δv⁺ ṁ / S는 없다 (탐침: 난류 Δp가 마찰만으로 1e-9까지 맞는다).
# - 포트 대류는 `gas_port_convection`, 안쪽 전엔탈피 ht_I = h_I + (ṁ_X / (S ρ_I))² / 2.
# - 열 포트 온도는 매끈한 풍상 입구 온도다: T_H = s T_A + (1 − s) T_B, s = (1 + tanh(3 ṁ_A / ṁ_th)) / 2.
#   Q_H는 H에서 기체로 들어가는 열이다. 열교환기 열전달 블록 (E-NTU, 비소산)이 두 인터페이스의 H 사이에 열을 흘린다.
# 내부 미지수: 포트마다 (ṁ_X, Φ_X, T_out,X), 마지막에 Q_H. 막힘은 다루지 않는다 (탐침 Mach 0.006).

const HEAT_EXCHANGER_LOSS_SPECS = (:loss_coefficient, :haaland, :tabulated_darcy, :tabulated_euler)
const HEAT_EXCHANGER_HEAT_SPECS = (:constant, :gnielinski, :tabulated_colburn, :tabulated_nusselt)

"""
    HeatExchangerFlowModel

열교환기 인터페이스 (G, TL)의 압력 손실과 열전달 계수 모델이다 (`heat_exchanger_flow_model`로 만든다).
Re = |ṁ| D_h / (S μ), x = clamp((Re − Re_lam) / (Re_tur − Re_lam), 0, 1), w = 3x² − 2x³,
Δp = (1 − w) Δp_L + w Δp_T, q(c) = c ṁ |ṁ| / (2 ρ S²), ṁ_lam = Re_lam μ S / D_h.
- 손실 계수: Δp_L = K ṁ_lam ṁ / (2 ρ S²), Δp_T = q(K).
- Haaland: Δp_L = f_s μ (L + L_add) ṁ / (2 ρ S D_h²), Δp_T = q(f_H(Re) (L + L_add) / D_h),
  f_H = (−1.8 log₁₀(6.9 / Re + (ε / D_h / 3.7)^1.11))⁻².
- Darcy 표: Δp_L = f_s μ L ṁ / (2 ρ S D_h²), Δp_T = q(f(Re) L / D_h).
- Euler 표: Δp_L = Eu(Re_lam) ṁ_lam ṁ / (2 ρ S²), Δp_T = q(Eu(Re)).
열전달 계수 HC = Nu k̄ / D_ht, D_ht = 4 S L_heat / S_heat (상수 방식은 HC = h).
- Gnielinski: Nu = (1 − w) Nu_lam + w Nu_T(Re), Nu_T = (f/8)(Re − 1000) Pr / (1 + 12.7 √(f/8)(Pr^(2/3) − 1)),
  f는 상대 거칠기 1e-4의 Haaland 식이다 (탐침으로 찾은 숨은 상수).
- Colburn 표: Re* = √(Re² + 100), Nu = j(Re) Re* Pr^(1/3). Nusselt 표: Nu = Nu(Re, Pr) 쌍선형. 표 밖은 끝값.
표는 선형 보간이고 범위 밖은 끝 값이다.
"""
struct HeatExchangerFlowModel
    area_m2::Float64
    hydraulic_diameter_m::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    loss_spec::Symbol
    loss_coefficient::Float64
    length_m::Float64
    added_length_m::Float64
    roughness_term::Float64
    shape_factor::Float64
    friction_reynolds::Vector{Float64}
    friction_factors::Vector{Float64}
    euler_reynolds::Vector{Float64}
    euler_numbers::Vector{Float64}
    heat_spec::Symbol
    heat_coefficient_W_m2K::Float64
    heat_transfer_diameter_m::Float64
    laminar_nusselt::Float64
    colburn_reynolds::Vector{Float64}
    colburn_factors::Vector{Float64}
    nusselt_reynolds::Vector{Float64}
    nusselt_prandtl::Vector{Float64}
    nusselt_table::Matrix{Float64}
end

function heat_exchanger_increasing(values, name)
    vector = Float64.(collect(values))
    if length(vector) < 2 || any(<=(0), diff(vector))
        throw(ArgumentError("$name must have at least 2 strictly increasing values"))
    end
    return vector
end

"""
    heat_exchanger_flow_model(; keywords...)

`HeatExchangerFlowModel`을 만든다. 키워드와 기본값은 Simscape 열교환기 인터페이스 블록의 기본값이다.
"""
function heat_exchanger_flow_model(; area_m2=0.01, hydraulic_diameter_m=0.1, laminar_reynolds=2000,
        turbulent_reynolds=4000, loss_spec=:loss_coefficient, loss_coefficient=0.1, length_m=1, added_length_m=0.1,
        roughness_m=15e-6, shape_factor=64,
        friction_reynolds=[400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8],
        friction_factors=[0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214],
        euler_reynolds=[50, 500, 1000, 2000], euler_numbers=[4.4505, 0.6864, 0.4791, 0.3755],
        heat_spec=:constant, heat_coefficient_W_m2K=100, heat_transfer_area_m2=0.4, heat_transfer_length_m=1,
        laminar_nusselt=3.66, colburn_reynolds=[100, 150, 1000], colburn_factors=[0.019, 0.013, 0.002],
        nusselt_reynolds=[100, 150, 1000], nusselt_prandtl=[1, 10], nusselt_table=[3.72 4.21; 3.75 4.44; 4.21 7.15])
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = positive_liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    loss_spec = liquid_choice(loss_spec, :loss_spec, HEAT_EXCHANGER_LOSS_SPECS)
    heat_spec = liquid_choice(heat_spec, :heat_spec, HEAT_EXCHANGER_HEAT_SPECS)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    friction_reynolds = heat_exchanger_increasing(friction_reynolds, :friction_reynolds)
    euler_reynolds = heat_exchanger_increasing(euler_reynolds, :euler_reynolds)
    colburn_reynolds = heat_exchanger_increasing(colburn_reynolds, :colburn_reynolds)
    nusselt_reynolds = heat_exchanger_increasing(nusselt_reynolds, :nusselt_reynolds)
    nusselt_prandtl = heat_exchanger_increasing(nusselt_prandtl, :nusselt_prandtl)
    friction_factors = Float64.(collect(friction_factors))
    euler_numbers = Float64.(collect(euler_numbers))
    colburn_factors = Float64.(collect(colburn_factors))
    nusselt_table = heat_exchanger_table(nusselt_table, :nusselt_table)
    if length(friction_factors) != length(friction_reynolds) || length(euler_numbers) != length(euler_reynolds) ||
       length(colburn_factors) != length(colburn_reynolds)
        throw(ArgumentError("table values must match their Reynolds number vectors"))
    end
    if size(nusselt_table) != (length(nusselt_reynolds), length(nusselt_prandtl))
        throw(ArgumentError("nusselt_table must be length(nusselt_reynolds) × length(nusselt_prandtl)"))
    end
    heat_transfer_area_m2 = positive_liquid_parameter(heat_transfer_area_m2, :heat_transfer_area_m2)
    heat_transfer_length_m = positive_liquid_parameter(heat_transfer_length_m, :heat_transfer_length_m)
    heat_transfer_diameter_m = 4 * area_m2 * heat_transfer_length_m / heat_transfer_area_m2
    return HeatExchangerFlowModel(area_m2, hydraulic_diameter_m, laminar_reynolds, turbulent_reynolds, loss_spec,
        positive_liquid_parameter(loss_coefficient, :loss_coefficient), positive_liquid_parameter(length_m, :length_m),
        added_length_m, (roughness_m / hydraulic_diameter_m / 3.7)^1.11,
        positive_liquid_parameter(shape_factor, :shape_factor), friction_reynolds, friction_factors, euler_reynolds,
        euler_numbers, heat_spec, positive_liquid_parameter(heat_coefficient_W_m2K, :heat_coefficient_W_m2K),
        heat_transfer_diameter_m, positive_liquid_parameter(laminar_nusselt, :laminar_nusselt), colburn_reynolds,
        colburn_factors, nusselt_reynolds, nusselt_prandtl, nusselt_table)
end

# 1차원 표의 선형 보간 (값은 실수 또는 이중수). extrapolate가 참이면 끝 구간을 늘이고, 거짓이면 끝 값에 고정한다.
function heat_exchanger_interpolate(xs, ys, x; extrapolate=false)
    if !extrapolate
        if dual_value(x) <= first(xs)
            return zero(x) + first(ys)
        elseif dual_value(x) >= last(xs)
            return zero(x) + last(ys)
        end
    end
    i = clamp(searchsortedlast(xs, dual_value(x)), 1, length(xs) - 1)
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])
end

# Haaland 마찰 계수 f = (−1.8 log₁₀(6.9 / Re + r))⁻², r = (ε / D_h / 3.7)^1.11.
haaland_friction(reynolds, roughness_term) = (-1.8 * log(6.9 / reynolds + roughness_term) / log(10))^(-2)

# 층류·난류 섞음 무게 w = 3x² − 2x³, x = clamp((Re − Re_lam) / (Re_tur − Re_lam), 0, 1).
function heat_exchanger_blend(model::HeatExchangerFlowModel, reynolds)
    x = (reynolds - model.laminar_reynolds) / (model.turbulent_reynolds - model.laminar_reynolds)
    if dual_value(x) <= 0
        return zero(x)
    elseif dual_value(x) >= 1
        return zero(x) + 1
    end
    return 3 * x^2 - 2 * x^3
end

"""
    heat_exchanger_pressure_loss(model, mass_flow, density, viscosity)

유량 ṁ [kg/s]가 지나는 인터페이스 전체의 압력 손실 Δp [Pa] (ṁ에 홀함수)다. 인터페이스는 반쪽마다 Δp/2를 쓴다.
"""
function heat_exchanger_pressure_loss(model::HeatExchangerFlowModel, mass_flow, density, viscosity)
    area = model.area_m2
    diameter = model.hydraulic_diameter_m
    reynolds = abs(mass_flow) * diameter / (area * viscosity)
    laminar_flow = model.laminar_reynolds * viscosity * area / diameter
    dynamic_factor = mass_flow / (2 * density * area^2)
    weight = heat_exchanger_blend(model, reynolds)
    spec = model.loss_spec
    laminar_loss = zero(mass_flow * density * viscosity)
    turbulent_loss = zero(laminar_loss)
    if dual_value(weight) < 1
        if spec === :loss_coefficient
            laminar_loss = model.loss_coefficient * laminar_flow * dynamic_factor
        elseif spec === :haaland
            laminar_loss = model.shape_factor * viscosity * (model.length_m + model.added_length_m) * mass_flow /
                           (2 * density * area * diameter^2)
        elseif spec === :tabulated_darcy
            laminar_loss = model.shape_factor * viscosity * model.length_m * mass_flow / (2 * density * area * diameter^2)
        else
            euler = heat_exchanger_interpolate(model.euler_reynolds, model.euler_numbers, model.laminar_reynolds)
            laminar_loss = euler * laminar_flow * dynamic_factor
        end
    end
    if dual_value(weight) > 0
        if spec === :loss_coefficient
            coefficient = zero(reynolds) + model.loss_coefficient
        elseif spec === :haaland
            coefficient = haaland_friction(reynolds, model.roughness_term) * (model.length_m + model.added_length_m) /
                          diameter
        elseif spec === :tabulated_darcy
            coefficient = heat_exchanger_interpolate(model.friction_reynolds, model.friction_factors, reynolds) *
                          model.length_m / diameter
        else
            coefficient = heat_exchanger_interpolate(model.euler_reynolds, model.euler_numbers, reynolds)
        end
        turbulent_loss = coefficient * abs(mass_flow) * dynamic_factor
    end
    return (1 - weight) * laminar_loss + weight * turbulent_loss
end

"""
    heat_exchanger_heat_coefficient(model, mass_flow, viscosity, conductivity, prandtl)

열전달 계수 HC [W/(m²·K)]다. Re = |ṁ| D_h / (S μ̄), 물성은 열 포트 온도와 노드 온도의 평균 (μ̄, k̄, Pr̄)이다.
"""
function heat_exchanger_heat_coefficient(model::HeatExchangerFlowModel, mass_flow, viscosity, conductivity, prandtl)
    spec = model.heat_spec
    if spec === :constant
        return model.heat_coefficient_W_m2K
    end
    reynolds = abs(mass_flow) * model.hydraulic_diameter_m / (model.area_m2 * viscosity)
    if spec === :gnielinski
        weight = heat_exchanger_blend(model, reynolds)
        nusselt = model.laminar_nusselt
        if weight > 0
            friction = haaland_friction(reynolds, (1e-4 / 3.7)^1.11)
            turbulent = (friction / 8) * (reynolds - 1000) * prandtl /
                        (1 + 12.7 * sqrt(friction / 8) * (prandtl^(2 / 3) - 1))
            nusselt = (1 - weight) * model.laminar_nusselt + weight * turbulent
        end
    elseif spec === :tabulated_colburn
        # j는 Re로 찾고 (표 밖은 끝값), 곱하는 수만 Re* = √(Re² + 100)이다.
        smoothed = sqrt(reynolds^2 + 100)
        colburn = heat_exchanger_interpolate(model.colburn_reynolds, model.colburn_factors, reynolds)
        nusselt = colburn * smoothed * cbrt(prandtl)
    else
        nusselt = heat_exchanger_bilinear(model.nusselt_reynolds, model.nusselt_prandtl, model.nusselt_table, reynolds,
            prandtl)
    end
    return nusselt * conductivity / model.heat_transfer_diameter_m
end

"""
    SpecificDissipationFlowModel

비소산 열교환기 인터페이스의 압력 손실 모델이다. Δp = sign(ṁ) Δp_tab(|ṁ|) ρ_ref / ρ_in [Pa].
Δp_tab은 (ṁ, Δp) 표의 선형 보간이고 범위 밖은 끝 구간을 늘인다. ρ_ref = ρ(T_ref, p_ref),
ρ_in = s ρ(T_A, p_A) + (1 − s) ρ(T_B, p_B) (포트 절점 상태, s는 열 포트 온도와 같은 풍상 무게)다.
"""
struct SpecificDissipationFlowModel
    area_m2::Float64
    mass_flows_kg_s::Vector{Float64}
    pressure_drops_Pa::Vector{Float64}
    reference_temperature_K::Float64
    reference_pressure_Pa::Float64
end

"""
    specific_dissipation_flow_model(; area_m2=0.01, mass_flows_kg_s, pressure_drops_Pa, reference_temperature_K=293.15,
        reference_pressure_Pa=101325)

`SpecificDissipationFlowModel`을 만든다. 기본 표는 Simscape 기본값 (ṁ 0.3~2.5 kg/s, Δp 3~50 kPa)이다.
"""
function specific_dissipation_flow_model(; area_m2=0.01, mass_flows_kg_s=[0.3, 0.5, 1, 1.5, 2, 2.5],
        pressure_drops_Pa=[3, 5, 10, 25, 35, 50] .* 1e3, reference_temperature_K=293.15, reference_pressure_Pa=101325)
    mass_flows = heat_exchanger_increasing(mass_flows_kg_s, :mass_flows_kg_s)
    drops = Float64.(collect(pressure_drops_Pa))
    if length(drops) != length(mass_flows)
        throw(ArgumentError("pressure_drops_Pa must match mass_flows_kg_s"))
    end
    if first(mass_flows) < 0
        throw(ArgumentError("mass_flows_kg_s must be nonnegative"))
    end
    return SpecificDissipationFlowModel(positive_liquid_parameter(area_m2, :area_m2), mass_flows, drops,
        positive_liquid_parameter(reference_temperature_K, :reference_temperature_K),
        positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa))
end

# 부호 있는 표 압력 손실 sign(ṁ) Δp_tab(|ṁ|) [Pa] (밀도 보정 전).
function specific_dissipation_table_loss(model::SpecificDissipationFlowModel, mass_flow)
    magnitude = heat_exchanger_interpolate(model.mass_flows_kg_s, model.pressure_drops_Pa, abs(mass_flow);
        extrapolate=true)
    return dual_value(mass_flow) >= 0 ? magnitude : -magnitude
end

# 매끈한 풍상 무게 s = (1 + tanh(3 ṁ / ṁ_th)) / 2.
heat_exchanger_upwind_weight(mass_flow, threshold) = (1 + tanh(3 * mass_flow / threshold)) / 2

"""
    GasHeatExchangerInterface

열교환기 인터페이스 (G) (`HeatExchangerInterfaceG`, F = `HeatExchangerFlowModel`)와
비소산 열교환기 인터페이스 (G) (`SpecificDissipationHeatExchangerInterfaceG`, F = `SpecificDissipationFlowModel`)다.
포트 (A, A 에너지, B, B 에너지, H 열). 출력: 열교환기는 (C = ṁ_A c̄_p [W/K], HC [W/(m²·K)]),
비소산은 (CP = c̄_p / 1000 [kJ/(kg·K)], M = ṁ_A [kg/s])다. 식은 파일 머리말을 본다.
"""
struct GasHeatExchangerInterface{F} <: Component
    flow::F
    volume_m3::Float64
    threshold_kg_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    gas::GasProperties{PerfectGas}
end

"""
    HeatExchangerInterfaceG(; volume_m3=0.01, threshold_kg_s=1e-4, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, flow_keywords...)

열교환기 인터페이스 (G)다. `flow_keywords`는 `heat_exchanger_flow_model`의 키워드 (면적, 수력 직경, 손실·열전달 방식)다.
"""
function HeatExchangerInterfaceG(; volume_m3=0.01, threshold_kg_s=1e-4, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, flow_keywords...)
    return GasHeatExchangerInterface(heat_exchanger_flow_model(; flow_keywords...),
        positive_liquid_parameter(volume_m3, :volume_m3), positive_liquid_parameter(threshold_kg_s, :threshold_kg_s),
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_GAS)
end

"""
    SpecificDissipationHeatExchangerInterfaceG(; volume_m3=0.01, threshold_kg_s=1e-6, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, flow_keywords...)

비소산 열교환기 인터페이스 (G)다. `flow_keywords`는 `specific_dissipation_flow_model`의 키워드다.
"""
function SpecificDissipationHeatExchangerInterfaceG(; volume_m3=0.01, threshold_kg_s=1e-6, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, flow_keywords...)
    return GasHeatExchangerInterface(specific_dissipation_flow_model(; flow_keywords...),
        positive_liquid_parameter(volume_m3, :volume_m3), positive_liquid_parameter(threshold_kg_s, :threshold_kg_s),
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_GAS)
end

with_domain_parameters(component::GasHeatExchangerInterface, port_parameters) =
    GasHeatExchangerInterface(component.flow, component.volume_m3, component.threshold_kg_s,
        component.initial_pressure_Pa, component.initial_temperature_K, port_parameters[1])

port_domains(::GasHeatExchangerInterface) = (GAS_TWO_PORTS..., Thermal)
port_node_suffixes(::GasHeatExchangerInterface) = (GAS_TWO_PORT_SUFFIXES..., "")
component_states(::GasHeatExchangerInterface) = 2
component_internals(::GasHeatExchangerInterface) = 7
component_outputs(::GasHeatExchangerInterface) = 2
has_state_dependent_coefficients(::GasHeatExchangerInterface) = true
is_linear(::GasHeatExchangerInterface) = false

initial_states(component::GasHeatExchangerInterface) = [component.initial_pressure_Pa, component.initial_temperature_K]

function initial_internals(component::GasHeatExchangerInterface)
    temperature = component.initial_temperature_K
    return [0.0, 0.0, temperature, 0.0, 0.0, temperature, 0.0]
end

function limit_newton_step!(component::GasHeatExchangerInterface, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, port_node(view, 5), TL_NEWTON_TEMPERATURE_STEP_K)
    for offset in (3, 6)
        clip_newton_step!(step, view.internals[offset], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::GasHeatExchangerInterface, view, p, step)

포트 유량의 Newton 걸음을 |ṁ − s Δṁ| ≤ max(2 ρ_I a_I S, 2|ṁ|)로 줄이는 비율 s다 (`PipeG`와 같은 까닭).
"""
@inline function newton_step_scale(component::GasHeatExchangerInterface, view, p, step)
    gas = component.gas
    pressure = state(p, view, 1)
    temperature = state(p, view, 2)
    choked_flow = gas_density(gas, temperature, pressure) * gas_sound_speed(gas, temperature) *
                  component.flow.area_m2
    scale = 1.0
    for column in (view.internals[1], view.internals[4])
        mass_flow = p.z[column]
        flow_step = step[column]
        limit = max(2 * choked_flow, 2 * abs(mass_flow))
        next_flow = mass_flow - flow_step
        if abs(next_flow) > limit
            target = next_flow > 0 ? limit : -limit
            scale = min(scale, (mass_flow - target) / flow_step)
        end
    end
    return scale
end

# 반쪽 압력 손실 Δp(ṁ_X) / 2. variables는 (p_A, T_A, p_B, T_B, T_H, 내부 7개)의 이중수다.
function gas_interface_half_loss(component::GasHeatExchangerInterface{HeatExchangerFlowModel}, mass_flow, density,
        variables)
    viscosity = gas_dynamic_viscosity(component.gas)
    return heat_exchanger_pressure_loss(component.flow, mass_flow, density, viscosity) / 2
end

function gas_interface_half_loss(component::GasHeatExchangerInterface{SpecificDissipationFlowModel}, mass_flow,
        density, variables)
    gas = component.gas
    model = component.flow
    weight = heat_exchanger_upwind_weight(variables[6], component.threshold_kg_s)
    inlet_density = weight * gas_density(gas, variables[2], variables[1]) +
                    (1 - weight) * gas_density(gas, variables[4], variables[3])
    reference_density = gas_density(gas, model.reference_temperature_K, model.reference_pressure_Pa)
    return specific_dissipation_table_loss(model, mass_flow) * reference_density / inlet_density / 2
end

@inline function evaluate!(residual, jacobian, component::GasHeatExchangerInterface, view, point, mode)
    gas = component.gas
    area = heat_exchanger_port_area(component.flow)
    columns = gas_local_columns(view, Val(5), Val(7))
    variables = seed_duals(gas_local_values(point, view, Val(5), Val(7)))
    pressure_I = state(point, view, 1)
    temperature_I = state(point, view, 2)
    density_I = gas_density(gas, temperature_I, pressure_I)
    enthalpy_I = gas_enthalpy(gas, temperature_I)
    density = zero(variables[1]) + density_I

    # 포트 A (k = 1)와 B (k = 2): 운동량, 대류 에너지, 나가는 온도.
    function port_rows(k)
        node_pressure = variables[2k - 1]
        node_temperature = variables[2k]
        mass_flow = variables[3k + 3]
        energy_flow = variables[3k + 4]
        outlet_temperature = variables[3k + 5]
        add_dual_port_flow!(residual, jacobian, view, 2k - 1, columns, mass_flow)
        add_dual_port_flow!(residual, jacobian, view, 2k, columns, energy_flow)
        momentum = node_pressure - pressure_I - gas_interface_half_loss(component, mass_flow, density, variables)
        inner_total_enthalpy = enthalpy_I + (mass_flow / (area * density_I))^2 / 2
        energy, outlet = gas_port_convection(gas, area, node_pressure, node_temperature, mass_flow, energy_flow,
            outlet_temperature, inner_total_enthalpy)
        return momentum, energy, outlet
    end
    momentum_a, energy_a, outlet_a = port_rows(1)
    momentum_b, energy_b, outlet_b = port_rows(2)
    # 열 포트: Q_H는 H에서 기체로 들어간다. T_H = s T_A + (1 − s) T_B.
    heat_flow = variables[12]
    add_dual_port_flow!(residual, jacobian, view, 5, columns, heat_flow)
    weight = heat_exchanger_upwind_weight(variables[6], component.threshold_kg_s)
    heat_port = variables[5] - (weight * variables[2] + (1 - weight) * variables[4])
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (momentum_a, energy_a, outlet_a, momentum_b, energy_b, outlet_b, heat_port))
    return nothing
end

@inline function state_derivatives!(dx, component::GasHeatExchangerInterface, view, point, mode)
    mass_inflow = internal(point, view, 1) + internal(point, view, 4)
    energy_inflow = internal(point, view, 2) + internal(point, view, 5) + internal(point, view, 7)
    pressure_rate, temperature_rate = gas_chamber_rates(component.gas, component.volume_m3, state(point, view, 1),
        state(point, view, 2), mass_inflow, energy_inflow)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

@inline function component_outputs!(y, component::GasHeatExchangerInterface{HeatExchangerFlowModel}, view, point,
        mode)
    gas = component.gas
    mass_flow = internal(point, view, 1)
    viscosity = gas_dynamic_viscosity(gas)
    conductivity = gas_conductivity(gas)
    specific_heat = gas_specific_heat(gas)
    y[view.outputs[1]] = mass_flow * specific_heat
    y[view.outputs[2]] = heat_exchanger_heat_coefficient(component.flow, mass_flow, viscosity, conductivity,
        specific_heat * viscosity / conductivity)
    return nothing
end

@inline function component_outputs!(y, component::GasHeatExchangerInterface{SpecificDissipationFlowModel}, view,
        point, mode)
    y[view.outputs[1]] = gas_specific_heat(component.gas) / 1000
    y[view.outputs[2]] = internal(point, view, 1)
    return nothing
end
