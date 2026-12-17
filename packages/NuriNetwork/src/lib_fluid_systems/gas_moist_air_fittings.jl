# 작업 500c: 기체와 습공기 이음 (Elbow (G), Elbow (MA), Local Resistance (MA)).
# 손실 식은 액체 이음과 같고 층류 경계는 Δp_lam = (p_A + p_B)/2 · (1 − B_lam)이다. 이음은 단열이다 (Φ_A + Φ_B = 0).

function check_laminar_pressure_ratio(ratio)
    ratio = positive_liquid_parameter(ratio, :laminar_pressure_ratio)
    if ratio >= 1
        throw(ArgumentError("laminar_pressure_ratio must be less than 1"))
    end
    return ratio
end

# 기체·습공기 이음의 유량 법칙 잔차 ṁ − S √(2ρ̄/K) Δp/(Δp² + Δp_lam²)^(1/4) [kg/s].
@inline function compressible_fitting_flow_law(pressure_a, pressure_b, mass_flow, mean_density, area_m2, loss,
        laminar_pressure_ratio)
    laminar_drop = (pressure_a + pressure_b) / 2 * (1 - laminar_pressure_ratio)
    return mass_flow - fitting_mass_flow(pressure_a - pressure_b, mean_density, area_m2, loss, laminar_drop)
end

"""
    ElbowG(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_pressure_ratio=0.999)

기체 엘보 (Simscape Elbow (G)). S = π d²/4, K는 `ElbowIL`과 같다 (부드러움 30 f_T C_angle, 꺾임 Crane 표).
ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_lam²)^(1/4), Δp_lam = (p_A + p_B)/2 · (1 − B_lam).
ρ̄ = (ρ(T_outA, p_A) + ρ(T_outB, p_B))/2는 두 포트의 나가는 온도의 밀도 평균이다 (`FlowResistanceG`와 같다).
에너지는 보존된다: Φ_A + Φ_B = 0. 포트 면적은 S다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, (5) T_outA, (6) T_outB.
검사: d > 0, 0 < θ ≤ 90, 0 < B_lam < 1.
"""
struct ElbowG <: Component
    area_m2::Float64
    loss_coefficient::Float64
    laminar_pressure_ratio::Float64
    gas::GasProperties{PerfectGas}
end

function ElbowG(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_pressure_ratio=0.999)
    elbow_type = liquid_choice(elbow_type, :elbow_type, (:smooth, :miter))
    diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
    angle_deg = check_liquid_angle(angle_deg, :angle_deg, 90)
    laminar_pressure_ratio = check_laminar_pressure_ratio(laminar_pressure_ratio)
    return ElbowG(π * diameter_m^2 / 4, elbow_loss_coefficient(elbow_type, diameter_m, angle_deg),
        laminar_pressure_ratio, DEFAULT_GAS)
end

function with_domain_parameters(component::ElbowG, port_parameters)
    return ElbowG(component.area_m2, component.loss_coefficient, component.laminar_pressure_ratio, port_parameters[1])
end

port_domains(::ElbowG) = GAS_TWO_PORTS
port_node_suffixes(::ElbowG) = GAS_TWO_PORT_SUFFIXES
component_internals(::ElbowG) = 6
limit_newton_step!(component::ElbowG, view, p, step) = limit_gas_two_port_step!(step, component.gas, view)
is_linear(::ElbowG) = false
initial_internals(component::ElbowG) = gas_two_port_start(component.gas)

@inline function evaluate!(residual, jacobian, component::ElbowG, view, point, mode)
    gas = component.gas
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(6))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(6)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mean_density = (gas_density(gas, variables[9], pressure_a) + gas_density(gas, variables[10], pressure_b)) / 2
    # 식 1: 유량 법칙. 식 2: Φ_A + Φ_B = 0. 식 3~6: 두 포트의 대류.
    flow_equation = compressible_fitting_flow_law(pressure_a, pressure_b, variables[5], mean_density,
        component.area_m2, component.loss_coefficient, component.laminar_pressure_ratio)
    balance_equation = variables[6] + variables[7]
    energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_m2, component.area_m2,
        variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b, outlet_a, outlet_b))
    return nothing
end

# 습공기 절점 (p, T, x_w)의 밀도 ρ = p/(R(x_w) T).
@inline moist_air_node_density(air, pressure, temperature, humidity) =
    pressure / (moist_air_gas_constant(air, humidity) * temperature)

"""
    ElbowMA(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_pressure_ratio=0.999)

습공기 엘보 (Simscape Elbow (MA)). 손실 식은 `ElbowG`와 같다.
ρ̄ = (ρ_A + ρ_B)/2, ρ = p/(R(x_w) T)는 절점 값이다 (`FlowResistanceMA`와 같다).
질량, 수증기, 에너지는 보존된다. 포트 면적은 S = π d²/4다.
내부 미지수: (1) ṁ, (2) Φ, (3) ṁ_w, (4) ht_I, (5) x_w,I.
"""
struct ElbowMA <: Component
    area_m2::Float64
    loss_coefficient::Float64
    laminar_pressure_ratio::Float64
    air::MoistAirProperties
end

function ElbowMA(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_pressure_ratio=0.999)
    elbow = ElbowG(; elbow_type, diameter_m, angle_deg, laminar_pressure_ratio)
    return ElbowMA(elbow.area_m2, elbow.loss_coefficient, elbow.laminar_pressure_ratio, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::ElbowMA, port_parameters)
    return ElbowMA(component.area_m2, component.loss_coefficient, component.laminar_pressure_ratio, port_parameters[1])
end

"""
    LocalResistanceMA(; loss_spec=:constant, forward_loss_coefficient=1, reverse_loss_coefficient=1,
        reynolds_table=(-500, …, 2000), loss_table=(0.65, …, 0.2), area_m2=1e-3, laminar_pressure_ratio=0.999)

습공기 국부 저항 (Simscape Local Resistance (MA)). ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_lam²)^(1/4).
- `:constant`: K = K_BA + (K_AB − K_BA)/2 · (tanh(3Δp/Δp_lam) + 1).
- `:tabulated`: K = K(Re) (선형 보간, 표 밖은 끝값), Re = ṁ D_h/(S μ̄)는 흐름 방향의 부호를 가진다.
  D_h = √(4S/π), μ̄는 두 절점 점성 계수의 평균이다.
ρ̄는 `ElbowMA`와 같다. 내부 미지수도 같다.
검사: S, K_AB, K_BA > 0, 0 < B_lam < 1; 표는 순증가 Re, 양의 K.
"""
struct LocalResistanceMA <: Component
    tabulated::Bool
    forward_loss_coefficient::Float64
    reverse_loss_coefficient::Float64
    reynolds_table::Vector{Float64}
    loss_table::Vector{Float64}
    area_m2::Float64
    laminar_pressure_ratio::Float64
    air::MoistAirProperties
end

function LocalResistanceMA(; loss_spec=:constant, forward_loss_coefficient=1, reverse_loss_coefficient=1,
        reynolds_table=(-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        loss_table=(0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        area_m2=1e-3, laminar_pressure_ratio=0.999)
    law = LocalResistanceIL(; loss_spec, forward_loss_coefficient, reverse_loss_coefficient, reynolds_table,
        loss_table, area_m2)
    laminar_pressure_ratio = check_laminar_pressure_ratio(laminar_pressure_ratio)
    return LocalResistanceMA(law.tabulated, law.forward_loss_coefficient, law.reverse_loss_coefficient,
        law.reynolds_table, law.loss_table, law.area_m2, laminar_pressure_ratio, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::LocalResistanceMA, port_parameters)
    return LocalResistanceMA(component.tabulated, component.forward_loss_coefficient,
        component.reverse_loss_coefficient, component.reynolds_table, component.loss_table, component.area_m2,
        component.laminar_pressure_ratio, port_parameters[1])
end

const MoistAirFitting = Union{ElbowMA, LocalResistanceMA}

port_domains(::MoistAirFitting) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::MoistAirFitting) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(::MoistAirFitting) = 5
limit_newton_step!(component::MoistAirFitting, view, p, step) = limit_moist_air_two_port_step!(step, component.air, view)
is_linear(::MoistAirFitting) = false
initial_internals(component::MoistAirFitting) = moist_air_two_port_start(component.air)

@inline function evaluate!(residual, jacobian, component::MoistAirFitting, view, point, mode)
    air = component.air
    add_moist_air_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(5))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(5)))
    # 식 1: 유량 법칙. 식 2~5: 두 포트의 대류 (ht_I, x_w,I 공유).
    flow_equation = moist_air_fitting_flow_law(component, air, variables)
    energy_a, vapor_a, energy_b, vapor_b = moist_air_two_port_convection(air, component.area_m2, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, energy_a, vapor_a, energy_b, vapor_b))
    return nothing
end

@inline function moist_air_mean_density(air, variables)
    density_a = moist_air_node_density(air, variables[1], variables[2], variables[3])
    density_b = moist_air_node_density(air, variables[4], variables[5], variables[6])
    return (density_a + density_b) / 2
end

function moist_air_fitting_flow_law(component::ElbowMA, air, variables)
    return compressible_fitting_flow_law(variables[1], variables[4], variables[7], moist_air_mean_density(air, variables),
        component.area_m2, component.loss_coefficient, component.laminar_pressure_ratio)
end

function moist_air_fitting_flow_law(component::LocalResistanceMA, air, variables)
    pressure_a = variables[1]
    pressure_b = variables[4]
    mass_flow = variables[7]
    if component.tabulated
        viscosity_a = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s,
            variables[2], variables[3])
        viscosity_b = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s,
            variables[5], variables[6])
        area_m2 = component.area_m2
        reynolds = mass_flow * sqrt(4 * area_m2 / π) / (area_m2 * (viscosity_a + viscosity_b) / 2)
        loss = fitting_table_lookup(component.reynolds_table, component.loss_table, reynolds)
    else
        forward = component.forward_loss_coefficient
        reverse = component.reverse_loss_coefficient
        laminar_drop = (pressure_a + pressure_b) / 2 * (1 - component.laminar_pressure_ratio)
        loss = reverse + (forward - reverse) / 2 * (tanh(3 * (pressure_a - pressure_b) / laminar_drop) + 1)
    end
    return compressible_fitting_flow_law(pressure_a, pressure_b, mass_flow, moist_air_mean_density(air, variables),
        component.area_m2, loss, component.laminar_pressure_ratio)
end
