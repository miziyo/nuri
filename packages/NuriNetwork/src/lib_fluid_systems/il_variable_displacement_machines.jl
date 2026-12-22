# 등온 액체 가변 용량 펌프와 모터 (Simscape Fluids Variable-Displacement Pump (IL), Variable-Displacement Motor (IL)).
# 식은 MathWorks 문서를 따른다 (원본 .ssc는 암호화). 포트 순서는 (A, B, R, C)이고 입력 1은 용량 D [m³/rad]다.
# 손실 입력 방식이면 입력 2, 3이 (EV, EM) 또는 (LV, LM)이다. 고정 용량 기계 (`il_displacement_machines.jl`)의
# 손실 자료, 표 위치, 효율 자르기를 다시 쓴다.

# 3차원 표 (압력 차 i, 각속도 j, 용량 k)를 검사한다.
function variable_displacement_table(table, name, sizes)
    table = Array{Float64, 3}(table)
    if size(table) != sizes
        throw(ArgumentError("$name must be a $(sizes[1])×$(sizes[2])×$(sizes[3]) array (pressure, speed, displacement)"))
    end
    if any(value -> !isfinite(value), table)
        throw(ArgumentError("$name must be finite"))
    end
    return table
end

# 용량 축은 음수도 받는다. 길이 2 이상, 유한, 엄격히 증가해야 한다.
function variable_displacement_grid(values, name)
    values = Float64.(collect(values))
    if length(values) < 2
        throw(ArgumentError("$name needs at least two values"))
    end
    if any(value -> !isfinite(value), values)
        throw(ArgumentError("$name must be finite"))
    end
    if any(diff(values) .<= 0)
        throw(ArgumentError("$name must be strictly increasing"))
    end
    return values
end

"""
    VariableDisplacementMachineIL

`VariableDisplacementPumpIL` (P = true)와 `VariableDisplacementMotorIL` (P = false)의 공통 타입이다.
"""
struct VariableDisplacementMachineIL{P} <: Component
    nominal_displacement_m3_rad::Float64
    displacement_threshold_m3_rad::Float64
    losses::DisplacementMachineLosses
    displacement_table_m3_rad::Vector{Float64}
    volumetric_table::Array{Float64, 3}
    mechanical_table::Array{Float64, 3}
    fluid::IsothermalLiquidFluid
end

const DEFAULT_VARIABLE_DISPLACEMENT_TABLE_M3_RAD = [-30e-6, -19e-6, 19e-6, 30e-6] ./ (2π)

# 고정 용량 기본 표 (3×6)를 용량 4쪽으로 늘린다.
variable_default_table(table) = repeat(table, 1, 1, 4)

function variable_displacement_machine(is_pump, nominal_displacement_m3_rad, displacement_threshold_m3_rad,
        loss_model, nominal_speed_rad_s, nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency,
        no_load_torque_N_m, pressure_table_Pa, speed_table_rad_s, displacement_table_m3_rad,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s,
        mechanical_loss_table_N_m, volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa,
        speed_threshold_rad_s)
    nominal_displacement_m3_rad = positive_liquid_parameter(nominal_displacement_m3_rad, :nominal_displacement_m3_rad)
    displacement_threshold_m3_rad = positive_liquid_parameter(displacement_threshold_m3_rad,
        :displacement_threshold_m3_rad)
    model = liquid_choice(loss_model, :loss_model, DISPLACEMENT_MACHINE_LOSS_MODELS)
    tabulated = model === :tabulated_efficiency || model === :tabulated_loss
    # 해석·입력 방식의 상수는 공칭 용량으로 고정 기계와 같게 구한다. 표 방식은 아래에서 3차원 표를 따로 읽는다.
    scalar_model = tabulated ? :input_loss : model
    scalar = displacement_machine_losses(is_pump, nominal_displacement_m3_rad, scalar_model, nominal_speed_rad_s,
        nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, nothing, nothing, nothing,
        nothing, nothing, nothing, volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa,
        speed_threshold_rad_s)
    pressures = scalar.pressure_table_Pa
    speeds = scalar.speed_table_rad_s
    displacements = [-1.0, 1.0]
    volumetric = zeros(2, 2, 2)
    mechanical = zeros(2, 2, 2)
    if tabulated
        pressures = displacement_machine_grid(pressure_table_Pa, :pressure_table_Pa)
        speeds = displacement_machine_grid(speed_table_rad_s, :speed_table_rad_s)
        displacements = variable_displacement_grid(displacement_table_m3_rad, :displacement_table_m3_rad)
        sizes = (length(pressures), length(speeds), length(displacements))
        if model === :tabulated_efficiency
            volumetric = variable_displacement_table(volumetric_efficiency_table, :volumetric_efficiency_table, sizes)
            mechanical = variable_displacement_table(mechanical_efficiency_table, :mechanical_efficiency_table, sizes)
            if any(volumetric .<= 0) || any(volumetric .> 1)
                throw(ArgumentError("volumetric_efficiency_table values must be in (0, 1]"))
            end
            if any(mechanical .<= 0) || any(mechanical .> 1)
                throw(ArgumentError("mechanical_efficiency_table values must be in (0, 1]"))
            end
        else
            volumetric = variable_displacement_table(volumetric_loss_table_m3_s, :volumetric_loss_table_m3_s, sizes)
            mechanical = variable_displacement_table(mechanical_loss_table_N_m, :mechanical_loss_table_N_m, sizes)
            if any(volumetric .< 0)
                throw(ArgumentError("volumetric_loss_table_m3_s must be nonnegative"))
            end
            if any(mechanical .< 0)
                throw(ArgumentError("mechanical_loss_table_N_m must be nonnegative"))
            end
        end
    end
    losses = DisplacementMachineLosses(model, scalar.leakage_coefficient_m3_Pa_s, scalar.no_load_torque_N_m,
        scalar.friction_pressure_coefficient_m3, scalar.friction_speed_scale_rad_s, pressures, speeds, zeros(2, 2),
        zeros(2, 2), scalar.volumetric_efficiency_limits, scalar.mechanical_efficiency_limits,
        scalar.pressure_threshold_Pa, scalar.speed_threshold_rad_s)
    return VariableDisplacementMachineIL{is_pump}(nominal_displacement_m3_rad, displacement_threshold_m3_rad, losses,
        displacements, volumetric, mechanical, DEFAULT_ISOTHERMAL_LIQUID)
end

function VariableDisplacementMachineIL{P}(; nominal_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        displacement_threshold_m3_rad=0.1e-6 / (2π), loss_model=:analytical, nominal_speed_rad_s=1800 * RPM_TO_RAD_S,
        nominal_pressure_Pa=10e6, volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0,
        pressure_table_Pa=DEFAULT_MACHINE_PRESSURE_TABLE_PA, speed_table_rad_s=DEFAULT_MACHINE_SPEED_TABLE_RAD_S,
        displacement_table_m3_rad=DEFAULT_VARIABLE_DISPLACEMENT_TABLE_M3_RAD,
        volumetric_efficiency_table=variable_default_table(DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE),
        mechanical_efficiency_table=variable_default_table(DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE),
        volumetric_loss_table_m3_s=variable_default_table(DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S),
        mechanical_loss_table_N_m=variable_default_table(DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M),
        volumetric_efficiency_limits=(1e-3, 1.0), mechanical_efficiency_limits=(1e-3, 1.0), pressure_threshold_Pa=1e3,
        speed_threshold_rad_s=100 * RPM_TO_RAD_S) where {P}
    return variable_displacement_machine(P, nominal_displacement_m3_rad, displacement_threshold_m3_rad, loss_model,
        nominal_speed_rad_s, nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m,
        pressure_table_Pa, speed_table_rad_s, displacement_table_m3_rad, volumetric_efficiency_table,
        mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m, volumetric_efficiency_limits,
        mechanical_efficiency_limits, pressure_threshold_Pa, speed_threshold_rad_s)
end

"""
    VariableDisplacementPumpIL(; nominal_displacement_m3_rad=30e-6/(2π), displacement_threshold_m3_rad=0.1e-6/(2π),
        loss_model=:analytical, nominal_speed_rad_s=1800 rpm, nominal_pressure_Pa=10e6, volumetric_efficiency=0.92,
        mechanical_efficiency=0.88, no_load_torque_N_m=0, pressure_table_Pa=[1e5, 1e6, 2e6],
        speed_table_rad_s=[250, …, 4000] rpm, displacement_table_m3_rad=[−30, −19, 19, 30] cm³/rev,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits=(1e-3, 1), mechanical_efficiency_limits=(1e-3, 1), pressure_threshold_Pa=1e3,
        speed_threshold_rad_s=100 rpm)

가변 용량 펌프다. 포트는 (A, B, R, C), 입력 1은 용량 D [m³/rad]다. Δp = p_B − p_A, ω = ω_R − ω_C,
ρ̄ = (ρ(p_A) + ρ(p_B))/2이고 ṁ_A = −ṁ_B = ṁ, R에서 C로 흐르는 토크는 τ다.
- 이상값: ṁ_i = ρ̄ D ω, τ_i = D Δp. ṁ = ṁ_i − ṁ_leak, τ = τ_i + τ_fr.
- 해석: ṁ_leak = K ρ̄ Δp, K = D_nom ω_nom (1 − η_v)/Δp_nom,
  τ_fr = (τ₀ + k |Δp D/D_nom|) tanh(4ω/(5e-5 ω_nom)), k = (τ_fr,nom − τ₀)/Δp_nom, τ_fr,nom = (1 − η_m)/η_m D_nom Δp_nom.
- 효율 (표 η(Δp, ω, D) 또는 입력 EV, EM): α = tanh(4Δp/Δp_th) tanh(4ω/ω_th) tanh(4D/D_th),
  ṁ_leak = e α ṁ_i/(1 − e (1 − α)/2), τ_fr = f α τ_i/(1 − f (1 + α)/2), e = 1 − η_v, f = 1 − η_m.
- 손실 표: ṁ_leak = ρ̄ q(Δp, ω, D), τ_fr = τ_loss(Δp, ω, D) (고정 용량과 달리 tanh가 없다).
- 입력 손실 (LV, LM): ṁ_leak = ρ̄ q_LV tanh(4Δp/Δp_th), τ_fr = τ_LM tanh(4ω/ω_th).
표는 Δp, ω 축이 양수이고 고정 용량 기계와 같이 펼친다 (누설은 Δp에 홀함수, 마찰 손실은 ω에 홀함수, 효율은 짝함수).
D 축은 부호를 그대로 쓰고 끝값을 연장한다. 표 확장은 Simscape 대조로 확인했다 (V1 1e-12).
"""
const VariableDisplacementPumpIL = VariableDisplacementMachineIL{true}

"""
    VariableDisplacementMotorIL(; 매개변수는 `VariableDisplacementPumpIL`과 같다)

가변 용량 모터다. Δp = p_A − p_B이고 ṁ = ṁ_i + ṁ_leak, 축에 내는 토크 τ = τ_i − τ_fr다 (R에서 C로 흐르는 토크 −τ).
해석 방식은 K = D_nom ω_nom (1/η_v − 1)/Δp_nom, τ_fr,nom = (1 − η_m) D_nom Δp_nom이다.
효율 방식은 ṁ_leak = e α ṁ_i/(1 − e (1 + α)/2), τ_fr = f α τ_i/(1 − f (1 − α)/2)다.
"""
const VariableDisplacementMotorIL = VariableDisplacementMachineIL{false}

function with_domain_parameters(component::VariableDisplacementMachineIL{P}, port_parameters) where {P}
    return VariableDisplacementMachineIL{P}(component.nominal_displacement_m3_rad,
        component.displacement_threshold_m3_rad, component.losses, component.displacement_table_m3_rad,
        component.volumetric_table, component.mechanical_table, port_parameters[1])
end

port_domains(::VariableDisplacementMachineIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalRotational,
    MechanicalRotational)
is_linear(::VariableDisplacementMachineIL) = false
function component_inputs(component::VariableDisplacementMachineIL)
    model = component.losses.model
    if model === :input_efficiency || model === :input_loss
        return 3
    end
    return 1
end

# 3차원 표: |Δp|, |ω|로 두 용량 쪽을 이중 선형 보간한 뒤 D 방향으로 보간한다.
@inline function variable_table_lookup(component, table, pressure_size, speed_size, displacement)
    losses = component.losses
    k, fraction = displacement_table_position(component.displacement_table_m3_rad, displacement)
    lower = displacement_table_lookup(losses.pressure_table_Pa, losses.speed_table_rad_s, view(table, :, :, k),
        pressure_size, speed_size)
    upper = displacement_table_lookup(losses.pressure_table_Pa, losses.speed_table_rad_s, view(table, :, :, k + 1),
        pressure_size, speed_size)
    return lower + (upper - lower) * fraction
end

# 홀함수 확장: |x| < x₁이면 −x₁과 x₁ 사이의 직선이다.
@inline function odd_extension(value, x, first_grid_value)
    if abs(x) < first_grid_value
        return value * x / first_grid_value
    end
    return x < 0 ? -value : value
end

"""
    variable_displacement_flows(component, is_pump, density, pressure_difference, speed, displacement, u1, u2,
        leakage_scale=1)

가변 용량 기계의 질량 유량 ṁ (A에서 B로) [kg/s]와 토크 τ [N·m]다. 식은 `VariableDisplacementPumpIL`에 있다.
leakage_scale은 해석 누설에 곱하는 배율이다 (등온 액체 1, 열액체 μ_nom/μ̄).
"""
@inline function variable_displacement_flows(component::VariableDisplacementMachineIL, is_pump, density,
        pressure_difference, speed, displacement, u1, u2, leakage_scale=1)
    losses = component.losses
    ideal_flow = density * displacement * speed
    ideal_torque = displacement * pressure_difference
    model = losses.model
    if model === :analytical
        leakage = losses.leakage_coefficient_m3_Pa_s * density * pressure_difference * leakage_scale
        # 마찰은 |Δp D/D_nom|에 비례한다.
        load = abs(pressure_difference * displacement / component.nominal_displacement_m3_rad)
        friction = (losses.no_load_torque_N_m + losses.friction_pressure_coefficient_m3 * load) *
            tanh(speed / losses.friction_speed_scale_rad_s)
    elseif model === :tabulated_loss
        pressure_size = abs(pressure_difference)
        speed_size = abs(speed)
        flow_loss = variable_table_lookup(component, component.volumetric_table, pressure_size, speed_size, displacement)
        torque_loss = variable_table_lookup(component, component.mechanical_table, pressure_size, speed_size,
            displacement)
        leakage = density * odd_extension(flow_loss, pressure_difference, losses.pressure_table_Pa[1])
        friction = odd_extension(torque_loss, speed, losses.speed_table_rad_s[1])
    elseif model === :input_loss
        leakage = density * u1 * tanh(4 * pressure_difference / losses.pressure_threshold_Pa)
        friction = u2 * tanh(4 * speed / losses.speed_threshold_rad_s)
    else
        if model === :tabulated_efficiency
            pressure_size = abs(pressure_difference)
            speed_size = abs(speed)
            volumetric = variable_table_lookup(component, component.volumetric_table, pressure_size, speed_size,
                displacement)
            mechanical = variable_table_lookup(component, component.mechanical_table, pressure_size, speed_size,
                displacement)
        else
            volumetric = zero(pressure_difference) + u1
            mechanical = zero(pressure_difference) + u2
        end
        volumetric_loss = 1 - clamp_efficiency(volumetric, losses.volumetric_efficiency_limits)
        mechanical_loss = 1 - clamp_efficiency(mechanical, losses.mechanical_efficiency_limits)
        # α: 펌프 모드 +1, 모터 모드 −1. 용량의 부호도 곱한다.
        alpha = tanh(4 * pressure_difference / losses.pressure_threshold_Pa) *
            tanh(4 * speed / losses.speed_threshold_rad_s) *
            tanh(4 * displacement / component.displacement_threshold_m3_rad)
        forward_weight = (1 + alpha) / 2
        reverse_weight = (1 - alpha) / 2
        if is_pump
            leakage = volumetric_loss * alpha * ideal_flow / (1 - volumetric_loss * reverse_weight)
            friction = mechanical_loss * alpha * ideal_torque / (1 - mechanical_loss * forward_weight)
        else
            leakage = volumetric_loss * alpha * ideal_flow / (1 - volumetric_loss * forward_weight)
            friction = mechanical_loss * alpha * ideal_torque / (1 - mechanical_loss * reverse_weight)
        end
    end
    if is_pump
        return ideal_flow - leakage, ideal_torque + friction
    end
    return ideal_flow + leakage, ideal_torque - friction
end

@inline function evaluate!(residual, jacobian, component::VariableDisplacementMachineIL{P}, view, point, mode) where {P}
    fluid = component.fluid
    pressure_a, pressure_b, speed_r, speed_c = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4)))
    density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    pressure_difference = P ? pressure_b - pressure_a : pressure_a - pressure_b
    displacement = input(point, view, 1)
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 3
        u1 = input(point, view, 2)
        u2 = input(point, view, 3)
    end
    mass_flow, torque = variable_displacement_flows(component, P, density, pressure_difference, speed_r - speed_c,
        displacement, u1, u2)
    # 펌프는 축 토크를 받고 (R로 +τ), 모터는 축에 토크를 낸다 (R로 −τ).
    shaft_flow = P ? torque : -torque
    flows = (mass_flow, -mass_flow, shaft_flow, -shaft_flow)
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    for k in 1:4
        row = nodes[k]
        if row == 0
            continue
        end
        residual[row] += flows[k].value
        for n in 1:4
            add_jacobian!(jacobian, row, nodes[n], flows[k].partials[n])
        end
    end
    return nothing
end
