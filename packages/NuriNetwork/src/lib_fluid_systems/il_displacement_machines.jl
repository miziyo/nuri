# 등온 액체 고정 용량 펌프와 모터 (Simscape Fluids Fixed-Displacement Pump (IL), Fixed-Displacement Motor (IL)).
# 식은 MathWorks 문서를 따른다 (원본 .ssc는 암호화). 포트 순서는 (A, B, R, C)다.
# 포트로 들어가는 질량 유량과 R로 들어가는 토크 (R에서 C로 흐르는 토크)가 양이다.
# 상태와 내부 미지수가 없다: ṁ와 τ는 p_A, p_B, ω_R, ω_C와 입력의 명시 함수다.

const DISPLACEMENT_MACHINE_LOSS_MODELS = (:analytical, :tabulated_efficiency, :tabulated_loss, :input_efficiency,
    :input_loss)

# 펌프와 모터가 같이 쓰는 손실 자료다. 표는 (압력 차 i, 각속도 j) 순서다.
struct DisplacementMachineLosses
    model::Symbol
    leakage_coefficient_m3_Pa_s::Float64
    no_load_torque_N_m::Float64
    friction_pressure_coefficient_m3::Float64
    friction_speed_scale_rad_s::Float64
    pressure_table_Pa::Vector{Float64}
    speed_table_rad_s::Vector{Float64}
    volumetric_table::Matrix{Float64}
    mechanical_table::Matrix{Float64}
    volumetric_efficiency_limits::Tuple{Float64, Float64}
    mechanical_efficiency_limits::Tuple{Float64, Float64}
    pressure_threshold_Pa::Float64
    speed_threshold_rad_s::Float64
end

function displacement_machine_table(table, name, rows, columns)
    table = Matrix{Float64}(table)
    if size(table) != (rows, columns)
        throw(ArgumentError("$name must be a $(rows)×$(columns) matrix (pressure rows, speed columns)"))
    end
    if any(value -> !isfinite(value), table)
        throw(ArgumentError("$name must be finite"))
    end
    return table
end

function displacement_machine_grid(values, name)
    values = Float64.(collect(values))
    if length(values) < 2
        throw(ArgumentError("$name needs at least two values"))
    end
    if any(value -> !isfinite(value), values)
        throw(ArgumentError("$name must be finite"))
    end
    if values[1] <= 0
        throw(ArgumentError("$name must be positive (the block mirrors the first quadrant)"))
    end
    if any(diff(values) .<= 0)
        throw(ArgumentError("$name must be strictly increasing"))
    end
    return values
end

function displacement_machine_limits(limits, name)
    lower, upper = Float64(limits[1]), Float64(limits[2])
    if lower <= 0 || upper <= lower || upper > 1
        throw(ArgumentError("$name must satisfy 0 < minimum < maximum ≤ 1"))
    end
    return (lower, upper)
end

# is_pump: 해석 모델 누설 계수와 마찰 공칭값이 펌프와 모터에서 다르다.
function displacement_machine_losses(is_pump, displacement_m3_rad, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, pressure_table_Pa, speed_table_rad_s,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa, speed_threshold_rad_s)
    model = liquid_choice(loss_model, :loss_model, DISPLACEMENT_MACHINE_LOSS_MODELS)
    leakage = 0.0
    friction_coefficient = 0.0
    no_load = 0.0
    speed_scale = 1.0
    pressures = [1.0, 2.0]
    speeds = [1.0, 2.0]
    volumetric = zeros(2, 2)
    mechanical = zeros(2, 2)
    if model === :analytical
        nominal_speed_rad_s = positive_liquid_parameter(nominal_speed_rad_s, :nominal_speed_rad_s)
        nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
        eta_v = liquid_parameter(volumetric_efficiency, :volumetric_efficiency)
        eta_m = liquid_parameter(mechanical_efficiency, :mechanical_efficiency)
        if eta_v <= 0 || eta_v > 1
            throw(ArgumentError("volumetric_efficiency must be in (0, 1]"))
        end
        if eta_m <= 0 || eta_m > 1
            throw(ArgumentError("mechanical_efficiency must be in (0, 1]"))
        end
        no_load = liquid_parameter(no_load_torque_N_m, :no_load_torque_N_m)
        if no_load < 0
            throw(ArgumentError("no_load_torque_N_m must be nonnegative"))
        end
        # 펌프: K = D ω_nom (1 − η_v)/Δp_nom, τ_fr,nom = (1 − η_m)/η_m D Δp_nom.
        # 모터: K = D ω_nom (1/η_v − 1)/Δp_nom, τ_fr,nom = (1 − η_m) D Δp_nom.
        leakage_loss = is_pump ? 1 - eta_v : 1 / eta_v - 1
        leakage = displacement_m3_rad * nominal_speed_rad_s * leakage_loss / nominal_pressure_Pa
        friction_loss = is_pump ? (1 - eta_m) / eta_m : 1 - eta_m
        nominal_friction = friction_loss * displacement_m3_rad * nominal_pressure_Pa
        if nominal_friction < no_load
            throw(ArgumentError("no_load_torque_N_m must not exceed the nominal friction torque $nominal_friction N·m"))
        end
        friction_coefficient = (nominal_friction - no_load) / nominal_pressure_Pa
        speed_scale = 5e-5 * nominal_speed_rad_s / 4
    end
    if model === :tabulated_efficiency || model === :tabulated_loss
        pressures = displacement_machine_grid(pressure_table_Pa, :pressure_table_Pa)
        speeds = displacement_machine_grid(speed_table_rad_s, :speed_table_rad_s)
        rows, columns = length(pressures), length(speeds)
        if model === :tabulated_efficiency
            volumetric = displacement_machine_table(volumetric_efficiency_table, :volumetric_efficiency_table, rows, columns)
            mechanical = displacement_machine_table(mechanical_efficiency_table, :mechanical_efficiency_table, rows, columns)
            if any(volumetric .<= 0) || any(volumetric .> 1)
                throw(ArgumentError("volumetric_efficiency_table values must be in (0, 1]"))
            end
            if any(mechanical .<= 0) || any(mechanical .> 1)
                throw(ArgumentError("mechanical_efficiency_table values must be in (0, 1]"))
            end
        else
            volumetric = displacement_machine_table(volumetric_loss_table_m3_s, :volumetric_loss_table_m3_s, rows, columns)
            mechanical = displacement_machine_table(mechanical_loss_table_N_m, :mechanical_loss_table_N_m, rows, columns)
            if any(volumetric .< 0)
                throw(ArgumentError("volumetric_loss_table_m3_s must be nonnegative"))
            end
            if any(mechanical .< 0)
                throw(ArgumentError("mechanical_loss_table_N_m must be nonnegative"))
            end
        end
    end
    volumetric_limits = displacement_machine_limits(volumetric_efficiency_limits, :volumetric_efficiency_limits)
    mechanical_limits = displacement_machine_limits(mechanical_efficiency_limits, :mechanical_efficiency_limits)
    pressure_threshold_Pa = positive_liquid_parameter(pressure_threshold_Pa, :pressure_threshold_Pa)
    speed_threshold_rad_s = positive_liquid_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
    return DisplacementMachineLosses(model, leakage, no_load, friction_coefficient, speed_scale, pressures, speeds,
        volumetric, mechanical, volumetric_limits, mechanical_limits, pressure_threshold_Pa, speed_threshold_rad_s)
end

# 표 축 위치: x (실수 또는 이중수)를 끝값으로 자르고 (가장 가까운 값 연장) 구간 k와 비율 s를 돌려준다.
@inline function displacement_table_position(grid, x)
    if x <= grid[1]
        return 1, zero(x)
    elseif x >= grid[end]
        return length(grid) - 1, zero(x) + 1
    end
    k = 1
    while x >= grid[k + 1]
        k += 1
    end
    return k, (x - grid[k]) / (grid[k + 1] - grid[k])
end

"""
    displacement_table_lookup(pressures, speeds, table, pressure, speed)

표 (압력 차 행, 각속도 열)의 이중 선형 보간이다. 축 밖은 가장 가까운 값으로 연장한다.
인수 pressure, speed는 0 이상인 실수 또는 이중수다.
"""
@inline function displacement_table_lookup(pressures, speeds, table, pressure, speed)
    row, pressure_fraction = displacement_table_position(pressures, pressure)
    column, speed_fraction = displacement_table_position(speeds, speed)
    # 두 압력 행에서 각속도 방향으로 보간한 뒤 압력 방향으로 보간한다.
    lower = table[row, column] + (table[row, column + 1] - table[row, column]) * speed_fraction
    upper = table[row + 1, column] + (table[row + 1, column + 1] - table[row + 1, column]) * speed_fraction
    return lower + (upper - lower) * pressure_fraction
end

# 누설 표는 Δp에 홀함수로, 각속도에 짝함수로 4사분면에 펼친다 (첫 사분면만 주면 거울상).
# |Δp| < Δp_1이면 −Δp_1과 Δp_1 사이의 직선이다.
@inline function displacement_leakage_lookup(losses, pressure_difference, speed)
    pressures = losses.pressure_table_Pa
    magnitude = abs(pressure_difference)
    value = displacement_table_lookup(pressures, losses.speed_table_rad_s, losses.volumetric_table,
        magnitude, abs(speed))
    if magnitude < pressures[1]
        return value * pressure_difference / pressures[1]
    end
    return pressure_difference < 0 ? -value : value
end

# 마찰 손실 표는 Δp에 짝함수로, 각속도에 홀함수로 펼친다 (Simscape 대조로 확인).
# |ω| < ω_1이면 −ω_1과 ω_1 사이의 직선이다.
@inline function displacement_friction_lookup(losses, pressure_difference, speed)
    speeds = losses.speed_table_rad_s
    magnitude = abs(speed)
    value = displacement_table_lookup(losses.pressure_table_Pa, speeds, losses.mechanical_table,
        abs(pressure_difference), magnitude)
    if magnitude < speeds[1]
        return value * speed / speeds[1]
    end
    return speed < 0 ? -value : value
end

# 효율 표는 Δp와 각속도 모두에 짝함수로 펼친다.
@inline function displacement_even_lookup(losses, table, pressure_difference, speed)
    return displacement_table_lookup(losses.pressure_table_Pa, losses.speed_table_rad_s, table,
        abs(pressure_difference), abs(speed))
end

# 효율을 (최소, 최대) 범위로 자른다. 잘린 쪽의 편미분은 0이다.
@inline function clamp_efficiency(value, limits)
    if value < limits[1]
        return zero(value) + limits[1]
    elseif value > limits[2]
        return zero(value) + limits[2]
    end
    return value
end

"""
    displacement_machine_flows(losses, is_pump, displacement_m3_rad, density, pressure_difference, speed, u1, u2, displacement_ratio=1.0)

질량 유량 ṁ (A에서 B로) [kg/s]와 축 토크 τ [N·m]를 돌려준다. 펌프는 Δp = p_B − p_A이고 τ는 축이 받는 토크,
모터는 Δp = p_A − p_B이고 τ는 축에 내는 토크다. u1, u2는 입력 (효율 EV, EM 또는 손실 LV [m³/s], LM [N·m])이다.

- 이상값: ṁ_i = ρ̄ D ω, τ_i = D Δp. 펌프 ṁ = ṁ_i − ṁ_leak, τ = τ_i + τ_fr. 모터 ṁ = ṁ_i + ṁ_leak, τ = τ_i − τ_fr.
- 해석: ṁ_leak = K ρ̄ Δp, τ_fr = (τ₀ + k|Δp D/D_nom|) tanh(4ω/(5e-5 ω_nom)). 고정 용량에서 D/D_nom은 1이다.
- 효율 (표 또는 입력): α = tanh(4Δp/Δp_th) tanh(4ω/ω_th), a = (1 + α)/2, b = (1 − α)/2, e = 1 − η_v, f = 1 − η_m.
  펌프: ṁ_leak = a e ṁ_i − b e ṁ, τ_fr = a f τ − b f τ_i를 풀면 ṁ_leak = e α ṁ_i/(1 − e b), τ_fr = f α τ_i/(1 − f a).
  모터: ṁ_leak = a e ṁ − b e ṁ_i, τ_fr = a f τ_i − b f τ를 풀면 ṁ_leak = e α ṁ_i/(1 − e a), τ_fr = f α τ_i/(1 − f b).
- 손실 표: ṁ_leak = ρ̄ q(Δp, ω), τ_fr = τ_loss(Δp, ω) tanh(4ω/ω_th). q는 Δp에 홀함수, τ_loss는 ω에 홀함수로 펼친다.
- 입력 손실: ṁ_leak = ρ̄ q_LV tanh(4Δp/Δp_th), τ_fr = τ_LM tanh(4ω/ω_th).
"""
@inline function displacement_machine_flows(losses::DisplacementMachineLosses, is_pump, displacement_m3_rad, density,
        pressure_difference, speed, u1, u2, displacement_ratio=1.0)
    ideal_flow = density * displacement_m3_rad * speed
    ideal_torque = displacement_m3_rad * pressure_difference
    model = losses.model
    if model === :analytical
        leakage = losses.leakage_coefficient_m3_Pa_s * density * pressure_difference
        friction = (losses.no_load_torque_N_m + losses.friction_pressure_coefficient_m3 * abs(pressure_difference * displacement_ratio)) *
            tanh(speed / losses.friction_speed_scale_rad_s)
    elseif model === :tabulated_loss
        leakage = density * displacement_leakage_lookup(losses, pressure_difference, speed)
        friction = displacement_friction_lookup(losses, pressure_difference, speed) *
            tanh(4 * speed / losses.speed_threshold_rad_s)
    elseif model === :input_loss
        leakage = density * u1 * tanh(4 * pressure_difference / losses.pressure_threshold_Pa)
        friction = u2 * tanh(4 * speed / losses.speed_threshold_rad_s)
    else
        if model === :tabulated_efficiency
            volumetric = displacement_even_lookup(losses, losses.volumetric_table, pressure_difference, speed)
            mechanical = displacement_even_lookup(losses, losses.mechanical_table, pressure_difference, speed)
        else
            volumetric = zero(pressure_difference) + u1
            mechanical = zero(pressure_difference) + u2
        end
        # e = 1 − η_v, f = 1 − η_m (효율은 최소·최대값으로 자른다).
        volumetric_loss = 1 - clamp_efficiency(volumetric, losses.volumetric_efficiency_limits)
        mechanical_loss = 1 - clamp_efficiency(mechanical, losses.mechanical_efficiency_limits)
        # α: 펌프 모드 +1, 모터 모드 −1. a = (1 + α)/2, b = (1 − α)/2.
        alpha = tanh(4 * pressure_difference / losses.pressure_threshold_Pa) *
            tanh(4 * speed / losses.speed_threshold_rad_s)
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

"""
    FixedDisplacementMachineIL

`FixedDisplacementPumpIL` (P = true)와 `FixedDisplacementMotorIL` (P = false)의 공통 타입이다.
"""
struct FixedDisplacementMachineIL{P} <: Component
    displacement_m3_rad::Float64
    losses::DisplacementMachineLosses
    fluid::IsothermalLiquidFluid
end

function fixed_displacement_machine(is_pump, displacement_m3_rad, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, pressure_table_Pa, speed_table_rad_s,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa, speed_threshold_rad_s)
    displacement_m3_rad = positive_liquid_parameter(displacement_m3_rad, :displacement_m3_rad)
    losses = displacement_machine_losses(is_pump, displacement_m3_rad, loss_model, nominal_speed_rad_s,
        nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, pressure_table_Pa,
        speed_table_rad_s, volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s,
        mechanical_loss_table_N_m, volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa,
        speed_threshold_rad_s)
    return FixedDisplacementMachineIL{is_pump}(displacement_m3_rad, losses, DEFAULT_ISOTHERMAL_LIQUID)
end

const RPM_TO_RAD_S = 2π / 60
const DEFAULT_MACHINE_DISPLACEMENT_M3_RAD = 30e-6 / (2π)
const DEFAULT_MACHINE_PRESSURE_TABLE_PA = [1e5, 1e6, 2e6]
const DEFAULT_MACHINE_SPEED_TABLE_RAD_S = [250, 500, 1000, 2000, 3000, 4000] .* RPM_TO_RAD_S
const DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE = [0.816 0.908 0.954 0.977 0.981 0.984; 0.325 0.663 0.831 0.916 0.925 0.946;
    0.137 0.568 0.78 0.892 0.893 0.91]
const DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE = [0.996 0.996 0.996 0.996 0.996 0.996;
    0.988 0.989 0.989 0.989 0.989 0.99; 0.981 0.981 0.982 0.982 0.983 0.984]
const DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S = 1e-3 .* [0.023 0.023 0.023 0.023 0.0285 0.032;
    0.0844 0.0842 0.0845 0.084 0.1125 0.108; 0.1079 0.108 0.11 0.108 0.1605 0.18]
const DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M = [0.002 0.002 0.002 0.002 0.002 0.002;
    0.0607 0.0556 0.0556 0.0556 0.0556 0.0505; 0.1937 0.1937 0.1833 0.1833 0.1729 0.1626]

function FixedDisplacementMachineIL{true}(; displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        loss_model=:analytical, nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=10e6,
        volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0,
        pressure_table_Pa=DEFAULT_MACHINE_PRESSURE_TABLE_PA, speed_table_rad_s=DEFAULT_MACHINE_SPEED_TABLE_RAD_S,
        volumetric_efficiency_table=DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE,
        mechanical_efficiency_table=DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE,
        volumetric_loss_table_m3_s=DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S,
        mechanical_loss_table_N_m=DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M, volumetric_efficiency_limits=(1e-3, 1.0),
        mechanical_efficiency_limits=(1e-3, 1.0), pressure_threshold_Pa=1e3, speed_threshold_rad_s=100 * RPM_TO_RAD_S)
    return fixed_displacement_machine(true, displacement_m3_rad, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, pressure_table_Pa, speed_table_rad_s,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa, speed_threshold_rad_s)
end

function FixedDisplacementMachineIL{false}(; displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        loss_model=:analytical, nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=10e6,
        volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0,
        pressure_table_Pa=DEFAULT_MACHINE_PRESSURE_TABLE_PA, speed_table_rad_s=DEFAULT_MACHINE_SPEED_TABLE_RAD_S,
        volumetric_efficiency_table=DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE,
        mechanical_efficiency_table=DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE,
        volumetric_loss_table_m3_s=DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S,
        mechanical_loss_table_N_m=DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M, volumetric_efficiency_limits=(1e-3, 1.0),
        mechanical_efficiency_limits=(1e-3, 1.0), pressure_threshold_Pa=1e3, speed_threshold_rad_s=100 * RPM_TO_RAD_S)
    return fixed_displacement_machine(false, displacement_m3_rad, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m, pressure_table_Pa, speed_table_rad_s,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits, mechanical_efficiency_limits, pressure_threshold_Pa, speed_threshold_rad_s)
end

"""
    FixedDisplacementPumpIL(; displacement_m3_rad=30e-6/(2π), loss_model=:analytical, nominal_speed_rad_s=1800 rpm,
        nominal_pressure_Pa=10e6, volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0,
        pressure_table_Pa=[1e5, 1e6, 2e6], speed_table_rad_s=[250, …, 4000] rpm, volumetric_efficiency_table,
        mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        volumetric_efficiency_limits=(1e-3, 1), mechanical_efficiency_limits=(1e-3, 1), pressure_threshold_Pa=1e3,
        speed_threshold_rad_s=100 rpm)

고정 용량 펌프다. 포트는 (A, B, R, C)이고 Δp = p_B − p_A, ω = ω_R − ω_C, ρ̄ = (ρ(p_A) + ρ(p_B))/2다.
ṁ_A = −ṁ_B = ṁ, R에서 C로 흐르는 토크는 τ다 (축이 받는 토크). 식은 `displacement_machine_flows`에 있다.
`loss_model`은 `:analytical`, `:tabulated_efficiency`, `:tabulated_loss`, `:input_efficiency` (입력 EV, EM),
`:input_loss` (입력 LV [m³/s], LM [N·m])다. 표 축은 양수만 받고 4사분면으로 거울상 확장한다 (문서에 없는 추정).
고장 (fault)과 운전 범위 경고는 없다.
"""
const FixedDisplacementPumpIL = FixedDisplacementMachineIL{true}

"""
    FixedDisplacementMotorIL(; 매개변수는 `FixedDisplacementPumpIL`과 같다)

고정 용량 모터다. 포트는 (A, B, R, C)이고 Δp = p_A − p_B, ω = ω_R − ω_C다. ṁ_A = −ṁ_B = ṁ이고
축에 내는 토크 τ는 R에서 C로 흐르는 토크 −τ다. 해석 모델의 K와 τ_fr,nom은 모터 식을 쓴다.
기본 표는 펌프 기본 표를 그대로 쓴다.
"""
const FixedDisplacementMotorIL = FixedDisplacementMachineIL{false}

function with_domain_parameters(component::FixedDisplacementMachineIL{P}, port_parameters) where {P}
    return FixedDisplacementMachineIL{P}(component.displacement_m3_rad, component.losses, port_parameters[1])
end

port_domains(::FixedDisplacementMachineIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalRotational,
    MechanicalRotational)
is_linear(::FixedDisplacementMachineIL) = false
function component_inputs(component::FixedDisplacementMachineIL)
    model = component.losses.model
    if model === :input_efficiency || model === :input_loss
        return 2
    end
    return 0
end

@inline function evaluate!(residual, jacobian, component::FixedDisplacementMachineIL{P}, view, point, mode) where {P}
    return evaluate_machine!(residual, jacobian, component, view, point, component.displacement_m3_rad, 1.0)
end

@inline function evaluate_machine!(residual, jacobian, component::FixedDisplacementMachineIL{P}, view, point,
        displacement, displacement_ratio) where {P}
    fluid = component.fluid
    pressure_a, pressure_b, speed_r, speed_c = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4)))
    density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    pressure_difference = P ? pressure_b - pressure_a : pressure_a - pressure_b
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 2
        u1 = input(point, view, 1)
        u2 = input(point, view, 2)
    end
    mass_flow, torque = displacement_machine_flows(component.losses, P, displacement, density,
        pressure_difference, speed_r - speed_c, u1, u2, displacement_ratio)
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
