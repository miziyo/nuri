# Simscape Fluids Hydraulics (SH) Pumps and Motors 10종 (고정·가변 용량 펌프와 모터, 압력 보상 펌프, 원심 펌프,
# 제트 펌프, 사판, 포트판 가변 오리피스, 각 센서). 원본은 .sscp라 식은 PC Simscape 탐침에서 찾았다
# (docs/reports/505i-sh-pumps-motors-probe.md). 유압 분야라 압력은 계기 압력, 흐름량은 부피 유량 [m³/s]이다.
# 밀도와 점성은 연결 묶음의 유압 유체 (`CustomHydraulicFluid`) 상수다. 축 포트는 S 하나이고 기준은 접지 (0)다.

const SH_LITER_PER_MINUTE = 1e-3 / 60
const SH_RPM = 2π / 60
const SH_CM3_PER_REV = 1e-6 / (2π)

"""
    sh_sign(x)

SH 블록의 부호 함수 s(x): x ≥ 0이면 +1, 아니면 −1이다.
"""
@inline sh_sign(x) = x < 0 ? -1.0 : 1.0

# 이중수 x에서 표 함수의 값과 기울기로 이중수 값을 만든다 (표 함수는 실수만 받는다).
@inline function sh_curve_dual(curve, x::LocalDual)
    value, slope = curve_value_slope(curve, x.value)
    return value + slope * (x - x.value)
end

@inline sh_curve_dual(curve, x::Real) = curve_value(curve, x)

# 1-D 표 함수를 만든다. interpolation: :linear 또는 :smooth (수정 Akima), extrapolation: :linear 또는 :nearest.
function sh_table_curve(breakpoints, values, interpolation, extrapolation, name)
    interpolation = liquid_choice(interpolation, Symbol(name, :_interpolation), (:linear, :smooth))
    extrapolation = liquid_choice(extrapolation, Symbol(name, :_extrapolation), (:linear, :nearest))
    if interpolation === :smooth
        return SmoothCurve(breakpoints, values; extrapolation=extrapolation)
    end
    return TabulatedCurve(breakpoints, values; extrapolation=extrapolation)
end

# 효율 문턱 (펌프·모터 모드 매끈 함수)과 점성 배율에 쓰는 SH 용량 기계 손실 자료다.
struct SHMachineLosses
    model::Symbol
    nominal_displacement_m3_rad::Float64
    leakage_coefficient_m3_Pa_s::Float64
    nominal_viscosity_product::Float64
    no_load_torque_N_m::Float64
    torque_pressure_coefficient::Float64
    friction_speed_scale_rad_s::Float64
    pressure_table_Pa::Vector{Float64}
    speed_table_rad_s::Vector{Float64}
    displacement_table_m3_rad::Vector{Float64}
    volumetric_table::Array{Float64, 3}
    mechanical_table::Array{Float64, 3}
    pressure_threshold_Pa::Float64
    speed_threshold_rad_s::Float64
    displacement_threshold_m3_rad::Float64
end

# 2차원 표 (압력 차, 각속도)는 용량 축 하나짜리 3차원 표로 둔다.
function sh_machine_table(table, name, sizes)
    array = Array{Float64}(table)
    if ndims(array) == 2
        array = reshape(array, size(array, 1), size(array, 2), 1)
    end
    if size(array) != sizes
        throw(ArgumentError("$name must have size $sizes (pressure, speed, displacement)"))
    end
    if any(value -> !isfinite(value), array)
        throw(ArgumentError("$name must be finite"))
    end
    return array
end

function sh_machine_losses(is_pump, nominal_displacement_m3_rad, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        nominal_viscosity_m2_s, nominal_density_kg_m3, volumetric_efficiency, no_load_torque_N_m,
        torque_pressure_coefficient, pressure_table_Pa, speed_table_rad_s, displacement_table_m3_rad,
        volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m,
        pressure_threshold_Pa, speed_threshold_rad_s, displacement_threshold_m3_rad)
    model = liquid_choice(loss_model, :loss_model, (:analytical, :tabulated_efficiency, :tabulated_loss))
    nominal_speed_rad_s = positive_liquid_parameter(nominal_speed_rad_s, :nominal_speed_rad_s)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_viscosity_m2_s = positive_liquid_parameter(nominal_viscosity_m2_s, :nominal_viscosity_m2_s)
    nominal_density_kg_m3 = positive_liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    volumetric_efficiency = positive_liquid_parameter(volumetric_efficiency, :volumetric_efficiency)
    if volumetric_efficiency > 1
        throw(ArgumentError("volumetric_efficiency must be in (0, 1]"))
    end
    no_load_torque_N_m = liquid_parameter(no_load_torque_N_m, :no_load_torque_N_m)
    torque_pressure_coefficient = liquid_parameter(torque_pressure_coefficient, :torque_pressure_coefficient)
    if no_load_torque_N_m < 0 || torque_pressure_coefficient < 0
        throw(ArgumentError("no_load_torque_N_m and torque_pressure_coefficient must not be negative"))
    end
    # 누설 계수 K = D_n ω_nom e/Δp_nom (점성 배율은 유체에서 따로 곱한다). 펌프 e = 1 − η_v, 모터 e = 1/η_v − 1.
    volumetric_loss = is_pump ? 1 - volumetric_efficiency : 1 / volumetric_efficiency - 1
    leakage = nominal_displacement_m3_rad * nominal_speed_rad_s * volumetric_loss / nominal_pressure_Pa
    pressures = displacement_machine_grid(pressure_table_Pa, :pressure_table_Pa)
    speeds = displacement_machine_grid(speed_table_rad_s, :speed_table_rad_s)
    displacements = displacement_table_m3_rad === nothing ? [0.0] : variable_displacement_grid(displacement_table_m3_rad,
        :displacement_table_m3_rad)
    sizes = (length(pressures), length(speeds), length(displacements))
    volumetric = zeros(sizes)
    mechanical = zeros(sizes)
    if model === :tabulated_efficiency
        volumetric = sh_machine_table(volumetric_efficiency_table, :volumetric_efficiency_table, sizes)
        mechanical = sh_machine_table(mechanical_efficiency_table, :mechanical_efficiency_table, sizes)
        if any(volumetric .<= 0) || any(volumetric .> 1) || any(mechanical .<= 0) || any(mechanical .> 1)
            throw(ArgumentError("efficiency table values must be in (0, 1]"))
        end
    elseif model === :tabulated_loss
        volumetric = sh_machine_table(volumetric_loss_table_m3_s, :volumetric_loss_table_m3_s, sizes)
        mechanical = sh_machine_table(mechanical_loss_table_N_m, :mechanical_loss_table_N_m, sizes)
        if any(volumetric .< 0) || any(mechanical .< 0)
            throw(ArgumentError("loss table values must not be negative"))
        end
    end
    pressure_threshold_Pa = positive_liquid_parameter(pressure_threshold_Pa, :pressure_threshold_Pa)
    speed_threshold_rad_s = positive_liquid_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
    return SHMachineLosses(model, nominal_displacement_m3_rad, leakage, nominal_density_kg_m3 * nominal_viscosity_m2_s,
        no_load_torque_N_m, torque_pressure_coefficient, 5e-5 * nominal_speed_rad_s / 4, pressures, speeds,
        displacements, volumetric, mechanical, pressure_threshold_Pa, speed_threshold_rad_s,
        displacement_threshold_m3_rad)
end

# 표 (|Δp|, |ω|, D)의 보간이다. 용량 축이 하나면 2차원 보간만 한다.
@inline function sh_machine_lookup(losses::SHMachineLosses, table, pressure_size, speed_size, displacement)
    pressures = losses.pressure_table_Pa
    speeds = losses.speed_table_rad_s
    if length(losses.displacement_table_m3_rad) == 1
        return displacement_table_lookup(pressures, speeds, view(table, :, :, 1), pressure_size, speed_size)
    end
    k, fraction = displacement_table_position(losses.displacement_table_m3_rad, displacement)
    lower = displacement_table_lookup(pressures, speeds, view(table, :, :, k), pressure_size, speed_size)
    upper = displacement_table_lookup(pressures, speeds, view(table, :, :, k + 1), pressure_size, speed_size)
    return lower + (upper - lower) * fraction
end

"""
    sh_machine_flows(losses, is_pump, displacement, raw_displacement, pressure_difference, speed, viscosity_ratio)

SH 용량 기계의 부피 유량 q와 토크 τ다. 펌프 q = Dω − q_leak, τ = DΔp + τ_fr (축이 받는 토크),
모터 q = Dω + q_leak, τ = DΔp − τ_fr (축에 내는 토크).

- 해석: q_leak = K Δp (ρ_nom ν_nom)/(ρν), τ_fr = (τ₀ + k_p |Δp D/D_n|) tanh(4ω/(5e-5 ω_nom)).
- 효율 표: IL과 같은 꼴, α = tanh(4Δp/Δp_th) tanh(4ω/ω_th) (가변은 tanh(4D₀/D_th)를 더 곱한다).
- 손실 표: q_leak은 Δp에 홀함수, τ_fr은 ω에 홀함수 (첫 절점 안쪽은 원점을 지나는 직선). tanh를 곱하지 않는다.
raw_displacement는 가변 용량의 D₀다 (고정 용량은 `nothing`).
"""
@inline function sh_machine_flows(losses::SHMachineLosses, is_pump, displacement, raw_displacement,
        pressure_difference, speed, viscosity_ratio)
    ideal_flow = displacement * speed
    ideal_torque = displacement * pressure_difference
    model = losses.model
    if model === :analytical
        leakage = losses.leakage_coefficient_m3_Pa_s * viscosity_ratio * pressure_difference
        load = abs(pressure_difference * displacement / losses.nominal_displacement_m3_rad)
        friction = (losses.no_load_torque_N_m + losses.torque_pressure_coefficient * load) *
            tanh(speed / losses.friction_speed_scale_rad_s)
    elseif model === :tabulated_loss
        pressure_size = abs(pressure_difference)
        speed_size = abs(speed)
        flow_loss = sh_machine_lookup(losses, losses.volumetric_table, pressure_size, speed_size, displacement)
        torque_loss = sh_machine_lookup(losses, losses.mechanical_table, pressure_size, speed_size, displacement)
        leakage = odd_extension(flow_loss, pressure_difference, losses.pressure_table_Pa[1])
        friction = odd_extension(torque_loss, speed, losses.speed_table_rad_s[1])
    else
        pressure_size = abs(pressure_difference)
        speed_size = abs(speed)
        volumetric = sh_machine_lookup(losses, losses.volumetric_table, pressure_size, speed_size, displacement)
        mechanical = sh_machine_lookup(losses, losses.mechanical_table, pressure_size, speed_size, displacement)
        volumetric_loss = 1 - volumetric
        mechanical_loss = 1 - mechanical
        # α: 펌프 모드 +1, 모터 모드 −1.
        alpha = tanh(4 * pressure_difference / losses.pressure_threshold_Pa) *
            tanh(4 * speed / losses.speed_threshold_rad_s)
        if raw_displacement !== nothing
            alpha = alpha * tanh(4 * raw_displacement / losses.displacement_threshold_m3_rad)
        end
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
    SHDisplacementLaw

가변 용량 기계의 제어 위치 C [m] → 용량 D [m³/rad] 관계다. s(x)는 `sh_sign`, D_th는 용량 문턱이다.

- `:stroke` (최대 용량과 행정): D₀ = clamp(C/C_max, −1, 1) √(D_max² − D_th²), D = s(D₀) √(D₀² + D_th²).
- `:table` (용량 표): D₀ = 표(C), D = clamp(s(D₀) √(D₀² + D_th²), −D_max, D_max).
C가 0을 지나면 D가 −D_th에서 +D_th로 뛴다 (Simscape와 같다).
"""
struct SHDisplacementLaw{C}
    model::Symbol
    maximum_m3_rad::Float64
    stroke_m::Float64
    threshold_m3_rad::Float64
    curve::C
end

function sh_displacement_law(model, maximum_m3_rad, stroke_m, threshold_m3_rad, control_table_m, displacement_table_m3_rad,
        interpolation, extrapolation)
    model = liquid_choice(model, :displacement_model, (:stroke, :table))
    maximum_m3_rad = positive_liquid_parameter(maximum_m3_rad, :maximum_displacement_m3_rad)
    stroke_m = positive_liquid_parameter(stroke_m, :maximum_stroke_m)
    threshold_m3_rad = positive_liquid_parameter(threshold_m3_rad, :displacement_threshold_m3_rad)
    if threshold_m3_rad >= maximum_m3_rad
        throw(ArgumentError("displacement_threshold_m3_rad must be smaller than the maximum displacement"))
    end
    curve = sh_table_curve(control_table_m, displacement_table_m3_rad, interpolation, extrapolation, :displacement)
    if model === :table
        if any(abs.(curve.values) .> maximum_m3_rad)
            throw(ArgumentError("displacement_table_m3_rad values must not exceed the maximum displacement"))
        end
    end
    return SHDisplacementLaw(model, maximum_m3_rad, stroke_m, threshold_m3_rad, curve)
end

"""
    sh_displacement(law, control_m)

제어 위치 C [m]에서 (D, D₀) [m³/rad]를 돌려준다. 식은 `SHDisplacementLaw`에 있다.
"""
function sh_displacement(law::SHDisplacementLaw, control_m)
    threshold = law.threshold_m3_rad
    if law.model === :stroke
        fraction = control_m / law.stroke_m
        if fraction > 1
            fraction = 1.0
        elseif fraction < -1
            fraction = -1.0
        end
        raw = fraction * sqrt(law.maximum_m3_rad^2 - threshold^2)
        return sh_sign(raw) * sqrt(raw^2 + threshold^2), raw
    end
    raw = curve_value(law.curve, control_m)
    displacement = sh_sign(raw) * sqrt(raw^2 + threshold^2)
    displacement = min(max(displacement, -law.maximum_m3_rad), law.maximum_m3_rad)
    return displacement, raw
end

"""
    HydraulicDisplacementMachine

SH 용량 기계의 공통 타입이다. P = true 펌프 (포트 P, T, S), false 모터 (포트 A, B, S).
V = true 가변 용량 (입력 1 = 제어 위치 C [m]), false 고정 용량.
"""
struct HydraulicDisplacementMachine{P, V, L} <: Component
    displacement_m3_rad::Float64
    law::L
    losses::SHMachineLosses
    fluid::HydraulicFluid
end

# SH 기본 표. 전역 가변 배열을 두지 않도록 부를 때마다 새 배열을 만든다.
sh_motor_volumetric_loss_table() = 1e-3 .* [0.0282 0.0253 0.0241 0.0235 0.0291 0.0325;
    0.2596 0.1271 0.1017 0.0917 0.1216 0.1142; 0.7874 0.1901 0.141 0.1211 0.1797 0.1978]
sh_motor_mechanical_loss_table() = [0.002 0.002 0.002 0.002 0.002 0.002;
    0.06 0.055 0.055 0.055 0.055 0.05; 0.19 0.19 0.18 0.18 0.17 0.16]
sh_machine_speed_table() = [25.0, 50, 100, 200, 300, 400]
sh_machine_displacement_table() = [-30.0, -19, 19, 30] .* SH_CM3_PER_REV

function hydraulic_displacement_machine(is_pump, is_variable, displacement_m3_rad, maximum_displacement_m3_rad,
        maximum_stroke_m, displacement_model, control_table_m, displacement_table_m3_rad, interpolation, extrapolation,
        loss_model, nominal_speed_rad_s, nominal_pressure_Pa, nominal_viscosity_m2_s, nominal_density_kg_m3,
        volumetric_efficiency, no_load_torque_N_m, torque_pressure_coefficient, pressure_table_Pa, speed_table_rad_s,
        loss_displacement_table_m3_rad, volumetric_efficiency_table, mechanical_efficiency_table,
        volumetric_loss_table_m3_s, mechanical_loss_table_N_m, pressure_threshold_Pa, speed_threshold_rad_s,
        displacement_threshold_m3_rad)
    if is_variable
        law = sh_displacement_law(displacement_model, maximum_displacement_m3_rad, maximum_stroke_m,
            displacement_threshold_m3_rad, control_table_m, displacement_table_m3_rad, interpolation, extrapolation)
        nominal = law.maximum_m3_rad
        table_axis = loss_displacement_table_m3_rad
        threshold = law.threshold_m3_rad
    else
        law = nothing
        nominal = positive_liquid_parameter(displacement_m3_rad, :displacement_m3_rad)
        table_axis = nothing
        threshold = 1.0
    end
    losses = sh_machine_losses(is_pump, nominal, loss_model, nominal_speed_rad_s, nominal_pressure_Pa,
        nominal_viscosity_m2_s, nominal_density_kg_m3, volumetric_efficiency, no_load_torque_N_m,
        torque_pressure_coefficient, pressure_table_Pa, speed_table_rad_s, table_axis, volumetric_efficiency_table,
        mechanical_efficiency_table, volumetric_loss_table_m3_s, mechanical_loss_table_N_m, pressure_threshold_Pa,
        speed_threshold_rad_s, threshold)
    return HydraulicDisplacementMachine{is_pump, is_variable, typeof(law)}(nominal, law, losses, DEFAULT_HYDRAULIC_FLUID)
end

# 가변 용량 기본 손실 표는 고정 용량 표를 용량 4쪽에 되풀이한 것이다.
sh_variable_default_table(table) = repeat(table, 1, 1, 4)

function HydraulicDisplacementMachine{P, false}(; displacement_m3_rad=30 * SH_CM3_PER_REV, loss_model=:analytical,
        nominal_speed_rad_s=188, nominal_pressure_Pa=100e5, nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=900,
        volumetric_efficiency=0.92, no_load_torque_N_m=0.05, torque_pressure_coefficient=0.6e-6,
        pressure_table_Pa=DEFAULT_MACHINE_PRESSURE_TABLE_PA, speed_table_rad_s=sh_machine_speed_table(),
        volumetric_efficiency_table=DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE,
        mechanical_efficiency_table=DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE,
        volumetric_loss_table_m3_s=(P ? DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S : sh_motor_volumetric_loss_table()),
        mechanical_loss_table_N_m=(P ? DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M : sh_motor_mechanical_loss_table()),
        pressure_threshold_Pa=1e5, speed_threshold_rad_s=10) where {P}
    return hydraulic_displacement_machine(P, false, displacement_m3_rad, nothing, nothing, nothing, nothing, nothing,
        nothing, nothing, loss_model, nominal_speed_rad_s, nominal_pressure_Pa, nominal_viscosity_m2_s,
        nominal_density_kg_m3, volumetric_efficiency, no_load_torque_N_m, torque_pressure_coefficient, pressure_table_Pa,
        speed_table_rad_s, nothing, volumetric_efficiency_table, mechanical_efficiency_table, volumetric_loss_table_m3_s,
        mechanical_loss_table_N_m, pressure_threshold_Pa, speed_threshold_rad_s, nothing)
end

function HydraulicDisplacementMachine{P, true}(; maximum_displacement_m3_rad=30 * SH_CM3_PER_REV, maximum_stroke_m=0.005,
        displacement_model=:stroke, control_table_m=[-0.0075, -0.0025, 0, 0.0025, 0.0075],
        displacement_table_m3_rad=[-30.0, -19, 0, 19, 30] .* SH_CM3_PER_REV, interpolation=:linear,
        extrapolation=:linear, loss_model=:analytical, nominal_speed_rad_s=188, nominal_pressure_Pa=100e5,
        nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=900, volumetric_efficiency=0.92, no_load_torque_N_m=0.05,
        torque_pressure_coefficient=0.6e-6, pressure_table_Pa=DEFAULT_MACHINE_PRESSURE_TABLE_PA,
        speed_table_rad_s=sh_machine_speed_table(), loss_displacement_table_m3_rad=sh_machine_displacement_table(),
        volumetric_efficiency_table=sh_variable_default_table(DEFAULT_PUMP_VOLUMETRIC_EFFICIENCY_TABLE),
        mechanical_efficiency_table=sh_variable_default_table(DEFAULT_PUMP_MECHANICAL_EFFICIENCY_TABLE),
        volumetric_loss_table_m3_s=sh_variable_default_table(P ? DEFAULT_PUMP_VOLUMETRIC_LOSS_TABLE_M3_S :
            sh_motor_volumetric_loss_table()),
        mechanical_loss_table_N_m=sh_variable_default_table(P ? DEFAULT_PUMP_MECHANICAL_LOSS_TABLE_N_M :
            sh_motor_mechanical_loss_table()),
        pressure_threshold_Pa=1e5, speed_threshold_rad_s=10, displacement_threshold_m3_rad=0.5 * SH_CM3_PER_REV) where {P}
    return hydraulic_displacement_machine(P, true, nothing, maximum_displacement_m3_rad, maximum_stroke_m,
        displacement_model, control_table_m, displacement_table_m3_rad, interpolation, extrapolation, loss_model,
        nominal_speed_rad_s, nominal_pressure_Pa, nominal_viscosity_m2_s, nominal_density_kg_m3, volumetric_efficiency,
        no_load_torque_N_m, torque_pressure_coefficient, pressure_table_Pa, speed_table_rad_s,
        loss_displacement_table_m3_rad, volumetric_efficiency_table, mechanical_efficiency_table,
        volumetric_loss_table_m3_s, mechanical_loss_table_N_m, pressure_threshold_Pa, speed_threshold_rad_s,
        displacement_threshold_m3_rad)
end

"""
    HydraulicFixedDisplacementPump(; displacement_m3_rad=30 cm³/rev, loss_model=:analytical, nominal_speed_rad_s=188,
        nominal_pressure_Pa=100e5, nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=900, volumetric_efficiency=0.92,
        no_load_torque_N_m=0.05, torque_pressure_coefficient=0.6e-6, pressure_table_Pa=[1e5, 1e6, 2e6],
        speed_table_rad_s=[25, 50, 100, 200, 300, 400], volumetric_efficiency_table, mechanical_efficiency_table,
        volumetric_loss_table_m3_s, mechanical_loss_table_N_m, pressure_threshold_Pa=1e5, speed_threshold_rad_s=10)

SH 고정 용량 펌프다. 포트 (P, T, S). Δp = p_P − p_T, ω = ω_S. T에서 P로 흐르는 부피 유량
q = Dω − q_leak, 축이 받는 토크 τ = DΔp + τ_fr. 손실 식은 `sh_machine_flows`에 있다.
`loss_model`: `:analytical`, `:tabulated_efficiency`, `:tabulated_loss`. 경고·오류 선택지 (quadrant_check)는 없다.
"""
const HydraulicFixedDisplacementPump = HydraulicDisplacementMachine{true, false}

"""
    HydraulicFixedDisplacementMotor(; 매개변수는 `HydraulicFixedDisplacementPump`와 같다)

SH 고정 용량 모터다. 포트 (A, B, S). Δp = p_A − p_B, A에서 B로 q = Dω + q_leak, 축에 내는 토크 τ = DΔp − τ_fr.
기본 손실 표는 Simscape 모터 기본 표다.
"""
const HydraulicFixedDisplacementMotor = HydraulicDisplacementMachine{false, false}

"""
    HydraulicVariableDisplacementPump(; maximum_displacement_m3_rad=30 cm³/rev, maximum_stroke_m=0.005,
        displacement_model=:stroke, control_table_m, displacement_table_m3_rad, interpolation=:linear,
        extrapolation=:linear, loss_displacement_table_m3_rad=[−30, −19, 19, 30] cm³/rev,
        displacement_threshold_m3_rad=0.5 cm³/rev, 나머지는 `HydraulicFixedDisplacementPump`와 같다)

SH 가변 용량 펌프다. 포트 (P, T, S), 입력 1은 제어 위치 C [m]다. 용량은 `SHDisplacementLaw`, 손실은
`sh_machine_flows`다 (해석 마찰은 |Δp D/D_max|, 효율 표 α에 tanh(4D₀/D_th)). 손실 표는 (Δp, ω, D) 3차원이다.
"""
const HydraulicVariableDisplacementPump = HydraulicDisplacementMachine{true, true}

"""
    HydraulicVariableDisplacementMotor(; 매개변수는 `HydraulicVariableDisplacementPump`와 같다)

SH 가변 용량 모터다. 포트 (A, B, S), 입력 1은 제어 위치 C [m]다.
"""
const HydraulicVariableDisplacementMotor = HydraulicDisplacementMachine{false, true}

function with_domain_parameters(component::HydraulicDisplacementMachine{P, V, L}, port_parameters) where {P, V, L}
    return HydraulicDisplacementMachine{P, V, L}(component.displacement_m3_rad, component.law, component.losses,
        port_parameters[1])
end

port_domains(::HydraulicDisplacementMachine) = (Hydraulic, Hydraulic, MechanicalRotational)
is_linear(::HydraulicDisplacementMachine) = false
component_inputs(::HydraulicDisplacementMachine{P, V}) where {P, V} = V ? 1 : 0

# 점성 배율 (ρ_nom ν_nom)/(ρ ν).
sh_viscosity_ratio(losses::SHMachineLosses, fluid::HydraulicFluid) =
    losses.nominal_viscosity_product / (fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s)

"""
    sh_displacement_machine_flows(component, pressure_1, pressure_2, speed, control_m=0)

기계의 (q, τ)다. 펌프는 pressure_1 = p_P, pressure_2 = p_T, 모터는 p_A, p_B다.
"""
function sh_displacement_machine_flows(component::HydraulicDisplacementMachine{P, V}, pressure_1, pressure_2, speed,
        control_m=0.0) where {P, V}
    pressure_difference = pressure_1 - pressure_2
    ratio = sh_viscosity_ratio(component.losses, component.fluid)
    if V
        displacement, raw = sh_displacement(component.law, control_m)
        return sh_machine_flows(component.losses, P, displacement, raw, pressure_difference, speed, ratio)
    end
    return sh_machine_flows(component.losses, P, component.displacement_m3_rad, nothing, pressure_difference, speed, ratio)
end

# 명시 흐름량 (포트 위치량의 이중수 함수)을 절점 보존식과 야코비안에 더한다.
@inline function stamp_sh_flows!(residual, jacobian, nodes, flows)
    for k in eachindex(flows)
        row = nodes[k]
        if row == 0
            continue
        end
        residual[row] += flows[k].value
        for n in eachindex(nodes)
            add_jacobian!(jacobian, row, nodes[n], flows[k].partials[n])
        end
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::HydraulicDisplacementMachine{P, V}, view, point,
        mode) where {P, V}
    pressure_1, pressure_2, speed = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3)))
    control_m = V ? input(point, view, 1) : 0.0
    flow, torque = sh_displacement_machine_flows(component, pressure_1, pressure_2, speed, control_m)
    # 펌프: T (포트 2)로 q가 들어가 P (포트 1)로 나가고, 축은 토크 τ를 받는다.
    # 모터: A (포트 1)로 q가 들어가 B (포트 2)로 나가고, 축에 토크 τ를 낸다.
    if P
        flows = (-flow, flow, torque)
    else
        flows = (flow, -flow, -torque)
    end
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3))
    stamp_sh_flows!(residual, jacobian, nodes, flows)
    return nothing
end

"""
    HydraulicPressureCompensatedPump(; maximum_displacement_m3_rad=5e-6, setting_pressure_Pa=100e5,
        regulation_range_Pa=6e5, volumetric_efficiency=0.85, total_efficiency=0.75, nominal_pressure_Pa=100e5,
        nominal_speed_rad_s=188, nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=950)

SH 압력 보상 가변 용량 펌프다. 포트 (P, T, S). Δp = p_P − p_T일 때
D = D_max clamp(1 − (Δp − p_set)/p_reg, 0, 1) (모서리 매끈 함수 없음), q = Dω − K Δp,
K = D_max ω_nom (1 − η_v)/Δp_nom (ρ_nom ν_nom)/(ρν), 축이 받는 토크 τ = D Δp η_v/η_tot (ω, Δp 부호와 무관).
IL 판과 달리 제어 포트, 최소 용량, 속도 마찰, 표 방식이 없다.
검사: D_max, p_reg, Δp_nom, ω_nom, ν_nom, ρ_nom > 0, 0 < η_tot ≤ η_v ≤ 1.
"""
struct HydraulicPressureCompensatedPump <: Component
    maximum_displacement_m3_rad::Float64
    setting_pressure_Pa::Float64
    regulation_range_Pa::Float64
    leakage_coefficient_m3_Pa_s::Float64
    nominal_viscosity_product::Float64
    torque_factor::Float64
    fluid::HydraulicFluid
end

function HydraulicPressureCompensatedPump(; maximum_displacement_m3_rad=5e-6, setting_pressure_Pa=100e5,
        regulation_range_Pa=6e5, volumetric_efficiency=0.85, total_efficiency=0.75, nominal_pressure_Pa=100e5,
        nominal_speed_rad_s=188, nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=950)
    maximum_displacement_m3_rad = positive_liquid_parameter(maximum_displacement_m3_rad, :maximum_displacement_m3_rad)
    setting_pressure_Pa = liquid_parameter(setting_pressure_Pa, :setting_pressure_Pa)
    regulation_range_Pa = positive_liquid_parameter(regulation_range_Pa, :regulation_range_Pa)
    volumetric_efficiency = positive_liquid_parameter(volumetric_efficiency, :volumetric_efficiency)
    total_efficiency = positive_liquid_parameter(total_efficiency, :total_efficiency)
    if volumetric_efficiency > 1 || total_efficiency > volumetric_efficiency
        throw(ArgumentError("efficiencies must satisfy 0 < total_efficiency <= volumetric_efficiency <= 1"))
    end
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_speed_rad_s = positive_liquid_parameter(nominal_speed_rad_s, :nominal_speed_rad_s)
    nominal_viscosity_m2_s = positive_liquid_parameter(nominal_viscosity_m2_s, :nominal_viscosity_m2_s)
    nominal_density_kg_m3 = positive_liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    leakage = maximum_displacement_m3_rad * nominal_speed_rad_s * (1 - volumetric_efficiency) / nominal_pressure_Pa
    return HydraulicPressureCompensatedPump(maximum_displacement_m3_rad, setting_pressure_Pa, regulation_range_Pa,
        leakage, nominal_density_kg_m3 * nominal_viscosity_m2_s, volumetric_efficiency / total_efficiency,
        DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::HydraulicPressureCompensatedPump, port_parameters)
    return HydraulicPressureCompensatedPump(component.maximum_displacement_m3_rad, component.setting_pressure_Pa,
        component.regulation_range_Pa, component.leakage_coefficient_m3_Pa_s, component.nominal_viscosity_product,
        component.torque_factor, port_parameters[1])
end

port_domains(::HydraulicPressureCompensatedPump) = (Hydraulic, Hydraulic, MechanicalRotational)
is_linear(::HydraulicPressureCompensatedPump) = false

"""
    pressure_compensated_pump_flows(component, pressure_P, pressure_T, speed)

압력 보상 펌프의 (q, τ, D)다. 식은 `HydraulicPressureCompensatedPump`에 있다.
"""
function pressure_compensated_pump_flows(component::HydraulicPressureCompensatedPump, pressure_P, pressure_T, speed)
    pressure_difference = pressure_P - pressure_T
    fraction = 1 - (pressure_difference - component.setting_pressure_Pa) / component.regulation_range_Pa
    if fraction > 1
        fraction = one(fraction)
    elseif fraction < 0
        fraction = zero(fraction)
    end
    displacement = component.maximum_displacement_m3_rad * fraction
    fluid = component.fluid
    ratio = component.nominal_viscosity_product / (fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s)
    flow = displacement * speed - component.leakage_coefficient_m3_Pa_s * ratio * pressure_difference
    torque = displacement * pressure_difference * component.torque_factor
    return flow, torque, displacement
end

@inline function evaluate!(residual, jacobian, component::HydraulicPressureCompensatedPump, view, point, mode)
    pressure_P, pressure_T, speed = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3)))
    flow, torque, _ = pressure_compensated_pump_flows(component, pressure_P, pressure_T, speed)
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3))
    stamp_sh_flows!(residual, jacobian, nodes, (-flow, flow, torque))
    return nothing
end

"""
    SHGridSurface

2-D 표 z(x, y) (격자 x 행, y 열)다. interpolation `:linear` (이중 선형) 또는 `:smooth` (쌍삼차 Hermite, 수정 Akima
기울기), extrapolation `:linear` 또는 `:nearest` (x, y를 표 범위로 자른다).
수정 Akima: f_x는 열마다, f_y는 행마다 `makima_slopes`다. 혼합 기울기 f_xy는 절점 둘레 네 칸의 혼합 차분을
두 방향 makima 가중치 (f_x, f_y와 같은 가중치)로 평균한다. 혼합 차분은 양 끝에 한 칸씩 직선으로 늘인다 (D₀ = 2D₁ − D₂).
smooth의 직선 외삽 (표 밖)은 표 끝 점의 값, 두 기울기, (모서리 밖에서는) 혼합 기울기로 늘인 쌍선형 꼴이다
(Simscape 탐침 표 밖 97점과 맞음).
"""
struct SHGridSurface
    x::Vector{Float64}
    y::Vector{Float64}
    z::Matrix{Float64}
    zx::Matrix{Float64}
    zy::Matrix{Float64}
    zxy::Matrix{Float64}
    smooth::Bool
    nearest::Bool
end

# 격자선 하나의 makima 정규화 가중치 (왼쪽 차분, 오른쪽 차분)다. 가중치 합이 0이면 (1/2, 1/2)다.
function sh_makima_weights(positions, values)
    count = length(positions)
    secants = [(values[i + 1] - values[i]) / (positions[i + 1] - positions[i]) for i in 1:(count - 1)]
    extended = vcat(3 * secants[1] - 2 * secants[2], 2 * secants[1] - secants[2], secants,
        2 * secants[end] - secants[end - 1], 3 * secants[end] - 2 * secants[end - 1])
    weights = Vector{NTuple{2, Float64}}(undef, count)
    for i in 1:count
        weight_after = abs(extended[i + 3] - extended[i + 2]) + abs(extended[i + 3] + extended[i + 2]) / 2
        weight_before = abs(extended[i + 1] - extended[i]) + abs(extended[i + 1] + extended[i]) / 2
        total = weight_after + weight_before
        if total == 0
            weights[i] = (0.5, 0.5)
        else
            weights[i] = (weight_after / total, weight_before / total)
        end
    end
    return weights
end

# 열 벡터의 양 끝에 직선으로 한 칸씩 늘인다.
sh_extend_line(values) = vcat(2 * values[1] - values[2], values, 2 * values[end] - values[end - 1])

function SHGridSurface(x, y, z; interpolation=:linear, extrapolation=:linear)
    x = Float64.(collect(x))
    y = Float64.(collect(y))
    z = Matrix{Float64}(z)
    if size(z) != (length(x), length(y))
        throw(ArgumentError("2-D table must have size (length(x), length(y))"))
    end
    if any(diff(x) .<= 0) || any(diff(y) .<= 0)
        throw(ArgumentError("2-D table axes must be strictly increasing"))
    end
    interpolation = liquid_choice(interpolation, :interpolation, (:linear, :smooth))
    extrapolation = liquid_choice(extrapolation, :extrapolation, (:linear, :nearest))
    nx = length(x)
    ny = length(y)
    zx = zeros(nx, ny)
    zy = zeros(nx, ny)
    zxy = zeros(nx, ny)
    smooth = interpolation === :smooth
    if smooth
        if nx < 3 || ny < 3
            throw(ArgumentError("smooth 2-D interpolation needs at least three points on each axis"))
        end
        for j in 1:ny
            zx[:, j] = makima_slopes(x, z[:, j])
        end
        for i in 1:nx
            zy[i, :] = makima_slopes(y, z[i, :])
        end
        # 칸의 혼합 차분 (nx − 1) × (ny − 1)을 양 끝으로 늘여 (nx + 1) × (ny + 1)로 만든다.
        cells = [(z[i + 1, j + 1] - z[i, j + 1] - z[i + 1, j] + z[i, j]) / ((x[i + 1] - x[i]) * (y[j + 1] - y[j]))
            for i in 1:(nx - 1), j in 1:(ny - 1)]
        cells = hcat([sh_extend_line(cells[:, j]) for j in 1:(ny - 1)]...)
        cells = permutedims(hcat([sh_extend_line(cells[i, :]) for i in 1:(nx + 1)]...))
        for i in 1:nx
            for j in 1:ny
                weight_x = sh_makima_weights(x, z[:, j])[i]
                weight_y = sh_makima_weights(y, z[i, :])[j]
                total = 0.0
                for k in 1:2
                    for l in 1:2
                        total += weight_x[k] * weight_y[l] * cells[i + k - 1, j + l - 1]
                    end
                end
                zxy[i, j] = total
            end
        end
    end
    return SHGridSurface(x, y, z, zx, zy, zxy, smooth, extrapolation === :nearest)
end

# 축 위치: 구간 번호와 그 구간의 비율 (표 밖이면 비율이 0보다 작거나 1보다 크다).
@inline function sh_grid_position(grid, value)
    count = length(grid)
    k = searchsortedlast(grid, dual_value(value))
    if k < 1
        k = 1
    elseif k > count - 1
        k = count - 1
    end
    return k, (value - grid[k]) / (grid[k + 1] - grid[k])
end

# 값을 [low, high]로 자른다 (잘린 쪽 편미분 0).
@inline function sh_clip(value, low, high)
    if value < low
        return zero(value) + low
    elseif value > high
        return zero(value) + high
    end
    return value
end

"""
    sh_surface_value(surface, x, y)

2-D 표 값이다. 식은 `SHGridSurface`에 있다. x, y는 실수 또는 이중수다.
"""
function sh_surface_value(surface::SHGridSurface, x, y)
    xs = surface.x
    ys = surface.y
    if surface.nearest
        x = sh_clip(x, xs[1], xs[end])
        y = sh_clip(y, ys[1], ys[end])
    end
    if surface.smooth
        # 표 밖은 끝 점의 값과 기울기로 늘인다.
        x_inside = sh_clip(x, xs[1], xs[end])
        y_inside = sh_clip(y, ys[1], ys[end])
        value, slope_x, slope_y = sh_hermite_surface(surface, dual_value(x_inside), dual_value(y_inside))
        inside = sh_hermite_value(surface, x_inside, y_inside)
        extended = inside + slope_x * (x - x_inside) + slope_y * (y - y_inside)
        # 두 축 모두 표 밖이면 (모서리) 그 모서리 절점의 혼합 기울기 항을 더한다.
        x_outside = dual_value(x) != dual_value(x_inside)
        y_outside = dual_value(y) != dual_value(y_inside)
        if x_outside && y_outside
            i = x < xs[1] ? 1 : length(xs)
            j = y < ys[1] ? 1 : length(ys)
            extended += surface.zxy[i, j] * (x - x_inside) * (y - y_inside)
        end
        return extended
    end
    i, u = sh_grid_position(xs, x)
    j, v = sh_grid_position(ys, y)
    z = surface.z
    lower = z[i, j] + (z[i + 1, j] - z[i, j]) * u
    upper = z[i, j + 1] + (z[i + 1, j + 1] - z[i, j + 1]) * u
    return lower + (upper - lower) * v
end

# 쌍삼차 Hermite 값이다 (표 안).
function sh_hermite_value(surface::SHGridSurface, x, y)
    i, u = sh_grid_position(surface.x, x)
    j, v = sh_grid_position(surface.y, y)
    h = surface.x[i + 1] - surface.x[i]
    g = surface.y[j + 1] - surface.y[j]
    # Hermite 기저 (값 왼쪽, 기울기 왼쪽, 값 오른쪽, 기울기 오른쪽).
    basis_u = ((1 + 2u) * (1 - u)^2, u * (1 - u)^2, u^2 * (3 - 2u), u^2 * (u - 1))
    basis_v = ((1 + 2v) * (1 - v)^2, v * (1 - v)^2, v^2 * (3 - 2v), v^2 * (v - 1))
    z = surface.z
    zx = surface.zx
    zy = surface.zy
    zxy = surface.zxy
    total = zero(u * v)
    for m in 0:1
        column = j + m
        values = basis_u[1] * z[i, column] + basis_u[2] * h * zx[i, column] + basis_u[3] * z[i + 1, column] +
            basis_u[4] * h * zx[i + 1, column]
        slopes = basis_u[1] * zy[i, column] + basis_u[2] * h * zxy[i, column] + basis_u[3] * zy[i + 1, column] +
            basis_u[4] * h * zxy[i + 1, column]
        total += basis_v[2 * m + 1] * values + basis_v[2 * m + 2] * g * slopes
    end
    return total
end

# 표 안 한 점의 값과 두 기울기 (외삽용).
function sh_hermite_surface(surface::SHGridSurface, x::Float64, y::Float64)
    duals = seed_duals((x, y))
    value = sh_hermite_value(surface, duals[1], duals[2])
    return value.value, value.partials[1], value.partials[2]
end

"""
    HydraulicCentrifugalPump(; model=:polynomial, c1=326.8, c2=3.104e4, c3=1.097e7, c4=2.136e5, correction_factor=0.8,
        design_flow_m3_s=130 lpm, reference_speed_rad_s=1770 rpm, reference_density_kg_m3=920,
        leakage_resistance_Pa_s_m3=1e8, constant_torque_N_m=0.1, torque_pressure_coefficient=1e-6,
        speed_threshold_rad_s=1e-9, flow_table_m3_s=[0, 28, 90, 130, 154, 182] lpm,
        pressure_table_Pa=[2.6, 2.4, 2, 1.6, 1.2, 0.8] bar, power_flow_table_m3_s=[0, 20, …, 160] lpm,
        power_table_W=[220, 280, 310, 360, 390, 420, 480, 500, 550], speed_table_rad_s=[3200, …, 3500] rpm,
        flow_2d_table_m3_s=[0, 50, …, 350] lpm, pressure_2d_table_Pa, power_2d_table_W, interpolation=:linear,
        extrapolation=:linear)

SH 원심 펌프다. 포트 (P, T, S). q는 T에서 P로 흐르는 부피 유량 (내부 미지수), Δp = p_P − p_T, a = ω/ω_r,
식은 p_P − p_T − Δp(q, ω) = 0이고 축이 받는 토크는 τ다.

- `:polynomial` (ω > 0): x = q/a, p_i = ρ a² k (c₁ − c₂ x), p(q) = ρ a² (k (c₁ − c₂ x) − c₃ x² − c₄ (q_D − x)²),
  q_max는 p(q_max) = 0인 양의 근. 0 ≤ q ≤ q_max: Δp = p(q), τ = T₀ + k_p Δp + p_i q/ω.
  q < 0: Δp = p(0) − R q, τ = T₀ + k_p Δp. q > q_max: Δp = −R (q − q_max), τ = T₀. ω ≤ 0: Δp = −R q, τ = T₀.
- `:table_1d`: ω_s = s(ω) √(ω² + ω_th²), x = q ω_r/ω_s, Δp = (ρ/ρ_r)(ω/ω_r)² p_표(x), τ = (ρ/ρ_r)(ω/ω_r)² P_표(x)/ω_r.
- `:table_2d`: Δp = (ρ/ρ_r) p_표(q, ω), τ = (ρ/ρ_r) P_표(q, ω)/ω (ω = 0에서 토크가 발산한다, Simscape도 같다).
검사: c₂, c₃, c₄, k, q_D, ω_r, ρ_r, R > 0, T₀, k_p ≥ 0.
"""
struct HydraulicCentrifugalPump <: Component
    model::Symbol
    coefficients::NTuple{4, Float64}
    correction_factor::Float64
    design_flow_m3_s::Float64
    reference_speed_rad_s::Float64
    reference_density_kg_m3::Float64
    leakage_resistance_Pa_s_m3::Float64
    constant_torque_N_m::Float64
    torque_pressure_coefficient::Float64
    speed_threshold_rad_s::Float64
    pressure_curve::Union{TabulatedCurve, SmoothCurve}
    power_curve::Union{TabulatedCurve, SmoothCurve}
    pressure_surface::SHGridSurface
    power_surface::SHGridSurface
    fluid::HydraulicFluid
end

# 원심 펌프 2-D 기본 표 (부를 때마다 새 배열).
sh_centrifugal_pressure_2d_bar() = [8.3 8.8 9.3 9.9; 7.8 8.3 8.8 9.4; 7.2 7.6 8.2 8.7; 6.5 7 7.5 8;
    5.6 6.1 6.6 7.1; 4.7 5.2 5.7 6.2; 3.4 4 4.4 4.9; 2.3 2.7 3.4 3.6]
sh_centrifugal_power_2d_w() = [1223 1341 1467 1600; 1414 1551 1696 1850; 1636 1794 1962 2140;
    1941 2129 2326 2540; 2224 2439 2660 2910; 2453 2691 2947 3210; 2757 3024 3307 3608; 2945 3230 3533 3854]

function HydraulicCentrifugalPump(; model=:polynomial, c1=326.8, c2=3.104e4, c3=1.097e7, c4=2.136e5,
        correction_factor=0.8, design_flow_m3_s=130 * SH_LITER_PER_MINUTE, reference_speed_rad_s=1770 * SH_RPM,
        reference_density_kg_m3=920, leakage_resistance_Pa_s_m3=1e8, constant_torque_N_m=0.1,
        torque_pressure_coefficient=1e-6, speed_threshold_rad_s=1e-9,
        flow_table_m3_s=[0, 28, 90, 130, 154, 182] .* SH_LITER_PER_MINUTE,
        pressure_table_Pa=[2.6, 2.4, 2, 1.6, 1.2, 0.8] .* 1e5,
        power_flow_table_m3_s=collect(0:20:160) .* SH_LITER_PER_MINUTE,
        power_table_W=[220, 280, 310, 360, 390, 420, 480, 500, 550], speed_table_rad_s=[3200, 3300, 3400, 3500] .* SH_RPM,
        flow_2d_table_m3_s=collect(0:50:350) .* SH_LITER_PER_MINUTE, pressure_2d_table_Pa=sh_centrifugal_pressure_2d_bar() .* 1e5,
        power_2d_table_W=sh_centrifugal_power_2d_w(), interpolation=:linear, extrapolation=:linear)
    model = liquid_choice(model, :model, (:polynomial, :table_1d, :table_2d))
    c1 = liquid_parameter(c1, :c1)
    c2 = positive_liquid_parameter(c2, :c2)
    c3 = positive_liquid_parameter(c3, :c3)
    c4 = positive_liquid_parameter(c4, :c4)
    correction_factor = positive_liquid_parameter(correction_factor, :correction_factor)
    design_flow_m3_s = positive_liquid_parameter(design_flow_m3_s, :design_flow_m3_s)
    reference_speed_rad_s = positive_liquid_parameter(reference_speed_rad_s, :reference_speed_rad_s)
    reference_density_kg_m3 = positive_liquid_parameter(reference_density_kg_m3, :reference_density_kg_m3)
    leakage_resistance_Pa_s_m3 = positive_liquid_parameter(leakage_resistance_Pa_s_m3, :leakage_resistance_Pa_s_m3)
    constant_torque_N_m = liquid_parameter(constant_torque_N_m, :constant_torque_N_m)
    torque_pressure_coefficient = liquid_parameter(torque_pressure_coefficient, :torque_pressure_coefficient)
    if constant_torque_N_m < 0 || torque_pressure_coefficient < 0
        throw(ArgumentError("constant_torque_N_m and torque_pressure_coefficient must not be negative"))
    end
    speed_threshold_rad_s = positive_liquid_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
    pressure_curve = sh_table_curve(flow_table_m3_s, pressure_table_Pa, interpolation, extrapolation, :pressure)
    power_curve = sh_table_curve(power_flow_table_m3_s, power_table_W, interpolation, extrapolation, :power)
    pressure_surface = SHGridSurface(flow_2d_table_m3_s, speed_table_rad_s, pressure_2d_table_Pa;
        interpolation=interpolation, extrapolation=extrapolation)
    power_surface = SHGridSurface(flow_2d_table_m3_s, speed_table_rad_s, power_2d_table_W;
        interpolation=interpolation, extrapolation=extrapolation)
    return HydraulicCentrifugalPump(model, (c1, c2, c3, c4), correction_factor, design_flow_m3_s, reference_speed_rad_s,
        reference_density_kg_m3, leakage_resistance_Pa_s_m3, constant_torque_N_m, torque_pressure_coefficient,
        speed_threshold_rad_s, pressure_curve, power_curve, pressure_surface, power_surface, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(pump::HydraulicCentrifugalPump, port_parameters)
    return HydraulicCentrifugalPump(pump.model, pump.coefficients, pump.correction_factor, pump.design_flow_m3_s,
        pump.reference_speed_rad_s, pump.reference_density_kg_m3, pump.leakage_resistance_Pa_s_m3,
        pump.constant_torque_N_m, pump.torque_pressure_coefficient, pump.speed_threshold_rad_s, pump.pressure_curve,
        pump.power_curve, pump.pressure_surface, pump.power_surface, port_parameters[1])
end

port_domains(::HydraulicCentrifugalPump) = (Hydraulic, Hydraulic, MechanicalRotational)
component_internals(::HydraulicCentrifugalPump) = 1
is_linear(::HydraulicCentrifugalPump) = false

"""
    centrifugal_pump_curve(pump, flow, speed) -> (Δp, τ)

원심 펌프의 압력 차 [Pa]와 축이 받는 토크 [N·m]다. 식은 `HydraulicCentrifugalPump`에 있다.
"""
function centrifugal_pump_curve(pump::HydraulicCentrifugalPump, flow, speed)
    density = pump.fluid.density_kg_m3
    resistance = pump.leakage_resistance_Pa_s_m3
    if pump.model === :table_1d
        sign_speed = sh_sign(speed)
        smoothed_speed = sign_speed * sqrt(speed^2 + pump.speed_threshold_rad_s^2)
        x = flow * pump.reference_speed_rad_s / smoothed_speed
        scale = density / pump.reference_density_kg_m3 * (speed / pump.reference_speed_rad_s)^2
        pressure = scale * sh_curve_dual(pump.pressure_curve, x)
        torque = scale * sh_curve_dual(pump.power_curve, x) / pump.reference_speed_rad_s
        return pressure, torque
    end
    if pump.model === :table_2d
        scale = density / pump.reference_density_kg_m3
        pressure = scale * sh_surface_value(pump.pressure_surface, flow, speed)
        torque = scale * sh_surface_value(pump.power_surface, flow, speed) / speed
        return pressure, torque
    end
    constant_torque = zero(flow * speed) + pump.constant_torque_N_m
    if speed <= 0
        return -resistance * flow + zero(speed), constant_torque
    end
    c1, c2, c3, c4 = pump.coefficients
    k = pump.correction_factor
    design = pump.design_flow_m3_s
    a = speed / pump.reference_speed_rad_s
    # p(x) = ρ a² (k c₁ − k c₂ x − c₃ x² − c₄ (q_D − x)²)의 양의 근 x_max (q_max = a x_max).
    quadratic = -(c3 + c4)
    linear = -k * c2 + 2 * c4 * design
    constant = k * c1 - c4 * design^2
    root_max = (-linear - sqrt(linear^2 - 4 * quadratic * constant)) / (2 * quadratic)
    flow_max = a * root_max
    if flow < 0
        zero_pressure = density * a^2 * (k * c1 - c4 * design^2)
        pressure = zero_pressure - resistance * flow
        return pressure, constant_torque + pump.torque_pressure_coefficient * pressure
    end
    if flow > flow_max
        return -resistance * (flow - flow_max), constant_torque
    end
    x = flow / a
    ideal_pressure = density * a^2 * k * (c1 - c2 * x)
    pressure = density * a^2 * (k * (c1 - c2 * x) - c3 * x^2 - c4 * (design - x)^2)
    torque = constant_torque + pump.torque_pressure_coefficient * pressure + ideal_pressure * flow / speed
    return pressure, torque
end

@inline function evaluate!(residual, jacobian, pump::HydraulicCentrifugalPump, view, point, mode)
    pressure_P, pressure_T, speed, flow = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), internal(point, view, 1)))
    pressure, torque = centrifugal_pump_curve(pump, flow, speed)
    row = view.internals[1]
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), row)
    stamp_sh_flows!(residual, jacobian, nodes, (-flow, flow, torque, pressure_P - pressure_T - pressure))
    return nothing
end

"""
    HydraulicJetPump(; nozzle_area_m2=1e-4, throat_area_m2=4e-4, diffuser_coefficient=0.224, nozzle_loss=0.05,
        entry_loss=0.005, throat_loss=0.1, diffuser_loss=0.1)

SH 제트 펌프다. 포트 (A 구동, S 흡입, P 출구). 내부 미지수는 목 입구 압력 p_N이다. b = A_n/A_th일 때
q₁ = A_n √(2 max(p_A − p_N, 10 Pa)/(ρ(1 + K_n))), q₂ = (A_th − A_n) s(e) √(2|e|/(ρ(1 + K_en))), e = p_S − p_N,
p_P − p_N = (ρ/(2 A_n²)) [2b q₁² + 2b²/(1 − b) q₂² − (1 + K_th + K_di + a²) b² (q₁ + q₂)²].
A로 q₁, S로 q₂가 들어가고 P로 q₁ + q₂가 나간다. IL 판과 달리 층류 매끈 함수와 압력 하한이 없다.
Newton을 위해 |e| < 1 Pa에서 s(e)√|e| 대신 e를 쓴다 (수치 처리, Simscape 식이 아님).
검사: 0 < A_n < A_th, 손실 계수 ≥ 0.
"""
struct HydraulicJetPump <: Component
    nozzle_area_m2::Float64
    throat_area_m2::Float64
    diffuser_coefficient::Float64
    nozzle_loss::Float64
    entry_loss::Float64
    throat_loss::Float64
    diffuser_loss::Float64
    fluid::HydraulicFluid
end

function HydraulicJetPump(; nozzle_area_m2=1e-4, throat_area_m2=4e-4, diffuser_coefficient=0.224, nozzle_loss=0.05,
        entry_loss=0.005, throat_loss=0.1, diffuser_loss=0.1)
    nozzle_area_m2 = positive_liquid_parameter(nozzle_area_m2, :nozzle_area_m2)
    throat_area_m2 = positive_liquid_parameter(throat_area_m2, :throat_area_m2)
    if nozzle_area_m2 >= throat_area_m2
        throw(ArgumentError("nozzle_area_m2 must be smaller than throat_area_m2"))
    end
    losses = (liquid_parameter(nozzle_loss, :nozzle_loss), liquid_parameter(entry_loss, :entry_loss),
        liquid_parameter(throat_loss, :throat_loss), liquid_parameter(diffuser_loss, :diffuser_loss))
    if any(losses .< 0)
        throw(ArgumentError("loss coefficients must not be negative"))
    end
    diffuser_coefficient = liquid_parameter(diffuser_coefficient, :diffuser_coefficient)
    return HydraulicJetPump(nozzle_area_m2, throat_area_m2, diffuser_coefficient, losses..., DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(pump::HydraulicJetPump, port_parameters) = HydraulicJetPump(pump.nozzle_area_m2,
    pump.throat_area_m2, pump.diffuser_coefficient, pump.nozzle_loss, pump.entry_loss, pump.throat_loss,
    pump.diffuser_loss, port_parameters[1])

port_domains(::HydraulicJetPump) = (Hydraulic, Hydraulic, Hydraulic)
component_internals(::HydraulicJetPump) = 1
is_linear(::HydraulicJetPump) = false

# s(e)√|e|, |e| < 1 Pa에서는 e (Newton용 직선).
@inline function sh_signed_root(e)
    if abs(e) < 1
        return e
    end
    return sh_sign(e) * sqrt(abs(e))
end

"""
    jet_pump_flows(pump, pressure_A, pressure_S, pressure_P, pressure_N) -> (q₁, q₂, 출구 식 잔차)

제트 펌프의 구동 유량, 흡입 유량, 운동량 식 잔차 (p_P − p_N − 오른쪽)다. 식은 `HydraulicJetPump`에 있다.
"""
function jet_pump_flows(pump::HydraulicJetPump, pressure_A, pressure_S, pressure_P, pressure_N)
    density = pump.fluid.density_kg_m3
    nozzle = pump.nozzle_area_m2
    ratio = nozzle / pump.throat_area_m2
    drive_drop = pressure_A - pressure_N
    if drive_drop < 10
        drive_drop = zero(drive_drop) + 10
    end
    drive_flow = nozzle * sqrt(2 * drive_drop / (density * (1 + pump.nozzle_loss)))
    suction_drop = pressure_S - pressure_N
    suction_flow = (pump.throat_area_m2 - nozzle) * sqrt(2 / (density * (1 + pump.entry_loss))) *
        sh_signed_root(suction_drop)
    loss = 1 + pump.throat_loss + pump.diffuser_loss + pump.diffuser_coefficient^2
    momentum = 2 * ratio * drive_flow^2 + 2 * ratio^2 / (1 - ratio) * suction_flow^2 -
        loss * ratio^2 * (drive_flow + suction_flow)^2
    equation = pressure_P - pressure_N - density / (2 * nozzle^2) * momentum
    return drive_flow, suction_flow, equation
end

@inline function evaluate!(residual, jacobian, pump::HydraulicJetPump, view, point, mode)
    pressure_A, pressure_S, pressure_P, pressure_N = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), internal(point, view, 1)))
    drive_flow, suction_flow, equation = jet_pump_flows(pump, pressure_A, pressure_S, pressure_P, pressure_N)
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), view.internals[1])
    stamp_sh_flows!(residual, jacobian, nodes, (drive_flow, suction_flow, -(drive_flow + suction_flow), equation))
    return nothing
end

"""
    HydraulicSwashPlate(; actuator_arm_m=0.065, pitch_radius_m=0.05, offset_m=0, viscous_friction_N_s_m=50,
        initial_rotor_angle_rad=0, initial_actuator_displacement_m=0)

SH 사판이다. 포트 (A 구동기, P 피스톤, S 축). 상태 θ (회전자 각), x (구동기 변위), 내부 미지수 F_P (피스톤 힘).
c = h (x/L_a)/√(1 + (x/L_a)²)/L_a일 때 v_P = −((r/L_a) cos θ + c) v_A + (r/L_a) x sin θ ω,
F_A = ((r/L_a) cos θ − c) F_P, τ_S = −(r/L_a) x sin θ F_P + μ r² ω. IL `SwashPlate`과 F_A의 c 부호만 다르다
(Simscape와 같게 두며 h ≠ 0이면 일률이 2 c F_P v_A만큼 보존되지 않는다).
"""
struct HydraulicSwashPlate <: Component
    plate::SwashPlate
end

function HydraulicSwashPlate(; actuator_arm_m=0.065, pitch_radius_m=0.05, offset_m=0, viscous_friction_N_s_m=50,
        initial_rotor_angle_rad=0, initial_actuator_displacement_m=0)
    plate = SwashPlate(; actuator_arm_m, pitch_radius_m, offset_m, viscous_friction_N_s_m, initial_rotor_angle_rad,
        initial_actuator_displacement_m)
    return HydraulicSwashPlate(plate)
end

port_domains(::HydraulicSwashPlate) = (MechanicalTranslational, MechanicalTranslational, MechanicalRotational)
component_states(::HydraulicSwashPlate) = 2
component_internals(::HydraulicSwashPlate) = 1
has_state_dependent_coefficients(::HydraulicSwashPlate) = true
is_linear(::HydraulicSwashPlate) = false
initial_states(component::HydraulicSwashPlate) = initial_states(component.plate)

"""
    sh_swash_plate_loads(component, rotor_angle_rad, displacement_m, angular_velocity_rad_s, piston_force_N)

SH 사판의 (v_P 계수 a, b, 구동기 힘 F_A, 축 토크 τ_S)다. v_P = a v_A + b ω.
"""
function sh_swash_plate_loads(component::HydraulicSwashPlate, rotor_angle_rad, displacement_m, angular_velocity_rad_s,
        piston_force_N)
    plate = component.plate
    actuator_factor, speed_factor = swash_plate_kinematics(plate, rotor_angle_rad, displacement_m)
    slope = displacement_m / plate.actuator_arm_m
    offset_term = plate.offset_m * slope / sqrt(1 + slope^2) / plate.actuator_arm_m
    # F_A = ((r/L_a) cos θ − c) F_P (IL은 + c).
    force_factor = plate.pitch_radius_m / plate.actuator_arm_m * cos(rotor_angle_rad) - offset_term
    damping = plate.viscous_friction_N_s_m * plate.pitch_radius_m^2
    torque = -speed_factor * piston_force_N + damping * angular_velocity_rad_s
    return actuator_factor, speed_factor, force_factor * piston_force_N, torque, force_factor
end

function evaluate!(residual, jacobian, component::HydraulicSwashPlate, view, point, mode)
    row = view.internals[1]
    piston_force_N = internal(point, view, 1)
    angular_velocity = across(point, view, 3)
    actuator_factor, speed_factor, actuator_force, torque, force_factor = sh_swash_plate_loads(component,
        state(point, view, 1), state(point, view, 2), angular_velocity, piston_force_N)
    damping = component.plate.viscous_friction_N_s_m * component.plate.pitch_radius_m^2
    actuator_node = port_node(view, 1)
    piston_node = port_node(view, 2)
    shaft_node = port_node(view, 3)
    add_flow!(residual, view, 1, actuator_force)
    add_jacobian!(jacobian, actuator_node, row, force_factor)
    add_flow!(residual, view, 2, piston_force_N)
    add_jacobian!(jacobian, piston_node, row, 1.0)
    add_flow!(residual, view, 3, torque)
    add_jacobian!(jacobian, shaft_node, row, -speed_factor)
    add_jacobian!(jacobian, shaft_node, shaft_node, damping)
    # 식: v_P − a v_A − b ω = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - actuator_factor * across(point, view, 1) -
        speed_factor * angular_velocity)
    add_jacobian!(jacobian, row, piston_node, 1.0)
    add_jacobian!(jacobian, row, actuator_node, -actuator_factor)
    add_jacobian!(jacobian, row, shaft_node, -speed_factor)
    return nothing
end

function state_derivatives!(dx, component::HydraulicSwashPlate, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    dx[view.states[2]] = across(point, view, 1)
    return nothing
end

"""
    HydraulicPortingPlateOrifice(; piston_pitch_radius_m=0.05, orifice_diameter_m=0.005, pressure_angle_rad=0.06,
        phase_angle_rad=0, slot_angle_rad=0.01, slot_area_m2=1e-6, discharge_coefficient=0.65, critical_reynolds=12,
        leakage_area_m2=1e-9)

SH 포트판 가변 오리피스다. 포트 (A, B), 입력 1은 회전각 G [rad]다. γ = G + φ를 [0, 2π)로 한 번만 옮긴다
(−2π ≤ γ < 0이면 +2π, 2π ≤ γ < 4π이면 −2π, 그 밖은 면적 A_leak뿐). W = d/R일 때
A = A_leak + A_slot λ(γ) + (πd²/4) min(ℓ(γ_p + W/2 − γ), ℓ(γ − π + W)),
ℓ(δ) = (2/π)(acos z − z√(1 − z²)), z = clamp(2R sin(max(δ, 0)/2)/d, 0, 1).
λ는 γ_p − W/2 − γ_s에서 γ_p − W/2까지 0 → 1 직선, γ_p + W/2까지 1, 그 뒤 0.01 rad 동안 1 → 0 직선이다.
q = C_d A √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = (ρ/2)(Re_cr ν/(C_d D_H))², D_H = √(4A/π), Δp = p_A − p_B.
검사: R, d, C_d, Re_cr, A_leak > 0, A_slot ≥ 0, 0 < γ_s ≤ γ_p − W/2, γ_p ≤ 3W/2.
"""
struct HydraulicPortingPlateOrifice <: Component
    piston_pitch_radius_m::Float64
    orifice_diameter_m::Float64
    pressure_angle_rad::Float64
    phase_angle_rad::Float64
    slot_angle_rad::Float64
    slot_area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    leakage_area_m2::Float64
    fluid::HydraulicFluid
end

const SH_PORTING_SLOT_CLOSING_RAD = 0.01

function HydraulicPortingPlateOrifice(; piston_pitch_radius_m=0.05, orifice_diameter_m=0.005, pressure_angle_rad=0.06,
        phase_angle_rad=0, slot_angle_rad=0.01, slot_area_m2=1e-6, discharge_coefficient=0.65, critical_reynolds=12,
        leakage_area_m2=1e-9)
    radius = positive_liquid_parameter(piston_pitch_radius_m, :piston_pitch_radius_m)
    diameter = positive_liquid_parameter(orifice_diameter_m, :orifice_diameter_m)
    pressure_angle = liquid_parameter(pressure_angle_rad, :pressure_angle_rad)
    phase_angle = liquid_parameter(phase_angle_rad, :phase_angle_rad)
    slot_angle = positive_liquid_parameter(slot_angle_rad, :slot_angle_rad)
    slot_area = liquid_parameter(slot_area_m2, :slot_area_m2)
    if slot_area < 0
        throw(ArgumentError("slot_area_m2 must not be negative"))
    end
    width = diameter / radius
    if slot_angle > pressure_angle - width / 2
        throw(ArgumentError("slot_angle_rad must not exceed pressure_angle_rad - orifice width/2"))
    end
    if pressure_angle > 3 * width / 2
        throw(ArgumentError("pressure_angle_rad must not exceed 3/2 of the orifice width d/R"))
    end
    return HydraulicPortingPlateOrifice(radius, diameter, pressure_angle, phase_angle, slot_angle, slot_area,
        positive_liquid_parameter(discharge_coefficient, :discharge_coefficient),
        positive_liquid_parameter(critical_reynolds, :critical_reynolds),
        positive_liquid_parameter(leakage_area_m2, :leakage_area_m2), DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(orifice::HydraulicPortingPlateOrifice, port_parameters)
    return HydraulicPortingPlateOrifice(orifice.piston_pitch_radius_m, orifice.orifice_diameter_m,
        orifice.pressure_angle_rad, orifice.phase_angle_rad, orifice.slot_angle_rad, orifice.slot_area_m2,
        orifice.discharge_coefficient, orifice.critical_reynolds, orifice.leakage_area_m2, port_parameters[1])
end

port_domains(::HydraulicPortingPlateOrifice) = (Hydraulic, Hydraulic)
component_inputs(::HydraulicPortingPlateOrifice) = 1
is_linear(::HydraulicPortingPlateOrifice) = false

# 원 두 개가 겹친 면적 비율 ℓ(δ).
function porting_overlap_fraction(orifice::HydraulicPortingPlateOrifice, offset_rad)
    z = 2 * orifice.piston_pitch_radius_m * sin(max(offset_rad, 0) / 2) / orifice.orifice_diameter_m
    z = min(max(z, 0.0), 1.0)
    return 2 / π * (acos(z) - z * sqrt(1 - z^2))
end

"""
    porting_plate_area(orifice, angle_rad)

회전각 G [rad]에서 포트판 오리피스 면적 [m²]다. 식은 `HydraulicPortingPlateOrifice`에 있다.
"""
function porting_plate_area(orifice::HydraulicPortingPlateOrifice, angle_rad)
    gamma = angle_rad + orifice.phase_angle_rad
    if gamma >= -2π && gamma < 0
        gamma += 2π
    elseif gamma >= 2π && gamma < 4π
        gamma -= 2π
    end
    if gamma < 0 || gamma >= 2π
        return orifice.leakage_area_m2
    end
    width = orifice.orifice_diameter_m / orifice.piston_pitch_radius_m
    opening_end = orifice.pressure_angle_rad - width / 2
    opening_start = opening_end - orifice.slot_angle_rad
    full_end = orifice.pressure_angle_rad + width / 2
    # 전이 슬롯이 여는 비율 λ.
    slot = 0.0
    if gamma >= opening_start && gamma < opening_end
        slot = (gamma - opening_start) / orifice.slot_angle_rad
    elseif gamma >= opening_end && gamma <= full_end
        slot = 1.0
    elseif gamma > full_end && gamma < full_end + SH_PORTING_SLOT_CLOSING_RAD
        slot = 1 - (gamma - full_end) / SH_PORTING_SLOT_CLOSING_RAD
    end
    opening = porting_overlap_fraction(orifice, orifice.pressure_angle_rad + width / 2 - gamma)
    closing = porting_overlap_fraction(orifice, gamma - π + width)
    circle = π * orifice.orifice_diameter_m^2 / 4
    return orifice.leakage_area_m2 + orifice.slot_area_m2 * slot + circle * min(opening, closing)
end

"""
    porting_plate_flow(orifice, angle_rad, pressure_difference)

A에서 B로 흐르는 부피 유량 [m³/s]다.
"""
function porting_plate_flow(orifice::HydraulicPortingPlateOrifice, angle_rad, pressure_difference)
    fluid = orifice.fluid
    density = fluid.density_kg_m3
    area = porting_plate_area(orifice, angle_rad)
    hydraulic_diameter = sqrt(4 * area / π)
    coefficient = orifice.discharge_coefficient
    critical = density / 2 * (orifice.critical_reynolds * fluid.kinematic_viscosity_m2_s / (coefficient *
        hydraulic_diameter))^2
    return coefficient * area * sqrt(2 / density) * pressure_difference / (pressure_difference^2 + critical^2)^0.25
end

@inline function evaluate!(residual, jacobian, orifice::HydraulicPortingPlateOrifice, view, point, mode)
    pressure_A, pressure_B = seed_duals((across(point, view, 1), across(point, view, 2)))
    flow = porting_plate_flow(orifice, input(point, view, 1), pressure_A - pressure_B)
    nodes = (port_node(view, 1), port_node(view, 2))
    stamp_sh_flows!(residual, jacobian, nodes, (flow, -flow))
    return nothing
end

"""
    HydraulicAngleSensor(; phase_angle_rad=0)

SH 각 센서다. 포트 W (회전, 토크 0), 상태 θ (dθ/dt = ω, θ(0) = φ), 출력 mod(θ, 2π) [rad].
"""
struct HydraulicAngleSensor <: Component
    phase_angle_rad::Float64
end

HydraulicAngleSensor(; phase_angle_rad=0) = HydraulicAngleSensor(Float64(phase_angle_rad))

port_domains(::HydraulicAngleSensor) = (MechanicalRotational,)
component_states(::HydraulicAngleSensor) = 1
component_outputs(::HydraulicAngleSensor) = 1
initial_states(sensor::HydraulicAngleSensor) = [sensor.phase_angle_rad]
evaluate!(residual, jacobian, ::HydraulicAngleSensor, view, point, mode) = nothing

function state_derivatives!(dx, ::HydraulicAngleSensor, view, point, mode)
    dx[view.states[1]] = across(point, view, 1)
    return nothing
end

function component_outputs!(y, ::HydraulicAngleSensor, view, point, mode)
    y[view.outputs[1]] = mod(state(point, view, 1), 2π)
    return nothing
end
