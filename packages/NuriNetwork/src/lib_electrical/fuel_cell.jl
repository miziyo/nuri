# 작업 320d: Simscape Battery Fuel Cell Equivalent Circuit (막 물 함량 조각 모형).
#
# 식 출처: MathWorks 문서 (fuelcellequivalentcircuit) 식과, PC의 batt_lib 원본을 제 말로 옮긴 수학 명세
# (원본 코드는 저장소에 넣지 않는다). I는 + 단자 (p)에서 밖으로 나가는 전류 (발전 방향)가 양이다.

const FUEL_CELL_FARADAY_C_MOL = 96485.33212331
const FUEL_CELL_MOISTURE_MODES = (:relative_humidity, :lambda)
const FUEL_CELL_COEFFICIENT_MODES = (:constant, :table, :heuristic)

"""
    fuel_cell_lambda_from_humidity(a)

상대 습도 a → 막 물 함량 λ (Springer 상관식, 구간별):

    a < 0:      λ = 0.043 + 17.81 a
    0 ≤ a ≤ 1:  λ = 0.043 + 17.81 a − 39.85 a² + 36 a³
    a > 1:      λ = 14.003 + 1.4 (a − 1)
"""
function fuel_cell_lambda_from_humidity(a)
    if a < 0
        return 0.043 + 17.81 * a
    elseif a <= 1
        return 0.043 + 17.81 * a - 39.85 * a^2 + 36 * a^3
    end
    return 14.003 + 1.4 * (a - 1)
end

"""
    fuel_cell_conductivity_S_m(lambda, temperature_K)

막 전도도 σ = 100 (0.005139 λ − 0.00326) exp(1268 (1/303.15 − 1/T)) [S/m] (괄호 안은 S/cm 식)와 ∂σ/∂λ를
돌려준다.
"""
function fuel_cell_conductivity_S_m(lambda, temperature_K)
    arrhenius = exp(1268 * (1 / 303.15 - 1 / temperature_K))
    return 100 * (0.005139 * lambda - 0.00326) * arrhenius, 100 * 0.005139 * arrhenius
end

"""
    FuelCellEquivalentCircuit(; kwargs...)

Simscape Battery Fuel Cell Equivalent Circuit다. 포트 (p, n). 입력 순서 [λ_a 또는 RH_a, λ_c 또는 RH_c]
(`moisture_inputs`), [T] (`temperature_input`). 상태 [λ₁ … λ_N, v_rc]. 출력 [I, R_mem, λ₁ … λ_N].

    V = v_p − v_n = E₀ − η(I) − I R_mem − v_rc,   η = b ln(I/I₀)  (I > I₀)
    τ dv_rc/dt = R_rc I − v_rc
    R_mem = max(Σ R_i, 1e−6),   R_i = Δ/(σ(λ_i, T) A),   Δ = δ/N
    a_s dλ_k/dt = W_in,k − W_out,k,   a_s = A Δ ρ/M,  a_d = A ρ/(M Δ),  a_e = 1/(22 F)
    조각 사이 면 k → k+1:  a_d D (λ_k − λ_{k+1}) + a_e n_d,k I λ_k
    양극 면 (→ 1):         a_d D (λ_a − λ₁)   (끌림 없음)
    음극 면 (N →):         a_d D (λ_N − λ_c) + a_e n_d,N I λ_N

끌림 계수 n_d: `:constant` (drag_coefficient), `:table` (λ_i 표, 선형·끝값 유지),
`:heuristic` (drag_scale (0.0029 λ_i² + 0.05 λ_i)). 확산 계수 D: `:constant`, `:table` (T 표),
`:heuristic` (1e−10 exp(2416 (1/303.15 − 1/T)) (2.563 − 0.33 λ̄ + 0.0264 λ̄² − 0.000671 λ̄³), λ̄ = 조각 평균).

Simscape는 I ≤ I₀에서 오류로 멈춘다. 이 부품은 I ≤ I₀에서 η = b (I/I₀ − 1)로 이어 (값과 기울기 연속)
시작 과도와 Newton 시도점을 받는다.
"""
struct FuelCellEquivalentCircuit <: Component
    open_circuit_voltage_V::Float64
    tafel_slope_V::Float64
    exchange_current_A::Float64
    area_m2::Float64
    slice_thickness_m::Float64
    slices::Int
    density_kg_m3::Float64
    molar_mass_kg_mol::Float64
    rc_resistance_Ohm::Float64
    time_constant_s::Float64
    temperature_K::Float64
    temperature_input::Bool
    moisture_mode::Symbol
    moisture_inputs::Bool
    anode_moisture::Float64
    cathode_moisture::Float64
    diffusion_mode::Symbol
    diffusion_m2_s::Float64
    diffusion_temperature_points_K::Vector{Float64}
    diffusion_values_m2_s::Vector{Float64}
    drag_mode::Symbol
    drag_coefficient::Float64
    drag_lambda_points::Vector{Float64}
    drag_values::Vector{Float64}
    drag_scale::Float64
    initial_lambda::Float64
    initial_rc_voltage_V::Float64
end

function FuelCellEquivalentCircuit(; open_circuit_voltage_V=1.23, tafel_slope_V=0.0136, exchange_current_A=0.04777,
        area_cm2=14.8, membrane_thickness_mm=0.127, slices=3, density_g_cm3=1.9, molar_mass_g_mol=1400,
        rc_resistance_Ohm=5e-3, time_constant_s=100, temperature_K=303.15, temperature_input=false,
        moisture_mode=:relative_humidity, moisture_inputs=false, anode_humidity=1, cathode_humidity=1,
        anode_lambda=14, cathode_lambda=14, initial_humidity=1, initial_lambda=14, diffusion_mode=:constant,
        diffusion_m2_s=1.5e-10, diffusion_temperature_points_K=[0, 400], diffusion_values_m2_s=[1e-10, 1.5e-10],
        drag_mode=:constant, drag_coefficient=2.5, drag_lambda_points=[1, 14, 20], drag_values=[1, 2.5, 2.5],
        drag_scale=1, initial_rc_voltage_V=0)
    if moisture_mode ∉ FUEL_CELL_MOISTURE_MODES
        throw(ArgumentError("moisture_mode must be one of $(FUEL_CELL_MOISTURE_MODES)"))
    end
    if diffusion_mode ∉ FUEL_CELL_COEFFICIENT_MODES
        throw(ArgumentError("diffusion_mode must be one of $(FUEL_CELL_COEFFICIENT_MODES)"))
    end
    if drag_mode ∉ FUEL_CELL_COEFFICIENT_MODES
        throw(ArgumentError("drag_mode must be one of $(FUEL_CELL_COEFFICIENT_MODES)"))
    end
    if slices < 1 || slices != round(slices)
        throw(ArgumentError("slices must be a positive integer"))
    end
    tafel = ee_positive_parameter(tafel_slope_V, :tafel_slope_V)
    exchange = ee_positive_parameter(exchange_current_A, :exchange_current_A)
    area = ee_positive_parameter(area_cm2, :area_cm2) * 1e-4
    thickness = ee_positive_parameter(membrane_thickness_mm, :membrane_thickness_mm) * 1e-3
    density = ee_positive_parameter(density_g_cm3, :density_g_cm3) * 1e3
    molar_mass = ee_positive_parameter(molar_mass_g_mol, :molar_mass_g_mol) * 1e-3
    rc_resistance = ee_positive_parameter(rc_resistance_Ohm, :rc_resistance_Ohm)
    tau = ee_positive_parameter(time_constant_s, :time_constant_s)
    temperature = ee_positive_parameter(temperature_K, :temperature_K)
    if moisture_mode == :relative_humidity
        humidity_values = (ee_nonnegative_parameter(anode_humidity, :anode_humidity),
            ee_nonnegative_parameter(cathode_humidity, :cathode_humidity),
            ee_nonnegative_parameter(initial_humidity, :initial_humidity))
        anode = fuel_cell_lambda_from_humidity(humidity_values[1])
        cathode = fuel_cell_lambda_from_humidity(humidity_values[2])
        start_lambda = fuel_cell_lambda_from_humidity(humidity_values[3])
    else
        anode = ee_nonnegative_parameter(anode_lambda, :anode_lambda)
        cathode = ee_nonnegative_parameter(cathode_lambda, :cathode_lambda)
        start_lambda = ee_nonnegative_parameter(initial_lambda, :initial_lambda)
    end
    # σ > 0이려면 λ > 0.00326/0.005139 ≈ 0.6344.
    if start_lambda <= 0.00326 / 0.005139
        throw(ArgumentError("initial membrane water content must exceed 0.6344"))
    end
    diffusion_points = Float64.(collect(diffusion_temperature_points_K))
    diffusion_values = Float64.(collect(diffusion_values_m2_s))
    drag_points = Float64.(collect(drag_lambda_points))
    drag_table = Float64.(collect(drag_values))
    if length(diffusion_points) != length(diffusion_values) || length(diffusion_points) < 2
        throw(ArgumentError("diffusion table needs matching breakpoints and values (at least 2)"))
    end
    if length(drag_points) != length(drag_table) || length(drag_points) < 2
        throw(ArgumentError("drag table needs matching breakpoints and values (at least 2)"))
    end
    ee_increasing_points(diffusion_points, :diffusion_temperature_points_K)
    ee_increasing_points(drag_points, :drag_lambda_points)
    return FuelCellEquivalentCircuit(Float64(open_circuit_voltage_V), tafel, exchange, area, thickness / slices,
        Int(slices), density, molar_mass, rc_resistance, tau, temperature, temperature_input, moisture_mode,
        moisture_inputs, anode, cathode, diffusion_mode, ee_positive_parameter(diffusion_m2_s, :diffusion_m2_s),
        diffusion_points, diffusion_values, drag_mode, ee_nonnegative_parameter(drag_coefficient, :drag_coefficient),
        drag_points, drag_table, ee_nonnegative_parameter(drag_scale, :drag_scale), start_lambda,
        Float64(initial_rc_voltage_V))
end

port_domains(::FuelCellEquivalentCircuit) = (Electrical, Electrical)
component_internals(::FuelCellEquivalentCircuit) = 1
component_states(component::FuelCellEquivalentCircuit) = component.slices + 1
component_inputs(component::FuelCellEquivalentCircuit) = 2 * Int(component.moisture_inputs) +
    Int(component.temperature_input)
component_outputs(component::FuelCellEquivalentCircuit) = 2 + component.slices
is_linear(::FuelCellEquivalentCircuit) = false
has_state_dependent_coefficients(::FuelCellEquivalentCircuit) = true

function initial_states(component::FuelCellEquivalentCircuit)
    values = fill(component.initial_lambda, component.slices + 1)
    values[end] = component.initial_rc_voltage_V
    return values
end

function fuel_cell_temperature_K(component::FuelCellEquivalentCircuit, view, point)
    if component.temperature_input
        return input(point, view, 2 * Int(component.moisture_inputs) + 1)
    end
    return component.temperature_K
end

# 경계 물 함량 (λ_a, λ_c).
function fuel_cell_boundary_lambdas(component::FuelCellEquivalentCircuit, view, point)
    if component.moisture_inputs
        anode = input(point, view, 1)
        cathode = input(point, view, 2)
        if component.moisture_mode == :relative_humidity
            return fuel_cell_lambda_from_humidity(anode), fuel_cell_lambda_from_humidity(cathode)
        end
        return anode, cathode
    end
    return component.anode_moisture, component.cathode_moisture
end

"""
    fuel_cell_overpotential_V(component, current_A)

활성 과전압 η = b ln(I/I₀) (I > I₀), η = b (I/I₀ − 1) (I ≤ I₀, 이 부품의 연장)와 dη/dI를 돌려준다.
"""
function fuel_cell_overpotential_V(component::FuelCellEquivalentCircuit, current_A)
    ratio = current_A / component.exchange_current_A
    if ratio > 1
        return component.tafel_slope_V * log(ratio), component.tafel_slope_V / current_A
    end
    return component.tafel_slope_V * (ratio - 1), component.tafel_slope_V / component.exchange_current_A
end

"""
    fuel_cell_membrane_resistance_Ohm(component, lambdas, temperature_K)

R_mem = max(Σ Δ/(σ(λ_i, T) A), 1e−6)와 각 ∂R_mem/∂λ_i를 돌려준다.
"""
function fuel_cell_membrane_resistance_Ohm(component::FuelCellEquivalentCircuit, lambdas, temperature_K)
    total_Ohm = 0.0
    slopes = zeros(length(lambdas))
    for (i, lambda) in enumerate(lambdas)
        sigma, dsigma = fuel_cell_conductivity_S_m(lambda, temperature_K)
        if sigma <= 0
            throw(DomainError(lambda, "membrane water content must exceed 0.6344"))
        end
        total_Ohm += component.slice_thickness_m / (sigma * component.area_m2)
        slopes[i] = -component.slice_thickness_m * dsigma / (sigma^2 * component.area_m2)
    end
    if total_Ohm < 1e-6
        return 1e-6, zeros(length(lambdas))
    end
    return total_Ohm, slopes
end

"""
    fuel_cell_diffusion_m2_s(component, lambdas, temperature_K)

물 확산 계수 D [m²/s] (모든 조각에 같은 값).
"""
function fuel_cell_diffusion_m2_s(component::FuelCellEquivalentCircuit, lambdas, temperature_K)
    if component.diffusion_mode == :constant
        return component.diffusion_m2_s
    elseif component.diffusion_mode == :table
        value, _ = ee_table_value(component.diffusion_temperature_points_K, component.diffusion_values_m2_s,
            temperature_K, :clamp)
        return value
    end
    mean_lambda = sum(lambdas) / length(lambdas)
    return 1e-10 * exp(2416 * (1 / 303.15 - 1 / temperature_K)) *
        (2.563 - 0.33 * mean_lambda + 0.0264 * mean_lambda^2 - 0.000671 * mean_lambda^3)
end

"""
    fuel_cell_drag_coefficient(component, lambda)

전기 삼투 끌림 계수 n_d (조각 λ_i 기준).
"""
function fuel_cell_drag_coefficient(component::FuelCellEquivalentCircuit, lambda)
    if component.drag_mode == :constant
        return component.drag_coefficient
    elseif component.drag_mode == :table
        value, _ = ee_table_value(component.drag_lambda_points, component.drag_values, lambda, :clamp)
        return value
    end
    return component.drag_scale * (0.0029 * lambda^2 + 0.05 * lambda)
end

fuel_cell_lambdas(component::FuelCellEquivalentCircuit, view, point) =
    [state(point, view, k) for k in 1:component.slices]

@inline function evaluate!(residual, jacobian, component::FuelCellEquivalentCircuit, view, point, mode)
    current_A = internal(point, view, 1)
    # I는 p에서 밖으로 나가 n으로 들어온다.
    add_flow!(residual, view, 1, -current_A)
    add_flow!(residual, view, 2, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    temperature_K = fuel_cell_temperature_K(component, view, point)
    resistance_Ohm, _ = fuel_cell_membrane_resistance_Ohm(component,
        fuel_cell_lambdas(component, view, point), temperature_K)
    overpotential_V, overpotential_slope = fuel_cell_overpotential_V(component, current_A)
    rc_voltage_V = state(point, view, component.slices + 1)
    # V − (E₀ − η − I R_mem − v_rc) = 0.
    add_equation!(residual, view, 1, across_difference(point, view) - component.open_circuit_voltage_V +
        overpotential_V + current_A * resistance_Ohm + rc_voltage_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], overpotential_slope + resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::FuelCellEquivalentCircuit, view, point, mode)
    current_A = internal(point, view, 1)
    temperature_K = fuel_cell_temperature_K(component, view, point)
    lambdas = fuel_cell_lambdas(component, view, point)
    anode_lambda, cathode_lambda = fuel_cell_boundary_lambdas(component, view, point)
    count = component.slices
    storage = component.area_m2 * component.slice_thickness_m * component.density_kg_m3 /
        component.molar_mass_kg_mol
    diffusion_factor = component.area_m2 * component.density_kg_m3 /
        (component.molar_mass_kg_mol * component.slice_thickness_m)
    drag_factor = 1 / (22 * FUEL_CELL_FARADAY_C_MOL)
    diffusion = fuel_cell_diffusion_m2_s(component, lambdas, temperature_K)
    # 면 흐름 W_0 (양극 → 1), W_k (k → k+1), W_N (N → 음극) [mol/s].
    face_flows = zeros(count + 1)
    face_flows[1] = diffusion_factor * diffusion * (anode_lambda - lambdas[1])
    for k in 1:count
        next_lambda = k < count ? lambdas[k + 1] : cathode_lambda
        face_flows[k + 1] = diffusion_factor * diffusion * (lambdas[k] - next_lambda) +
            drag_factor * fuel_cell_drag_coefficient(component, lambdas[k]) * current_A * lambdas[k]
    end
    for k in 1:count
        dx[view.states[k]] = (face_flows[k] - face_flows[k + 1]) / storage
    end
    rc_voltage_V = state(point, view, count + 1)
    dx[view.states[count + 1]] = (component.rc_resistance_Ohm * current_A - rc_voltage_V) / component.time_constant_s
    return nothing
end

@inline function component_outputs!(y, component::FuelCellEquivalentCircuit, view, point, mode)
    lambdas = fuel_cell_lambdas(component, view, point)
    temperature_K = fuel_cell_temperature_K(component, view, point)
    resistance_Ohm, _ = fuel_cell_membrane_resistance_Ohm(component, lambdas, temperature_K)
    y[view.outputs[1]] = internal(point, view, 1)
    y[view.outputs[2]] = resistance_Ohm
    for k in 1:component.slices
        y[view.outputs[2 + k]] = lambdas[k]
    end
    return nothing
end
