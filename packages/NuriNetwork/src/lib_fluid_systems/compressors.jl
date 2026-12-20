# 압축기. 보정 회전수와 압력비로 작동점을 구하고 등엔트로피 효율로 전엔탈피 상승을 결정한다.
struct CompressorSurface
    speeds_rad_s::Vector{Float64}
    lines::Vector{Float64}
    pressure_ratio::Matrix{Float64}
    corrected_flow_kg_s::Matrix{Float64}
    efficiency::Matrix{Float64}
    surge_column::Int
end

function compressor_surface(speeds, beta, pressures, flows, efficiencies, surge_line)
    if all(isempty, (speeds, beta, pressures, flows, efficiencies))
        return nothing
    end
    speed = displacement_machine_grid(speeds, :corrected_speeds_rad_s)
    lines = [liquid_parameter(x, :beta) for x in beta]
    if length(lines) < 3 || first(lines) != 0 || last(lines) != 1 || !all(diff(lines) .> 0)
        throw(ArgumentError("beta must increase from zero to one with at least three entries"))
    end
    rows, cols = length(speed), length(lines)
    pressure = machine_map_table(pressures, :pressure_ratios, rows, cols)
    flow = machine_map_table(flows, :corrected_flows_kg_s, rows, cols)
    efficiency = compressor_table(efficiencies, :efficiencies, rows, cols)
    if minimum(pressure) <= 0 || !all(diff(pressure; dims=2) .> 0) || minimum(flow) <= 0
        throw(ArgumentError("pressures and mass flows must be positive, pressures must increase with beta"))
    end
    option = liquid_choice(surge_line, :surge_line, (:last, :simscape_r2026a))
    column = option === :last ? cols : cols - 1
    return CompressorSurface(speed, lines, pressure, flow, efficiency, column)
end

struct CompressorMap
    surface::Union{Nothing,CompressorSurface}
    speed_rad_s::Float64
    pressure_ratio::Float64
    flow_kg_s::Float64
    constant_efficiency::Float64
    maximum_efficiency::Float64
    minimum_efficiency::Float64
    peak_flow::Float64
    contour::Float64
    a::Float64
    b::Float64
    k::Float64
    c::Float64
    d::Float64
    gradient_across::Float64
    gradient_along::Float64
    reference_temperature_K::Float64
    reference_pressure_Pa::Float64
    relative_humidity::Float64
    mechanical_efficiency::Float64
end

function CompressorMap(; design_speed_rad_s=10000 * RPM_TO_RAD_S, design_pressure_ratio=7.5,
        design_mass_flow_kg_s=33, efficiency_spec=:analytical, efficiency=0.8, maximum_efficiency=0.887,
        minimum_efficiency=0.5, peak_mass_flow_kg_s=30, peak_pressure_ratio=7,
        a=1.5, b=5, k=0.03, c=3, d=4, gradient_across=15, gradient_along=1,
        reference_temperature_K=288.15, reference_pressure_Pa=101325, reference_relative_humidity=0,
        mechanical_efficiency=0.9, corrected_speeds_rad_s=(), beta=(), pressure_ratios=(),
        corrected_flows_kg_s=(), efficiencies=(), surge_line=:last)
    surface = compressor_surface(corrected_speeds_rad_s, beta, pressure_ratios, corrected_flows_kg_s,
        efficiencies, surge_line)
    speed = positive_liquid_parameter(design_speed_rad_s, :design_speed_rad_s)
    pressure = positive_liquid_parameter(design_pressure_ratio, :design_pressure_ratio)
    flow = positive_liquid_parameter(design_mass_flow_kg_s, :design_mass_flow_kg_s)
    style = liquid_choice(efficiency_spec, :efficiency_spec, (:analytical, :constant))
    fixed = turbine_efficiency(efficiency, :efficiency)
    mech = turbine_efficiency(mechanical_efficiency, :mechanical_efficiency)
    upper = turbine_efficiency(maximum_efficiency, :maximum_efficiency)
    lower = turbine_efficiency(minimum_efficiency, :minimum_efficiency)
    peak = positive_liquid_parameter(peak_mass_flow_kg_s, :peak_mass_flow_kg_s) / flow
    ratio = positive_liquid_parameter(peak_pressure_ratio, :peak_pressure_ratio)
    if pressure <= 1 || lower > upper
        throw(ArgumentError("design ratio must exceed one and efficiencies must be ordered"))
    end
    if isnothing(surface) && style === :analytical
        if ratio <= 1 || peak >= 1 || ratio >= pressure
            throw(ArgumentError("analytical efficiency peak must lie below design point at a pressure ratio above one"))
        end
        contour = log((ratio - 1) / (pressure - 1)) / log(peak)
    else
        contour = 1.0
    end
    shape = positive_liquid_parameter(a, :a)
    spread = positive_liquid_parameter(b, :b)
    bend = positive_liquid_parameter(k, :k)
    across = positive_liquid_parameter(c, :c)
    along = positive_liquid_parameter(d, :d)
    if across <= 1 || along <= 1
        throw(ArgumentError("efficiency exponents must exceed one"))
    end
    cross_gradient = positive_liquid_parameter(gradient_across, :gradient_across)
    axial_gradient = positive_liquid_parameter(gradient_along, :gradient_along)
    temperature = positive_liquid_parameter(reference_temperature_K, :reference_temperature_K)
    reference = positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa)
    humidity = liquid_parameter(reference_relative_humidity, :reference_relative_humidity)
    if humidity < 0 || humidity > 1
        throw(ArgumentError("reference_relative_humidity must be in [0,1]"))
    end
    return CompressorMap(surface, speed, pressure, flow, style === :constant ? fixed : 0.0, upper, lower,
        peak, contour, shape, spread, bend, across, along, cross_gradient, axial_gradient,
        temperature, reference, humidity, mech)
end

# 속도선의 로그식을 보정 유량에 대해 풀어 초크 경계의 0 나눗셈을 피한다.
# 역류 쪽은 질량 유량 0의 접선으로만 연장하며 최종 해에서는 거부한다.
@inline function compressor_analytical(curve, speed, ratio)
    n = speed / curve.speed_rad_s
    p = (ratio - 1) / (curve.pressure_ratio - 1)
    magnitude = sqrt(n^2 + 1e-4)
    mass_base = n * magnitude^(curve.b - 1)
    ratio_base = n * magnitude^(curve.a * curve.b - 1)
    x = (p - ratio_base) / (2 * curve.k * magnitude)
    scale = mass_base + curve.k
    limit = log(1 + max(mass_base, zero(mass_base)) / curve.k)
    m = x > limit ? -scale * (x - limit) : mass_base + curve.k * (1 - exp(x))
    if curve.constant_efficiency > 0
        return curve.flow_kg_s * m, curve.constant_efficiency, zero(m)
    end
    if m <= 0
        return curve.flow_kg_s * m, curve.minimum_efficiency, zero(m)
    end
    denominator = (m + 0.01) * (m^2 + 1e-4)^((curve.contour - 2) / 2)
    across = curve.gradient_across * abs(p / denominator - m)^curve.c
    along = curve.gradient_along * abs(m / curve.peak_flow - 1)^curve.d
    eta = curve.maximum_efficiency * (1 - across - along)
    return curve.flow_kg_s * m, max(eta, curve.minimum_efficiency), zero(m)
end

@inline function compressor_tabulated(surface, speed, ratio)
    i, t = displacement_table_position(surface.speeds_rad_s, speed)
    row(table, j) = table[i, j] + t * (table[i+1, j] - table[i, j])
    pressure(j) = row(surface.pressure_ratio, j)
    n = length(surface.lines)
    margin = pressure(surface.surge_column) / ratio - 1
    j = 1
    while j < n - 1 && ratio >= pressure(j + 1)
        j += 1
    end
    # 같은 속도에서 압력비, 유량, 효율 모두 같은 β 구간에 있으므로 보간 비율도 같다.
    weight = (ratio - pressure(j)) / (pressure(j + 1) - pressure(j))
    fraction = two_phase_clamp(weight, 0.0, 1.0)
    along(table) = row(table, j) + fraction * (row(table, j + 1) - row(table, j))
    return along(surface.corrected_flow_kg_s), along(surface.efficiency), margin
end

@inline function compressor_map_point(curve, speed, ratio)
    if isnothing(curve.surface)
        return compressor_analytical(curve, speed, ratio)
    end
    return compressor_tabulated(curve.surface, speed, ratio)
end

abstract type MappedCompressor <: Component end
is_linear(::MappedCompressor) = false
component_outputs(c::MappedCompressor) = isnothing(c.curve.surface) ? 0 : 1

@inline function turbomachine_work(c::MappedCompressor, view, point, pa, pb, speed, flow, factor, drop)
    curve = c.curve
    root = sqrt(max(factor, 1e-6))
    corrected, eta, _ = compressor_map_point(curve, speed / root, pb / pa)
    # 정지 상태의 첫 반복은 모든 포트에 같은 설계 유량을 준다. 아직 결정되지 않은
    # 압력비·온도·비습도의 미분을 초기 질량 수지에 넣으면 역류 해를 선택할 수 있다.
    predicted = speed <= 0 ? curve.flow_kg_s : corrected * (pa / curve.reference_pressure_Pa) / root
    mass = flow - predicted
    change = drop / eta
    power = flow * change
    # 초기 반복에서 회전수가 0일 수 있다. 해가 양의 회전 영역에 드는지 출력 직전에 검사한다.
    torque = -power / (curve.mechanical_efficiency * max(speed, 1e-6))
    return mass, change, power, torque
end

function component_outputs!(outputs, c::MappedCompressor, view, point, mode)
    n = length(port_domains(c))
    pa = across(point, view, 1)
    pb = across(point, view, n ÷ 2)
    speed = across(point, view, n - 1) - across(point, view, n)
    flow = internal(point, view, 1)
    if speed < 1e-6 || flow <= 0 || pa <= 0 || pb < pa * (1 - 1e-12)
        throw(DomainError((pa, pb, flow, speed), "compressor needs forward speed, mass flow and compression"))
    end
    if c isa Compressor2P
        for (port, energy) in ((1, internal(point, view, 5)), (3, internal(point, view, 6)),
                (3, across(point, view, 4)))
            p = across(point, view, port)
            if energy < two_phase_saturation_energies(c.fluid, p)[2] || energy > c.fluid.maximum_internal_energy_J_kg
                throw(DomainError((p, energy), "compressor inlet, ideal and discharge states must be vapor"))
            end
        end
    end
    surface = c.curve.surface
    if !isnothing(surface)
        corrected = speed / sqrt(compressor_factor(c, view, point))
        i, fraction = displacement_table_position(surface.speeds_rad_s, corrected)
        pressure = surface.pressure_ratio
        limit = pressure[i, end] + fraction * (pressure[i+1, end] - pressure[i, end])
        if corrected < first(surface.speeds_rad_s) * (1 - 1e-8) ||
                corrected > last(surface.speeds_rad_s) * (1 + 1e-8) || pb / pa > limit * (1 + 1e-8)
            throw(DomainError((corrected, pb / pa), "operating point outside compressor speed or pressure map"))
        end
        _, _, margin = compressor_tabulated(surface, corrected, pb / pa)
        outputs[view.outputs[1]] = margin
    end
    return nothing
end

"""
    CompressorG(; design_pressure_ratio=7.5, design_mass_flow_kg_s=33, ...)

기체 압축기. A·B와 회전축 R·케이스 C를 연결한다. 해석식 또는 회전수·β 표를 쓴다.
표를 선택하면 서지 여유를 내보낸다. 양의 유량과 회전수에서 압축하는 경우에 적용한다.
"""
struct CompressorG <: MappedCompressor
    curve::CompressorMap
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
end

function CompressorG(; area_A_m2=1, area_B_m2=1, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return CompressorG(CompressorMap(; kwargs...), area_a, area_b, DEFAULT_GAS)
end

with_domain_parameters(c::CompressorG, ports) = CompressorG(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::CompressorG) = (GAS_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::CompressorG) = (GAS_TWO_PORT_SUFFIXES..., "", "")
component_internals(::CompressorG) = 7
initial_internals(c::CompressorG) = push!(gas_two_port_start(c.gas), c.gas.atmospheric_temperature_K)

function limit_newton_step!(c::CompressorG, view, point, step)
    limit_gas_two_port_step!(step, c.gas, view)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

compressor_factor(c::CompressorG, view, point) =
    internal(point, view, 7) / c.curve.reference_temperature_K

evaluate!(residual, jacobian, c::CompressorG, view, point, mode) =
    evaluate_mapped_g!(residual, jacobian, c, view, point)

"""
    CompressorMA(; design_pressure_ratio=7.5, design_mass_flow_kg_s=33, ...)

습공기 압축기. A·B와 회전축 R·케이스 C를 연결한다. 해석식 또는 회전수·β 표를 쓴다.
표를 선택하면 서지 여유를 내보낸다. 양의 유량과 회전수에서 압축하는 경우에 적용한다.
"""
struct CompressorMA <: MappedCompressor
    curve::CompressorMap
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
end

function CompressorMA(; area_A_m2=1, area_B_m2=1, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return CompressorMA(CompressorMap(; kwargs...), area_a, area_b, DEFAULT_MOIST_AIR)
end

with_domain_parameters(c::CompressorMA, ports) = CompressorMA(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::CompressorMA) = (MOIST_AIR_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::CompressorMA) = (MOIST_AIR_TWO_PORT_SUFFIXES..., "", "")
component_internals(::CompressorMA) = 8
initial_internals(c::CompressorMA) = moist_air_source_start(c.air, 8)
limit_newton_step!(c::CompressorMA, view, point, step) = limit_moist_air_source_step!(step, c.air, view, 8)

compressor_factor(c::CompressorMA, view, point) =
    turbomachine_air_factor(c.air, c.curve, internal(point, view, 7), internal(point, view, 6))

evaluate!(residual, jacobian, c::CompressorMA, view, point, mode) =
    evaluate_mapped_ma!(residual, jacobian, c, view, point)

"""
    Compressor2P(; design_pressure_ratio=2.2, design_mass_flow_kg_s=0.2, ...)

2상 유체 압축기. A·B와 회전축 R·케이스 C를 연결한다. 해석식 또는 회전수·β 표를 쓴다.
표를 선택하면 서지 여유를 내보낸다. 양의 유량과 회전수에서 압축하는 경우에 적용한다.
"""
struct Compressor2P <: MappedCompressor
    curve::CompressorMap
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function Compressor2P(; area_A_m2=0.01, area_B_m2=0.01, design_mass_flow_kg_s=0.20,
        design_speed_rad_s=25000 * RPM_TO_RAD_S, design_pressure_ratio=2.2, peak_pressure_ratio=2.1,
        peak_mass_flow_kg_s=0.19, reference_temperature_K=373.15, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    curve = CompressorMap(; design_mass_flow_kg_s, design_speed_rad_s, design_pressure_ratio, peak_pressure_ratio,
        peak_mass_flow_kg_s, reference_temperature_K, kwargs...)
    return Compressor2P(curve, area_a, area_b, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(c::Compressor2P, ports) = Compressor2P(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::Compressor2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::Compressor2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::Compressor2P) = 6
limit_newton_step!(::Compressor2P, view, point, step) = limit_two_phase_source_step!(step, view, 6)

function initial_internals(c::Compressor2P)
    p = c.fluid.atmospheric_pressure_Pa
    vapor = two_phase_saturation_energies(c.fluid, p)[2]
    total = vapor + p * two_phase_state_volume(c.fluid, vapor, p)
    return [0.0, 0.0, 0.0, total, vapor, vapor]
end

compressor_factor(c::Compressor2P, view, point) =
    compressor_temperature(c.fluid, internal(point, view, 5), across(point, view, 1)) / c.curve.reference_temperature_K

evaluate!(residual, jacobian, c::Compressor2P, view, point, mode) =
    evaluate_mapped_2p!(residual, jacobian, c, view, point)

const COMPRESSOR_KEYS = (area_A=:area_A_m2, area_B=:area_B_m2, NDes=:design_speed_rad_s,
    piDes=:design_pressure_ratio, mdotDes=:design_mass_flow_kg_s, efficiencyType=:efficiency_spec,
    efficiencyValue=:efficiency, etaMax=:maximum_efficiency, etaMin=:minimum_efficiency,
    mdotMaxEff=:peak_mass_flow_kg_s, piMaxEff=:peak_pressure_ratio, a=:a, b=:b, k=:k, c=:c, d=:d,
    cCap=:gradient_across, dCap=:gradient_along, p_reference=:reference_pressure_Pa,
    T_reference=:reference_temperature_K, mechanical_efficiency=:mechanical_efficiency,
    omega_TLU=:corrected_speeds_rad_s, beta_TLU=:beta, pr_TLU=:pressure_ratios,
    mdot_TLU=:corrected_flows_kg_s, eta_TLU=:efficiencies, surge_line=:surge_line)
const COMPRESSOR_SYMBOLS = (:efficiency_spec, :surge_line)
register_network_component!("compressor_g", CompressorG, COMPRESSOR_KEYS; symbol_keywords=COMPRESSOR_SYMBOLS)
register_network_component!("compressor_ma", CompressorMA,
    merge(COMPRESSOR_KEYS, (RH_reference=:reference_relative_humidity,)); symbol_keywords=COMPRESSOR_SYMBOLS)
register_network_component!("compressor_2p", Compressor2P, COMPRESSOR_KEYS; symbol_keywords=COMPRESSOR_SYMBOLS)
