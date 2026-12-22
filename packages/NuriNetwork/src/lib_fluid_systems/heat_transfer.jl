# 507a 두 열 포트와 네 물리 신호를 사용하는 열교환기 기본 부품.
struct TransferSurface
    first::Vector{Float64}
    second::Vector{Float64}
    values::Matrix{Float64}
end

function transfer_grid(values, name)
    axis = [liquid_parameter(x, name) for x in values]
    if length(axis) < 2 || first(axis) < 0 || !all(diff(axis) .> 0)
        throw(ArgumentError("$name must be a nonnegative increasing grid with at least two entries"))
    end
    return axis
end

function transfer_surface(first, second, table, name)
    rows = transfer_grid(first, :row_grid)
    cols = transfer_grid(second, :column_grid)
    values = machine_map_table(table, name, length(rows), length(cols))
    if minimum(values) < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return TransferSurface(rows, cols, values)
end

@inline function transfer_lookup(table::TransferSurface, x, y)
    return displacement_table_lookup(table.first, table.second, table.values, x, y)
end

"""
    SpecificDissipationHeatTransfer(; flow_1_kg_s, flow_2_kg_s, dissipation_W_K, ...)

H1과 H2 사이에 열을 전달한다. 네 입력은 CP1 [J/(kg K)], M1 [kg/s], CP2, M2 순서다.
제1 유량이 표의 행, 제2 유량이 열이다. 표의 단위는 W/K다.
Q = min(SD, C₁, C₂) (T₁ − T₂)로 두 유체 중 작은 열용량 유량까지 전달률을 제한한다.
"""
struct SpecificDissipationHeatTransfer <: Component
    table::TransferSurface
    threshold_kg_s::Float64
    check::Bool
end

function SpecificDissipationHeatTransfer(; flow_1_kg_s, flow_2_kg_s, dissipation_W_K,
        threshold_kg_s=1e-3, model=:standard, capacity_check=:limit)
    surface = transfer_surface(flow_1_kg_s, flow_2_kg_s, dissipation_W_K, :dissipation_W_K)
    threshold = positive_liquid_parameter(threshold_kg_s, :threshold_kg_s)
    style = liquid_choice(model, :model, (:standard, :simscape_r2026a))
    check = liquid_choice(capacity_check, :capacity_check, (:limit, :error))
    return SpecificDissipationHeatTransfer(surface, style === :standard ? 0.0 : threshold, check === :error)
end

function specific_dissipation(c::SpecificDissipationHeatTransfer, cp1, m1, cp2, m2)
    if cp1 <= 0 || cp2 <= 0 || !all(isfinite, (cp1, m1, cp2, m2))
        throw(DomainError((cp1, m1, cp2, m2), "finite mass flows and positive specific heats required"))
    end
    ξ = transfer_lookup(c.table, abs(m1), abs(m2))
    limit = min(cp1 * hypot(m1, c.threshold_kg_s), cp2 * hypot(m2, c.threshold_kg_s))
    if c.check && ξ > limit
        throw(DomainError(ξ, "specific dissipation exceeds heat capacity rate"))
    end
    return min(ξ, limit)
end

port_domains(::SpecificDissipationHeatTransfer) = (Thermal, Thermal)
component_inputs(::SpecificDissipationHeatTransfer) = 4
is_linear(::SpecificDissipationHeatTransfer) = false

function evaluate!(residual, jacobian, c::SpecificDissipationHeatTransfer, view, point, mode)
    values = ntuple(j -> input(point, view, j), 4)
    return evaluate_dissipator!(residual, jacobian, view, point, specific_dissipation(c, values...))
end

"""
    EffectivenessNTUHeatTransfer(; arrangement=:parallel_counter, wall_thermal_mass=false, ...)

H1과 H2의 온도차로부터 Q = ε Cmin (T₁ − T₂)를 계산한다.
입력 순서는 C1 [W/K], HC1 [W/(m² K)], C2, HC2다. 같은 흐름 부호는 병류다.
벽의 열을 저장하려면 두 면의 초기 온도를 지정하거나 초기 운전점
[T1, T2, C1, HC1, C2, HC2]를 주어 계산한다. 온도는 K다.
"""
struct EffectivenessNTUHeatTransfer <: Component
    arrangement::Symbol
    cross_flow::Symbol
    passes::Int
    curve::Union{Nothing,TransferSurface}
    wall_resistance_K_W::Float64
    area_m2::NTuple{2,Float64}
    fouling_K_W::NTuple{2,Float64}
    min_film_W_m2K::NTuple{2,Float64}
    compatible::Bool
    capacity_offset_W_K::Float64
    half_capacity_J_K::Float64
    initial_wall_K::NTuple{2,Float64}
end

function EffectivenessNTUHeatTransfer(; arrangement=:parallel_counter, cross_flow=:mixed_mixed,
        shell_passes=1, transfer_units=(), capacity_ratios=(), effectiveness=(), wall_resistance_K_W=0,
        area_1_m2=0.01, area_2_m2=0.01, fouling_1_K_m2_W=1e-4, fouling_2_K_m2_W=1e-4,
        minimum_coefficient_1=1, minimum_coefficient_2=1, wall_thermal_mass=false, wall_mass_kg=1,
        wall_specific_heat_J_kgK=490, initial_wall_K=(), initial_operating_point=(), model=:standard)
    shape = liquid_choice(arrangement, :arrangement, (:parallel_counter, :shell_tube, :cross, :table))
    cross = liquid_choice(cross_flow, :cross_flow, (:mixed_mixed, :unmixed_unmixed, :mixed_unmixed, :unmixed_mixed))
    style = liquid_choice(model, :model, (:standard, :simscape_r2026a))
    count = positive_liquid_parameter(shell_passes, :shell_passes)
    if !isinteger(count) || count > typemax(Int) - 1024
        throw(ArgumentError("shell_passes must be a positive integer"))
    end
    curve = nothing
    if shape === :table
        curve = transfer_surface(transfer_units, capacity_ratios, effectiveness, :effectiveness)
        if maximum(curve.values) > 1 || last(curve.second) > 1
            throw(ArgumentError("effectiveness and capacity ratio must be in [0,1]"))
        end
    elseif !all(isempty, (transfer_units, capacity_ratios, effectiveness))
        throw(ArgumentError("effectiveness table requires arrangement=:table"))
    end
    wall = nonnegative_valve_parameter(wall_resistance_K_W, :wall_resistance_K_W)
    area = (positive_area_parameter(area_1_m2, :area_1_m2), positive_area_parameter(area_2_m2, :area_2_m2))
    foul = (nonnegative_valve_parameter(fouling_1_K_m2_W, :fouling_1_K_m2_W) / area[1],
        nonnegative_valve_parameter(fouling_2_K_m2_W, :fouling_2_K_m2_W) / area[2])
    film = (positive_liquid_parameter(minimum_coefficient_1, :minimum_coefficient_1),
        positive_liquid_parameter(minimum_coefficient_2, :minimum_coefficient_2))
    if !isa(wall_thermal_mass, Bool)
        throw(ArgumentError("wall_thermal_mass must be boolean"))
    end
    mass = positive_liquid_parameter(wall_mass_kg, :wall_mass_kg)
    cp = positive_liquid_parameter(wall_specific_heat_J_kgK, :wall_specific_heat_J_kgK)
    compatible = style === :simscape_r2026a
    offset = compatible ? 0.1 / (1 / (area[1] * film[1]) + 1 / (area[2] * film[2])) : 0.0
    half = wall_thermal_mass ? mass * cp / 2 : 0.0
    if wall_thermal_mass && (!isfinite(half) || half <= 0)
        throw(ArgumentError("wall heat capacity must be finite and positive"))
    end
    if !all(isfinite, foul) || compatible && (!isfinite(offset) || offset <= 0)
        throw(ArgumentError("unrepresentable thermal resistance or capacity offset"))
    end
    params = (shape, cross, Int(count), curve, wall, area, foul, film, compatible, offset, half)
    if !isempty(initial_operating_point)
        if !wall_thermal_mass || !isempty(initial_wall_K) || length(initial_operating_point) != 6
            throw(ArgumentError("supply either two initial wall temperatures or [T1,T2,C1,HC1,C2,HC2]"))
        end
        seed = EffectivenessNTUHeatTransfer(params..., (293.15, 293.15))
        values = ntuple(j -> liquid_parameter(initial_operating_point[j], :initial_operating_point), 6)
        initial = heat_transfer_initial_wall(seed, values...)
    elseif isempty(initial_wall_K)
        initial = (293.15, 293.15)
    else
        if !wall_thermal_mass || length(initial_wall_K) != 2
            throw(ArgumentError("two initial temperatures require wall thermal mass"))
        end
        initial = ntuple(j -> positive_thermal_parameter(initial_wall_K[j], :initial_wall_K), 2)
    end
    return EffectivenessNTUHeatTransfer(params..., initial)
end

port_domains(::EffectivenessNTUHeatTransfer) = (Thermal, Thermal)
is_linear(::EffectivenessNTUHeatTransfer) = false
component_inputs(::EffectivenessNTUHeatTransfer) = 4
component_states(c::EffectivenessNTUHeatTransfer) = c.half_capacity_J_K > 0 ? 2 : 0
initial_states(c::EffectivenessNTUHeatTransfer) = c.half_capacity_J_K > 0 ? collect(c.initial_wall_K) : Float64[]

@inline function exchanger_direction(value, offset)
    if offset > 0
        return tanh(3 * value / offset)
    end
    return sign(value)
end

@inline function exchanger_effectiveness(c, ntu, ratio, alignment, first_smaller)
    if ntu <= 0
        return 0.0
    end
    if c.arrangement === :table
        return transfer_lookup(c.curve, ntu, ratio)
    end
    if ratio == 0 || ntu < eps(Float64)
        return -expm1(-ntu)
    end
    # R2026a에서 향류와 다중 셸 조합의 분모에 적용되는 용량비 보정.
    relative = c.compatible ? 0.999 * ratio : ratio
    gap = 1 - relative
    if c.arrangement === :parallel_counter
        coflow = -expm1(-ntu * (1 + ratio)) / (1 + ratio)
        e = -expm1(-ntu * gap)
        counter = gap == 0 ? 1 / (1 + 1 / ntu) : e / (gap + relative * e)
        return coflow * (1 + alignment) / 2 + counter * (1 - alignment) / 2
    elseif c.arrangement === :shell_tube
        x = hypot(1.0, ratio)
        single = 2 / (1 + ratio + x / tanh(0.5 * ntu * x))
        if c.passes == 1 || single == 1
            return single
        end
        if gap == 0
            return c.passes * single / (1 + (c.passes - 1) * single)
        end
        # 큰 셸 수에서 양의 거듭제곱을 만들지 않고 역수로 결합한다.
        e = -expm1(-c.passes * log1p(single * gap / (1 - single)))
        return e / (gap + relative * e)
    end
    if c.cross_flow === :mixed_mixed
        return 1 / (1 / (-expm1(-ntu)) + ratio / (-expm1(-ratio * ntu)) - 1 / ntu)
    elseif c.cross_flow === :unmixed_unmixed
        return -expm1(ntu^0.22 * expm1(-ratio * ntu^0.78) / ratio)
    elseif (c.cross_flow === :mixed_unmixed) == first_smaller
        return -expm1(expm1(-ratio * ntu) / ratio)
    end
    return -expm1(ratio * expm1(-ntu)) / ratio
end

function heat_transfer_point(c::EffectivenessNTUHeatTransfer, cap1, hc1, cap2, hc2)
    if !all(isfinite, (cap1, hc1, cap2, hc2))
        throw(DomainError((cap1, hc1, cap2, hc2), "nonfinite heat transfer input"))
    end
    film = (max(hc1, c.min_film_W_m2K[1]), max(hc2, c.min_film_W_m2K[2]))
    resistance = ntuple(j -> 1 / (film[j] * c.area_m2[j]) + c.fouling_K_W[j], 2)
    if minimum(resistance) <= 0 || !all(isfinite, resistance)
        throw(DomainError(resistance, "unrepresentable thermal resistance"))
    end
    offset = c.capacity_offset_W_K
    s1 = exchanger_direction(cap1, offset)
    s2 = exchanger_direction(cap2, offset)
    rates = (cap1 * s1, cap2 * s2)
    low, high = minmax(rates...)
    ratio = high + offset == 0 ? 1.0 : (low + offset) / (high + offset)
    ntu = low + offset == 0 ? 0.0 : 1 / ((low + offset) * (sum(resistance) + c.wall_resistance_K_W))
    ε = exchanger_effectiveness(c, ntu, ratio, s1 * s2, rates[1] <= rates[2])
    if !isfinite(ε)
        throw(DomainError(ε, "nonfinite exchanger effectiveness"))
    end
    film_effect = ntuple(2) do i
        rate = rates[i] + offset
        rate == 0 ? 1.0 : -expm1(-1 / (resistance[i] * rate))
    end
    films = ntuple(j -> film_effect[j] * rates[j], 2)
    return (; rates, films, film_effect, ntu, ratio, effectiveness=ε, transfer=ε * low)
end

function heat_transfer_initial_wall(c, t1, t2, cap1, hc1, cap2, hc2)
    if min(t1, t2) <= 0
        throw(DomainError((t1, t2), "initial absolute temperatures must be positive"))
    end
    point = heat_transfer_point(c, cap1, hc1, cap2, hc2)
    offset = c.capacity_offset_W_K
    power = point.effectiveness * (min(point.rates...) + offset) * (t1 - t2)
    first = point.film_effect[1] * (point.rates[1] + offset)
    second = point.film_effect[2] * (point.rates[2] + offset)
    wall = (first == 0 ? t1 : t1 - power / first, second == 0 ? t2 : t2 + power / second)
    if min(wall...) <= 0 || !all(isfinite, wall)
        throw(DomainError(wall, "inconsistent initial wall temperatures"))
    end
    return wall
end

function evaluate!(residual, jacobian, c::EffectivenessNTUHeatTransfer, view, point, mode)
    values = ntuple(j -> input(point, view, j), 4)
    rates = heat_transfer_point(c, values...)
    if c.half_capacity_J_K == 0
        return evaluate_dissipator!(residual, jacobian, view, point, rates.transfer)
    end
    for i in 1:2
        power = rates.films[i] * (across(point, view, i) - state(point, view, i))
        add_flow!(residual, view, i, power)
        add_jacobian!(jacobian, port_node(view, i), port_node(view, i), rates.films[i])
    end
    return nothing
end

function state_derivatives!(dx, c::EffectivenessNTUHeatTransfer, view, point, mode)
    if c.half_capacity_J_K > 0
        values = ntuple(j -> input(point, view, j), 4)
        rates = heat_transfer_point(c, values...)
        power = rates.transfer * across_difference(point, view)
        for i in 1:2
            into_wall = rates.films[i] * (across(point, view, i) - state(point, view, i))
            dx[view.states[i]] = (into_wall + (i == 1 ? -power : power)) / c.half_capacity_J_K
        end
    end
    return nothing
end

register_network_component!("specific_dissipation_heat_transfer", SpecificDissipationHeatTransfer,
    (mdot1_TLU=:flow_1_kg_s, mdot2_TLU=:flow_2_kg_s, SD_TLU=:dissipation_W_K,
        mdot_threshold=:threshold_kg_s, model=:model, capacity_check=:capacity_check);
    symbol_keywords=(:model, :capacity_check))
register_network_component!("effectiveness_ntu_heat_transfer", EffectivenessNTUHeatTransfer,
    (hex_type=:arrangement, cross_type=:cross_flow, shell_num=:shell_passes, NTU_TLU=:transfer_units,
        CR_TLU=:capacity_ratios, eff_TLU=:effectiveness, R_wall=:wall_resistance_K_W,
        heat_transfer_area_1=:area_1_m2, heat_transfer_area_2=:area_2_m2, fouling_factor_1=:fouling_1_K_m2_W,
        fouling_factor_2=:fouling_2_K_m2_W, min_heat_coeff_1=:minimum_coefficient_1,
        min_heat_coeff_2=:minimum_coefficient_2, wall_thermal_mass=:wall_thermal_mass, mass_wall=:wall_mass_kg,
        cp_wall=:wall_specific_heat_J_kgK, initial_wall_K=:initial_wall_K, initial_operating_point=:initial_operating_point,
        model=:model); symbol_keywords=(:arrangement, :cross_flow, :model))
