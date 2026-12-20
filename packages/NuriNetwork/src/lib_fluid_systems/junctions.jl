# 500l 정해진 유동 배치에서 T, Y, 십자 이음의 포트 손실과 혼합을 계산한다.
struct FluidJunction{Shape,N,F,R} <: Component
    areas_m2::NTuple{N,Float64}
    loss::NTuple{N,Float64}
    reference::Int
    critical_reynolds::Float64
    laminar_pressure_ratio::Float64
    fluid::F
    resistances::Union{Nothing,NTuple{3,R}}
end

"""
    TJunctionIL(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

등온 액체 T 이음이다. A–B가 주관, C가 가지관이다. Crane, 사용자 손실과 포트별 고정 저항을 지원한다.
질량 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const TJunctionIL = FluidJunction{:tee,3,IsothermalLiquidFluid,LocalResistanceIL}

"""
    YJunctionIL(; area_main_m2=0.01, area_side_m2=0.004, configuration=:converging_to_b, ...)

등온 액체 Y 이음이다. A–B가 주관, C가 가지관이다. B에서 분기하거나 B로 합류하는 사용자 손실을 쓴다.
질량 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const YJunctionIL = FluidJunction{:wye,3,IsothermalLiquidFluid,LocalResistanceIL}

"""
    CrossJunctionIL(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

등온 액체 십자 이음이다. A–C가 주관, B–D가 가지관이다. 분기·합류·직각·맞충돌의 사용자 손실을 쓴다.
질량 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C, D를 따른다.
"""
const CrossJunctionIL = FluidJunction{:cross,4,IsothermalLiquidFluid,LocalResistanceIL}

"""
    TJunctionTL(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

열액체 T 이음이다. A–B가 주관, C가 가지관이다. Crane, 사용자 손실과 포트별 고정 저항을 지원한다.
질량·에너지 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const TJunctionTL = FluidJunction{:tee,3,ThermalLiquidFluid,LocalResistanceTL}

"""
    YJunctionTL(; area_main_m2=0.01, area_side_m2=0.004, configuration=:converging_to_b, ...)

열액체 Y 이음이다. A–B가 주관, C가 가지관이다. B에서 분기하거나 B로 합류하는 사용자 손실을 쓴다.
질량·에너지 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const YJunctionTL = FluidJunction{:wye,3,ThermalLiquidFluid,LocalResistanceTL}

"""
    CrossJunctionTL(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

열액체 십자 이음이다. A–C가 주관, B–D가 가지관이다. 분기·합류·직각·맞충돌의 사용자 손실을 쓴다.
질량·에너지 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C, D를 따른다.
"""
const CrossJunctionTL = FluidJunction{:cross,4,ThermalLiquidFluid,LocalResistanceTL}

"""
    TJunctionMA(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

습공기 T 이음이다. A–B가 주관, C가 가지관이다. Crane, 사용자 손실과 포트별 고정 저항을 지원한다.
질량·에너지·수증기 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const TJunctionMA = FluidJunction{:tee,3,MoistAirProperties,LocalResistanceMA}

"""
    YJunctionMA(; area_main_m2=0.01, area_side_m2=0.004, configuration=:converging_to_b, ...)

습공기 Y 이음이다. A–B가 주관, C가 가지관이다. B에서 분기하거나 B로 합류하는 사용자 손실을 쓴다.
질량·에너지·수증기 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C를 따른다.
"""
const YJunctionMA = FluidJunction{:wye,3,MoistAirProperties,LocalResistanceMA}

"""
    CrossJunctionMA(; area_main_m2=0.01, area_side_m2=0.01, configuration=:diverging_from_a, ...)

습공기 십자 이음이다. A–C가 주관, B–D가 가지관이다. 분기·합류·직각·맞충돌의 사용자 손실을 쓴다.
질량·에너지·수증기 유량의 합은 0이다. 관성 없이 pᵢ − pᵣ = Kᵢ ṁᵢ √(ṁᵢ² + ṁₗ²)/(2ρ̄ Aᵢ²) [Pa]다.
배치 configuration은 고정한다. 면적 [m²]과 유입 질량 유량 [kg/s]은 포트 순서 A, B, C, D를 따른다.
"""
const CrossJunctionMA = FluidJunction{:cross,4,MoistAirProperties,LocalResistanceMA}

const ILJunction = Union{TJunctionIL, YJunctionIL, CrossJunctionIL}
const TLJunction = Union{TJunctionTL, YJunctionTL, CrossJunctionTL}
const MAJunction = Union{TJunctionMA, YJunctionMA, CrossJunctionMA}
const JUNCTION_SPLITS = (:diverging_from_a, :diverging_from_b, :diverging_from_c, :diverging_from_d)
const JUNCTION_MERGES = (:converging_to_a, :converging_to_b, :converging_to_c, :converging_to_d)
const JUNCTION_PERPENDICULAR = (:perpendicular_a, :perpendicular_b, :perpendicular_c, :perpendicular_d)
const JUNCTION_COLLIDING = (:colliding_to_branch, :colliding_to_main)

function junction_configuration(shape, mode)
    choices = if shape === :tee
        (JUNCTION_SPLITS[1:3]..., JUNCTION_MERGES[1:3]...)
    elseif shape === :wye
        (:diverging_from_b, :converging_to_b)
    else
        (JUNCTION_SPLITS..., JUNCTION_MERGES..., JUNCTION_PERPENDICULAR..., JUNCTION_COLLIDING...)
    end
    liquid_choice(mode, :configuration, choices)
    for group in (JUNCTION_SPLITS, JUNCTION_MERGES, JUNCTION_PERPENDICULAR, JUNCTION_COLLIDING)
        port = findfirst(isequal(mode), group)
        if !isnothing(port)
            return port
        end
    end
    throw(ArgumentError("invalid junction configuration"))
end

function junction_loss_pair(value, name)
    if isa(value, Real)
        coefficient = positive_liquid_parameter(value, name)
        return (coefficient, coefficient)
    end
    if (!isa(value, Tuple) && !isa(value, AbstractVector)) || length(value) != 2
        throw(ArgumentError("$name must be a positive number or a pair"))
    end
    return (positive_liquid_parameter(value[1], name), positive_liquid_parameter(value[2], name))
end

# 주관·가지관 방향이 바뀔 때 직진과 회전의 상대 위치도 함께 돌린다.
function cross_junction_losses(mode, ref, indexing; diverging_straight=1.12, diverging_turning=1.12,
        converging_straight=1.12, converging_turning=1.12, perpendicular_straight=1.12,
        perpendicular_turning_in=1.12, perpendicular_turning_out=1.12,
        colliding_straight=1.12, colliding_turning=1.12)
    # R2026a의 지정 초기 배치는 B, D가 기준일 때도 첫 원소를 쓴다. 문서의 방향별 벡터는 :by_axis다.
    liquid_choice(indexing, :coefficient_index, (:r2026a, :by_axis))
    index = indexing === :by_axis && iseven(ref) ? 2 : 1
    ds = junction_loss_pair(diverging_straight, :diverging_straight)[index]
    dt = junction_loss_pair(diverging_turning, :diverging_turning)[index]
    cs = junction_loss_pair(converging_straight, :converging_straight)[index]
    ct = junction_loss_pair(converging_turning, :converging_turning)[index]
    ps = junction_loss_pair(perpendicular_straight, :perpendicular_straight)[index]
    pin = junction_loss_pair(perpendicular_turning_in, :perpendicular_turning_in)[index]
    pout = junction_loss_pair(perpendicular_turning_out, :perpendicular_turning_out)[index]
    fs = junction_loss_pair(colliding_straight, :colliding_straight)[index]
    ft = junction_loss_pair(colliding_turning, :colliding_turning)[index]
    local_loss = if mode in JUNCTION_SPLITS
        (0.0, dt, ds, dt)
    elseif mode in JUNCTION_MERGES
        (0.0, ct, cs, ct)
    elseif mode in JUNCTION_PERPENDICULAR
        (0.0, pin, ps, pout)
    else
        (0.0, ft, fs, ft)
    end
    return ntuple(j -> local_loss[mod1(j - ref + 1, 4)], 4)
end

function three_way_losses(model, mode, ref, main, side; main_diverge=1.12, branch_diverge=1.12,
        main_converge=1.12, branch_converge=1.12, loss_a=1, loss_b=1, loss_c=1)
    md = positive_liquid_parameter(main_diverge, :main_diverge)
    bd = positive_liquid_parameter(branch_diverge, :branch_diverge)
    mc = positive_liquid_parameter(main_converge, :main_converge)
    bc = positive_liquid_parameter(branch_converge, :branch_converge)
    if model === :constant
        return (positive_liquid_parameter(loss_a, :loss_a), positive_liquid_parameter(loss_b, :loss_b),
            positive_liquid_parameter(loss_c, :loss_c))
    end
    if model === :crane
        straight = 20 * crane_friction_factor(sqrt(4 * main / π))
        branch = 60 * crane_friction_factor(sqrt(4 * side / π))
    elseif mode in JUNCTION_SPLITS
        straight = md
        branch = bd
    else
        straight = mc
        branch = bc
    end
    if ref == 3
        common = (straight + branch) / 2
        return (common, common, 0.0)
    end
    return ref == 1 ? (0.0, straight, branch) : (straight, 0.0, branch)
end

junction_default(::Type{IsothermalLiquidFluid}) = DEFAULT_ISOTHERMAL_LIQUID
junction_default(::Type{ThermalLiquidFluid}) = DEFAULT_THERMAL_LIQUID
junction_default(::Type{MoistAirProperties}) = DEFAULT_MOIST_AIR

function FluidJunction{S,N,F,R}(; area_main_m2=0.01, area_side_m2=S === :wye ? 0.004 : 0.01,
        loss_spec=S === :tee ? :crane : :custom, configuration=S === :wye ? :converging_to_b : :diverging_from_a,
        critical_reynolds=150, laminar_pressure_ratio=0.999, coefficient_index=:r2026a, kwargs...) where {S,N,F,R}
    main = positive_area_parameter(area_main_m2, :area_main_m2)
    side = positive_area_parameter(area_side_m2, :area_side_m2)
    areas = N == 4 ? (main, side, main, side) : (main, main, side)
    ref = junction_configuration(S, configuration)
    reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    ratio = check_laminar_pressure_ratio(laminar_pressure_ratio)
    specs = S === :tee ? (:crane, :custom, :constant) : (:custom,)
    model = liquid_choice(loss_spec, :loss_spec, specs)
    if S === :cross
        loss = cross_junction_losses(configuration, ref, coefficient_index; kwargs...)
    else
        loss = three_way_losses(model, configuration, ref, main, side; kwargs...)
    end
    # 고정 손실 방식은 중앙 절점에 국부 저항 세 개를 연결한 회로다.
    branches = if model === :constant
        transition = F === MoistAirProperties ? (; laminar_pressure_ratio=ratio) : (; critical_reynolds=reynolds)
        ntuple(i -> R(; area_m2=areas[i], forward_loss_coefficient=loss[i],
            reverse_loss_coefficient=loss[i], transition...), 3)
    else
        nothing
    end
    return FluidJunction{S,N,F,R}(areas, loss, ref, reynolds, ratio, junction_default(F), branches)
end

function with_domain_parameters(c::FluidJunction, ports)
    branches = isnothing(c.resistances) ? nothing :
        ntuple(i -> with_domain_parameters(c.resistances[i], ports), 3)
    return typeof(c)(c.areas_m2, c.loss, c.reference, c.critical_reynolds, c.laminar_pressure_ratio, ports[1], branches)
end

junction_ports(c, port) = ntuple(i -> port[mod1(i, length(port))], length(port) * length(c.areas_m2))
port_domains(c::ILJunction) = junction_ports(c, (IsothermalLiquid,))
port_domains(c::TLJunction) = junction_ports(c, TL_PORT)
port_domains(c::MAJunction) = junction_ports(c, MOIST_AIR_PORT)
port_node_suffixes(c::TLJunction) = junction_ports(c, TL_PORT_SUFFIXES)
port_node_suffixes(c::MAJunction) = junction_ports(c, MOIST_AIR_PORT_SUFFIXES)
is_linear(::FluidJunction) = false

junction_stride(::ILJunction) = 1
junction_stride(::TLJunction) = 2
junction_stride(::MAJunction) = 3
junction_count(c::ILJunction) = length(c.areas_m2)
junction_count(c::TLJunction) = 3 * length(c.areas_m2) + 1
junction_count(c::MAJunction) = 4 * length(c.areas_m2) + 2
junction_width(c::FluidJunction) = component_internals(c.resistances[1])
junction_width(::MAJunction) = 7

function component_internals(c::FluidJunction)
    if isnothing(c.resistances)
        return junction_count(c)
    end
    return junction_stride(c) + 3 * junction_width(c)
end

junction_start(c::ILJunction, n) = zeros(n)
function junction_start(c::TLJunction, n)
    # 질량 유량 n개, 에너지 유량 n개, 대류 온도 n개와 중앙 비내부에너지 [J/kg].
    return [zeros(2n); fill(c.fluid.atmospheric_temperature_K, n); tl_atmospheric_energy(c.fluid)]
end

function junction_start(c::MAJunction, n)
    # 질량·에너지·수증기 유량 각 n개, 중앙 전엔탈피 [J/kg]와 비습도, 포트별 유출 온도 [K].
    return [zeros(3n); moist_air_two_port_start(c.fluid)[4:5]; fill(c.fluid.atmospheric_temperature_K, n)]
end

function initial_internals(c::FluidJunction)
    if isnothing(c.resistances)
        return junction_start(c, length(c.areas_m2))
    end
    center = [nominal_across(port_domains(c)[i]) for i in 1:junction_stride(c)]
    branch = initial_internals(c.resistances[1])
    if c isa MAJunction
        append!(branch, fill(c.fluid.atmospheric_temperature_K, 2))
    end
    return [center; repeat(branch, 3)]
end

function junction_branch_view(c, view, j)
    stride = junction_stride(c)
    nodes = [view.nodes[((j-1)*stride+1):(j*stride)]; view.internals[1:stride]]
    width = junction_width(c)
    first_row = first(view.internals) + stride + (j - 1) * width
    return LocalView(nodes, first_row:(first_row+width-1), 1:0, 1:0, 1:0, 1:0)
end

function limit_newton_step!(c::FluidJunction, view, point, step)
    if !isnothing(c.resistances)
        for j in 1:3
            branch = junction_branch_view(c, view, j)
            limit_newton_step!(c.resistances[j], branch, point, step)
            if c isa MAJunction
                clip_newton_step!(step, branch.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
                clip_newton_step!(step, branch.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
            end
        end
    elseif c isa TLJunction
        n = length(c.areas_m2)
        clip_port_temperature_steps!(step, view, n)
        for j in 1:n
            clip_newton_step!(step, view.internals[2n+j], TL_NEWTON_TEMPERATURE_STEP_K)
        end
        clip_newton_step!(step, view.internals[3n+1], thermal_liquid_energy_step_limit(c.fluid))
    elseif c isa MAJunction
        n = length(c.areas_m2)
        clip_moist_air_port_steps!(step, view, n)
        for j in 1:n
            clip_newton_step!(step, view.internals[3n+2+j], TL_NEWTON_TEMPERATURE_STEP_K)
        end
        clip_newton_step!(step, view.internals[3n+1], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(c.fluid))
        clip_newton_step!(step, view.internals[3n+2], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    end
    return nothing
end

# 기준 포트의 손실은 0이다. 다른 포트에 대해 m√(m²+t²)=q의 유일한 해를 구한다.
# 제곱근 두 개를 빼지 않아 정지점에서도 유효 자릿수와 미분을 보존한다.
@inline function junction_flow(drop, density, threshold_squared, area, loss)
    q = 2 * density * area^2 * drop / loss
    return sqrt(2.0) * q / sqrt(sqrt(threshold_squared^2 + 4 * q^2) + threshold_squared)
end

function junction_momentum!(residual, jacobian, c, view, point, columns, pressures, density, threshold_squared)
    stride = junction_stride(c)
    ref = c.reference
    for j in eachindex(c.areas_m2)
        node = 1 + stride * (j - 1)
        row = view.internals[j]
        flow = internal(point, view, j)
        add_flow!(residual, view, node, flow)
        add_jacobian!(jacobian, port_node(view, node), row, 1.0)
        residual[view.internals[ref]] += flow
        add_jacobian!(jacobian, view.internals[ref], row, 1.0)
        if j != ref
            drop = pressures[j] - pressures[ref]
            predicted = junction_flow(drop, density, threshold_squared, c.areas_m2[j], c.loss[j])
            residual[row] += flow
            add_jacobian!(jacobian, row, row, 1.0)
            stamp_dual_rows!(residual, jacobian, (row,), columns, (-predicted,))
        end
    end
    return nothing
end

function junction_equations!(residual, jacobian, c::ILJunction, view, point, count::Val{N}) where {N}
    columns = ntuple(j -> port_node(view, j), count)
    pressures = seed_duals(ntuple(j -> across(point, view, j), count))
    density = sum(ntuple(j -> liquid_density_dual(c.fluid, pressures[j]), count)) / N
    viscosity = density * c.fluid.kinematic_viscosity_m2_s
    threshold_squared = π * minimum(c.areas_m2) * (c.critical_reynolds * viscosity / 2)^2
    junction_momentum!(residual, jacobian, c, view, point, columns, pressures, density, threshold_squared)
    return nothing
end

# 개별 포트의 에너지·수증기 유량을 절점 및 중앙 혼합 수지에 함께 더한다.
function junction_transport!(residual, jacobian, view, point, index, port, balance)
    value = internal(point, view, index)
    col = view.internals[index]
    add_flow!(residual, view, port, value)
    add_jacobian!(jacobian, port_node(view, port), col, 1.0)
    residual[view.internals[balance]] += value
    add_jacobian!(jacobian, view.internals[balance], col, 1.0)
    return value
end

function junction_equations!(residual, jacobian, c::TLJunction, view, point, count::Val{N}) where {N}
    rows = view.internals
    energy = internal(point, view, 3N + 1)
    for j in 1:N
        power = junction_transport!(residual, jacobian, view, point, N+j, 2j, 3N+1)
        cols = ConvectionColumns(rows[j], rows[N+j], rows[2N+j], rows[3N+1])
        conductance = port_conductance(c.fluid, c.areas_m2[j])
        evaluate_port_convection!(residual, jacobian, c.fluid, conductance, view, point, cols, 1.0,
            internal(point, view, j), power, internal(point, view, 2N+j), energy,
            rows[N+j], rows[2N+j], 2j-1, 2j)
    end
    columns = (ntuple(j -> port_node(view, 2j-1), count)..., ntuple(j -> rows[2N+j], count)...)
    variables = seed_duals((ntuple(j -> across(point, view, 2j-1), count)...,
        ntuple(j -> internal(point, view, 2N+j), count)...))
    pressures = ntuple(j -> variables[j], count)
    # 이음에서 각 포트의 대류 온도로 구한 물성은 단면적을 가중치로 평균한다.
    areas = c.areas_m2
    density = sum(ntuple(j -> areas[j] * tl_valid_property_dual(tl_density, c.fluid, pressures[j],
        variables[N+j]), count)) / sum(areas)
    viscosity = sum(ntuple(j -> areas[j] * tl_valid_property_dual(tl_dynamic_viscosity, c.fluid, pressures[j],
        variables[N+j]), count)) / sum(areas)
    threshold_squared = π * minimum(c.areas_m2) * (c.critical_reynolds * viscosity / 2)^2
    junction_momentum!(residual, jacobian, c, view, point, columns, pressures, density, threshold_squared)
    return nothing
end

# 습공기의 유출 온도는 정적 엔탈피와 포트의 운동 에너지로 정한다.
# 정적 엔탈피에는 해당 절점 비습도, 비체적에는 혼합부 비습도를 대입한다.
function junction_air_temperature(air, area, p, x, flow, enthalpy, humidity, temperature)
    static = moist_air_enthalpy(air, temperature, x)
    kinetic = moist_air_kinetic_term(air, p, temperature, humidity, flow, area)
    return (static + kinetic - enthalpy) / moist_air_enthalpy_scale(air)
end

function junction_air_transport!(residual, jacobian, c, view, point, count::Val{N}) where {N}
    rows = view.internals
    for j in 1:N
        power = junction_transport!(residual, jacobian, view, point, N+j, 3j-1, 3N+1)
        vapor = junction_transport!(residual, jacobian, view, point, 2N+j, 3j, 3N+2)
        cols = (port_node(view, 3j-2), port_node(view, 3j-1), port_node(view, 3j),
            rows[j], rows[N+j], rows[2N+j], rows[3N+1], rows[3N+2])
        args = seed_duals((across(point, view, 3j-2), across(point, view, 3j-1), across(point, view, 3j),
            internal(point, view, j), power, vapor, internal(point, view, 3N+1), internal(point, view, 3N+2)))
        convection = moist_air_port_convection(c.fluid, c.areas_m2[j], args...)
        stamp_dual_rows!(residual, jacobian, (rows[N+j], rows[2N+j]), cols, convection)
        index = 3N + 2 + j
        thermal_cols = (cols[1], cols[3], rows[j], rows[3N+1], rows[3N+2], rows[index])
        state = seed_duals((across(point, view, 3j-2), across(point, view, 3j), internal(point, view, j),
            internal(point, view, 3N+1), internal(point, view, 3N+2), internal(point, view, index)))
        equation = junction_air_temperature(c.fluid, c.areas_m2[j], state...)
        stamp_dual_rows!(residual, jacobian, (rows[index],), thermal_cols, (equation,))
    end
    return nothing
end

function junction_equations!(residual, jacobian, c::MAJunction, view, point, count::Val{N}) where {N}
    rows = view.internals
    junction_air_transport!(residual, jacobian, c, view, point, count)
    columns = (ntuple(j -> port_node(view, 3j-2), count)..., ntuple(j -> rows[3N+2+j], count)..., rows[3N+2])
    variables = seed_duals((ntuple(j -> across(point, view, 3j-2), count)...,
        ntuple(j -> internal(point, view, 3N+2+j), count)..., internal(point, view, 3N+2)))
    pressures = ntuple(j -> variables[j], count)
    areas = c.areas_m2
    density = sum(ntuple(j -> areas[j] * moist_air_node_density(c.fluid, pressures[j], variables[N+j],
        variables[end]), count)) / sum(areas)
    laminar_drop = sum(pressures) / N * (1 - c.laminar_pressure_ratio)
    threshold_squared = 2 * density * laminar_drop * minimum(c.areas_m2)^2
    junction_momentum!(residual, jacobian, c, view, point, columns, pressures, density, threshold_squared)
    return nothing
end

function junction_air_resistance!(residual, jacobian, branch, view, point)
    air = branch.air
    area = branch.area_m2
    add_moist_air_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    v = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    # 포트별 국부 저항의 유출 온도에는 저항 내부 비습도를 두 항에 모두 적용한다.
    outlet_a = junction_air_temperature(air, area, v[1], v[11], v[7], v[10], v[11], v[12])
    outlet_b = junction_air_temperature(air, area, v[4], v[11], -v[7], v[10], v[11], v[13])
    density = (moist_air_node_density(air, v[1], v[12], v[11]) +
        moist_air_node_density(air, v[4], v[13], v[11])) / 2
    mass = compressible_fitting_flow_law(v[1], v[4], v[7], density, area, branch.forward_loss_coefficient,
        branch.laminar_pressure_ratio)
    convection = moist_air_two_port_convection(air, area, v)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (mass, convection..., outlet_a, outlet_b))
    return nothing
end

function evaluate!(residual, jacobian, c::FluidJunction{S,N}, view, point, mode) where {S,N}
    if isnothing(c.resistances)
        junction_equations!(residual, jacobian, c, view, point, Val(N))
    else
        for j in 1:3
            branch = junction_branch_view(c, view, j)
            if c isa MAJunction
                junction_air_resistance!(residual, jacobian, c.resistances[j], branch, point)
            else
                evaluate!(residual, jacobian, c.resistances[j], branch, point, mode)
            end
        end
    end
    return nothing
end

const JUNCTION_COMMON = (area_main=:area_main_m2, junction_spec=:loss_spec, configuration=:configuration)
const JUNCTION_BRANCH = (; JUNCTION_COMMON..., area_branch=:area_side_m2, k_main_diverge=:main_diverge,
    k_branch_diverge=:branch_diverge, k_main_converge=:main_converge, k_branch_converge=:branch_converge)
const JUNCTION_TEE = (; JUNCTION_BRANCH..., loss_coeff_A=:loss_a, loss_coeff_B=:loss_b, loss_coeff_C=:loss_c)
const JUNCTION_CROSS = (; JUNCTION_COMMON..., area_side=:area_side_m2, coefficient_index=:coefficient_index,
    k_diverging_straight=:diverging_straight, k_diverging_turning=:diverging_turning,
    k_converging_straight=:converging_straight, k_converging_turning=:converging_turning,
    k_perpendicular_straight=:perpendicular_straight, k_perpendicular_turning_in=:perpendicular_turning_in,
    k_perpendicular_turning_out=:perpendicular_turning_out,
    k_colliding_straight=:colliding_straight, k_colliding_turning=:colliding_turning)
const JUNCTION_CHOICES = (:loss_spec, :configuration, :coefficient_index)
register_network_component!("t_junction_il", TJunctionIL,
    (; JUNCTION_TEE..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("y_junction_il", YJunctionIL,
    (; JUNCTION_BRANCH..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("cross_junction_il", CrossJunctionIL,
    (; JUNCTION_CROSS..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("t_junction_tl", TJunctionTL,
    (; JUNCTION_TEE..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("y_junction_tl", YJunctionTL,
    (; JUNCTION_BRANCH..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("cross_junction_tl", CrossJunctionTL,
    (; JUNCTION_CROSS..., Re_c=:critical_reynolds); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("t_junction_ma", TJunctionMA,
    (; JUNCTION_TEE..., B_lam=:laminar_pressure_ratio); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("y_junction_ma", YJunctionMA,
    (; JUNCTION_BRANCH..., B_lam=:laminar_pressure_ratio); symbol_keywords=JUNCTION_CHOICES)
register_network_component!("cross_junction_ma", CrossJunctionMA,
    (; JUNCTION_CROSS..., B_lam=:laminar_pressure_ratio); symbol_keywords=JUNCTION_CHOICES)
