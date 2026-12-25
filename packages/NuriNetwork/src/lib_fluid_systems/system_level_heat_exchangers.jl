# 작업 508b: System-Level Heat Exchanger (G-G, TL-TL, TL-G).
# 원본은 보호된 .sscp라 공개 문서와 PC Simscape 블랙박스 탐침 (2026-12-23)으로 식을 맞췄다
# (docs/tasks/508b-system-level-heat-exchangers.md).
#
# 쪽마다 한 몸체: 내부 압력 p 하나와 구간 온도 T_1, T_2, T_3 (N = 3 구간, 구간 부피 V/N).
# - 구간 경계 k (A에서 0, B에서 N)의 유량은 포트 유량 사이에서 선형이다: ṁ_k = ṁ_A − (k/N)(ṁ_A + ṁ_B).
# - 구간 j의 열: Q_j = UA_j (T_w,j − T̄_j), T̄_j = (T_in,j + T_j) / 2. T_in,j는 풍상 쪽 값
#   (구간 1은 포트 안쪽 온도 T_A, 구간 N은 T_B, 그 밖은 이웃 구간 온도).
# - UA_j = G Nu k̄ / N, Nu = (Nu_lam^n + (a Re^b Pr̄^c)^n)^(1/n), Re = |ṁ̄_j| D / (S μ̄),
#   S = 포트 A의 면적, D = √(4 S / π), 물성 x̄ = (x(T_in,j) + x(T_j)) / 2. G는 명목점의 정상 3구간 모델에서 |Q| = Q_nominal이 되게 맞춘다.
# - 벽: 구간마다 Q_1,j + Q_2,j = 0 (벽 열용량 없음).
# - 압력 손실: p_X − p = K ṁ_X √(ṁ_X² + ṁ_th²) / (4 ρ̄), ρ̄ = (ρ(T_A, p) + ρ(T_B, p)) / 2, ṁ_th = 1e-4 ṁ_nominal.
#   K는 명목점 (ρ̄ = 명목 입구·출구 온도의 밀도 평균, 압력 p_in − Δp/2)에서 Δp_nominal이 되게 맞춘다.
# - 포트 안쪽 상태 T_X는 포트 대류의 안쪽 상태다: 들어오는 몫 s = ṁ⁺/M로
#   e(T_X) = s e_node + (1 − s) e(T_end) (e: 기체는 전엔탈피 h + v²/2, 열액체는 엔탈피 h).
# - 기체는 구간 사이 흐름도 전엔탈피 h + (ṁ/(ρ S))²/2를 나른다 (S = 포트 면적 평균).

const SYSTEM_LEVEL_SEGMENTS = 3
const SYSTEM_LEVEL_FLOW_ARRANGEMENTS = (:counter, :parallel)
# 쪽 하나의 내부 미지수: (ṁ_A, Φ_A, T_out,A, ṁ_B, Φ_B, T_out,B, T_A, T_B).
const SYSTEM_LEVEL_SIDE_INTERNALS = 8

"""
    SystemLevelSide

System-Level 열교환기의 한 쪽이다. 기체 쪽은 `fluid`가 `GasProperties`, 열액체 쪽은 `ThermalLiquidFluid`다.
부피 [m³], 포트 면적 [m²], 명목 유량 [kg/s], 손실 계수 K, Nusselt 계수 (a, b, c), 층류 Nu와 섞음 지수 n,
맞춘 형상 배율 G [m], 시작 상태를 가진다.
"""
struct SystemLevelSide{F}
    volume_m3::Float64
    area_A_m2::Float64
    area_B_m2::Float64
    nominal_mass_flow_kg_s::Float64
    loss_coefficient::Float64
    nusselt_a::Float64
    nusselt_b::Float64
    nusselt_c::Float64
    laminar_nusselt::Float64
    blend_exponent::Float64
    geometry_factor::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    fluid::F
end

const SystemLevelSideG = SystemLevelSide{<:GasProperties}
const SystemLevelSideTL = SystemLevelSide{ThermalLiquidFluid}

"""
    SystemLevelHeatExchanger

System-Level Heat Exchanger다 (`SystemLevelHeatExchangerGG`, `SystemLevelHeatExchangerTLTL`,
`SystemLevelHeatExchangerTLG`로 만든다). 포트 (A1, A1 에너지, B1, B1 에너지, A2, A2 에너지, B2, B2 에너지),
상태 (p₁, T₁,₁..T₁,₃, p₂, T₂,₁..T₂,₃), 출력 (Q₁, Q₂) [W] (유체로 들어가는 열)이다. 식은 파일 머리말을 본다.
"""
struct SystemLevelHeatExchanger{S1, S2} <: Component
    side_1::S1
    side_2::S2
end

# ---- 물성 (이중수 가능). 기체 물성은 상수 c_p, μ, k다.

side_density(side::SystemLevelSideG, T, pressure) = gas_density(side.fluid, T, pressure)
side_enthalpy(side::SystemLevelSideG, T, pressure) = gas_enthalpy(side.fluid, T)
side_specific_heat(side::SystemLevelSideG, T, pressure) = gas_specific_heat(side.fluid)
side_viscosity(side::SystemLevelSideG, T, pressure) = gas_dynamic_viscosity(side.fluid)
side_conductivity(side::SystemLevelSideG, T, pressure) = gas_conductivity(side.fluid)
side_kinetic(side::SystemLevelSideG, mass_flow, density, area) = (mass_flow / (area * density))^2 / 2

side_density(side::SystemLevelSideTL, T, pressure) = system_level_tl_property(tl_density, side.fluid, T, pressure)
side_internal_energy(side::SystemLevelSideTL, T, pressure) =
    system_level_tl_property(tl_internal_energy, side.fluid, T, pressure)
side_enthalpy(side::SystemLevelSideTL, T, pressure) =
    side_internal_energy(side, T, pressure) + pressure / side_density(side, T, pressure)
side_specific_heat(side::SystemLevelSideTL, T, pressure) = system_level_tl_property(tl_specific_heat, side.fluid, T, pressure)
side_viscosity(side::SystemLevelSideTL, T, pressure) = system_level_tl_property(tl_dynamic_viscosity, side.fluid, T, pressure)
side_conductivity(side::SystemLevelSideTL, T, pressure) = system_level_tl_property(tl_conductivity, side.fluid, T, pressure)
side_kinetic(side::SystemLevelSideTL, mass_flow, density, area) = zero(mass_flow)

side_prandtl(side::SystemLevelSide, T, pressure) =
    side_specific_heat(side, T, pressure) * side_viscosity(side, T, pressure) / side_conductivity(side, T, pressure)

"""
    system_level_tl_property(property, fluid, T, p)

열액체 물성 표 값 `property(fluid, T, p)`를 T, p의 이중수로 돌려준다
(∂x = ∂x/∂T ∂T + ∂x/∂p ∂p). T, p가 실수이면 실수 값을 돌려준다.
"""
@inline function system_level_tl_property(property, fluid, T, pressure)
    return system_level_tl_dual(property(fluid, dual_value(T), dual_value(pressure)), T, pressure)
end

system_level_tl_dual(result, T, pressure) = result.value
system_level_tl_dual(result, T::LocalDual{N}, pressure) where {N} =
    LocalDual{N}(result.value, scale_partials(result.slope_T, T.partials))
system_level_tl_dual(result, T, pressure::LocalDual{N}) where {N} =
    LocalDual{N}(result.value, scale_partials(result.slope_p, pressure.partials))
system_level_tl_dual(result, T::LocalDual{N}, pressure::LocalDual{N}) where {N} =
    LocalDual{N}(result.value, combine_partials(result.slope_T, T.partials, result.slope_p, pressure.partials))

# ---- 열전달

"""
    system_level_nusselt(side, reynolds, prandtl)

Nu = (Nu_lam^n + (a Re^b Pr^c)^n)^(1/n)이다.
"""
function system_level_nusselt(side::SystemLevelSide, reynolds, prandtl)
    turbulent = side.nusselt_a * reynolds^side.nusselt_b * prandtl^side.nusselt_c
    exponent = side.blend_exponent
    return (side.laminar_nusselt^exponent + turbulent^exponent)^(1 / exponent)
end

# Re = √(ṁ² + 1e-24) D / (S μ), S는 포트 A의 면적, D = √(4 S / π)는 같은 면적의 원 지름이다.
function system_level_reynolds(side::SystemLevelSide, mass_flow, viscosity)
    area = side.area_A_m2
    diameter = sqrt(4 * area / pi)
    return sqrt(mass_flow^2 + 1e-24) * diameter / (area * viscosity)
end

"""
    system_level_segment_conductance(side, mass_flow, inlet_K, segment_K, pressure)

구간 하나의 UA = G Nu k̄ / N [W/K]다. 물성 x̄는 구간 입구 온도와 구간 온도 값의 평균이다.
"""
function system_level_segment_conductance(side::SystemLevelSide, mass_flow, inlet_K, segment_K, pressure)
    viscosity = (side_viscosity(side, inlet_K, pressure) + side_viscosity(side, segment_K, pressure)) / 2
    conductivity = (side_conductivity(side, inlet_K, pressure) + side_conductivity(side, segment_K, pressure)) / 2
    prandtl = (side_prandtl(side, inlet_K, pressure) + side_prandtl(side, segment_K, pressure)) / 2
    nusselt = system_level_nusselt(side, system_level_reynolds(side, mass_flow, viscosity), prandtl)
    return side.geometry_factor * nusselt * conductivity / SYSTEM_LEVEL_SEGMENTS
end

# 매끈한 풍상 무게 (구간 경계 유량 기준, 문턱 1e-4 ṁ_nominal).
system_level_weight(side::SystemLevelSide, mass_flow) =
    heat_exchanger_upwind_weight(mass_flow, 1e-4 * side.nominal_mass_flow_kg_s)

# 한 쪽의 구간 값 (UA_j, T̄_j): 구간 입구 온도는 풍상 쪽 값이다.
function system_level_segments(side::SystemLevelSide, flow_A, flow_B, port_A_K, port_B_K, temperatures, pressure)
    n = SYSTEM_LEVEL_SEGMENTS
    boundary(k) = flow_A - (k / n) * (flow_A + flow_B)
    return ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        mean_flow = (boundary(segment - 1) + boundary(segment)) / 2
        weight = system_level_weight(side, mean_flow)
        upstream_A = segment == 1 ? port_A_K : zero(port_A_K) + temperatures[segment - 1]
        upstream_B = segment == n ? port_B_K : zero(port_B_K) + temperatures[segment + 1]
        inlet = weight * upstream_A + (1 - weight) * upstream_B
        conductance = system_level_segment_conductance(side, mean_flow, inlet, temperatures[segment], pressure)
        (conductance, (inlet + temperatures[segment]) / 2)
    end
end

# ---- 명목점 맞춤 (정상 3구간 모델)

with_geometry(side::SystemLevelSide, geometry) = SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2,
    side.nominal_mass_flow_kg_s, side.loss_coefficient, side.nusselt_a, side.nusselt_b, side.nusselt_c,
    side.laminar_nusselt, side.blend_exponent, geometry, side.initial_pressure_Pa, side.initial_temperature_K,
    side.fluid)

"""
    system_level_steady_heat(sides, flows, inlets_K, pressures, orders)

정상 3구간 모델에서 쪽 1로 들어가는 열 Q₁ = ṁ₁ (h(T_out) − h(T_in)) [W]다. 쪽마다 유량 ṁ > 0이
`orders` 순서의 구간을 지난다. 구간 식 ṁ (h(T_up) − h(T_j)) + UA_j (T_w,j − (T_up + T_j)/2) = 0,
벽 식 Σ UA (T_w,j − T̄_j) = 0을 UA와 할선 c_p를 고정한 선형 연립으로 풀고 되풀이한다.
"""
system_level_steady_heat(sides, flows, inlets_K, pressures, orders) =
    first(system_level_steady_solution(sides, flows, inlets_K, pressures, orders))

# 정상 3구간 모델의 (Q₁ [W], 쪽마다 구간 온도 [K]).
function system_level_steady_solution(sides, flows, inlets_K, pressures, orders)
    n = SYSTEM_LEVEL_SEGMENTS
    temperatures = [fill(Float64(inlets_K[index]), n) for index in 1:2]
    heat = 0.0
    for _ in 1:200
        matrix = zeros(3n, 3n)
        rhs = zeros(3n)
        for index in 1:2
            side = sides[index]
            pressure = pressures[index]
            upstream_K = inlets_K[index]
            upstream_column = 0
            for segment in orders[index]
                own_row = (index - 1) * n + segment
                wall_row = 2n + segment
                segment_K = temperatures[index][segment]
                conductance = system_level_segment_conductance(side, flows[index], upstream_K, segment_K, pressure)
                # 할선 c_p = (h(T_up) − h(T_j)) / (T_up − T_j) (같은 온도면 접선).
                difference = upstream_K - segment_K
                secant = abs(difference) > 1e-9 ?
                    (side_enthalpy(side, upstream_K, pressure) - side_enthalpy(side, segment_K, pressure)) / difference :
                    side_specific_heat(side, segment_K, pressure)
                capacity = flows[index] * secant
                # 구간 식: C (T_up − T_j) + UA (T_w − T_up/2 − T_j/2) = 0.
                matrix[own_row, own_row] -= capacity + conductance / 2
                matrix[own_row, wall_row] += conductance
                # 벽 식: UA (T_w − T_up/2 − T_j/2) 합 = 0.
                matrix[wall_row, own_row] -= conductance / 2
                matrix[wall_row, wall_row] += conductance
                if upstream_column == 0
                    rhs[own_row] -= (capacity - conductance / 2) * inlets_K[index]
                    rhs[wall_row] += conductance / 2 * inlets_K[index]
                else
                    matrix[own_row, upstream_column] += capacity - conductance / 2
                    matrix[wall_row, upstream_column] -= conductance / 2
                end
                upstream_K = segment_K
                upstream_column = own_row
            end
        end
        solution = matrix \ rhs
        change = 0.0
        for index in 1:2
            for segment in 1:n
                updated = solution[(index - 1) * n + segment]
                change = max(change, abs(updated - temperatures[index][segment]))
                temperatures[index][segment] = updated
            end
        end
        outlet_K = temperatures[1][last(orders[1])]
        heat = flows[1] * (side_enthalpy(sides[1], outlet_K, pressures[1]) -
                           side_enthalpy(sides[1], inlets_K[1], pressures[1]))
        if change < 1e-12
            break
        end
    end
    return heat, temperatures
end

"""
    system_level_nominal_heats(side_1, side_2, heat_W, inlets)

명목 UA를 셀 때 두 쪽이 받는 열 (Q₁, Q₂) [W]다. 뜨거운 쪽은 Q_nominal을 잃고 찬 쪽은 얻는다.
"""
function system_level_nominal_heats(side_1, side_2, heat_W, inlets)
    if system_level_inlet_temperature(side_1, inlets[1]) > system_level_inlet_temperature(side_2, inlets[2])
        return (-heat_W, heat_W)
    end
    return (heat_W, -heat_W)
end

"""
    system_level_unit_conductances(sides, heat_W, flows, inlets, pressures)

두 쪽의 명목 UA / N (G = 1) [W/K]다. 블록 전체를 명목 입구에서 명목 출구 (Q_nominal을 주고받은 상태)까지의
한 구간으로 보고 센다.
"""
function system_level_unit_conductances(sides, heat_W, flows, inlets, pressures)
    difference_K = abs(system_level_inlet_temperature(sides[1], inlets[1]) -
                       system_level_inlet_temperature(sides[2], inlets[2]))
    for index in 1:2
        if heat_W > system_level_heat_limit(sides[index], flows[index], inlets[index], pressures[index], difference_K)
            throw(ArgumentError("nominal heat transfer $heat_W W is not reachable"))
        end
    end
    heats = system_level_nominal_heats(sides[1], sides[2], heat_W, inlets)
    return ntuple(index -> system_level_unit_conductance(with_geometry(sides[index], 1.0), flows[index],
        inlets[index], heats[index], pressures[index]), 2)
end

# 정상 3구간 모델이 낼 수 있는 가장 큰 열 [W]의 상한. 구간의 산술 평균 온도 때문에 ṁ c_p ΔT의 두 배까지 간다.
system_level_heat_limit(side::SystemLevelSide, flow, inlet, pressure, difference_K) =
    2 * system_level_capacity(side, flow, inlet, pressure) * difference_K

# 명목 UA / N (G = 1): 쪽 하나가 입구 상태에서 열 heat_W를 받는다.
function system_level_unit_conductance(side::SystemLevelSide, flow, inlet, heat_W, pressure)
    outlet_K = system_level_outlet(side, inlet[1], pressure, heat_W / flow)
    return system_level_segment_conductance(side, flow, inlet[1], outlet_K, pressure)
end

"""
    system_level_fit_geometry(sides, heat_W, flows, inlets_K, pressures, arrangement)

명목점에서 |Q| = Q_nominal이 되는 형상 배율 (G₁, G₂)를 이분법으로 찾는다. 두 쪽의 명목 UA
(명목 입구와 출구의 물성 평균)가 같게 G₁:G₂를 정한다. `:counter`는 쪽 2가 구간 N → 1로 흐른다.
"""
function system_level_fit_geometry(sides, heat_W, flows, inlets_K, pressures, arrangement)
    n = SYSTEM_LEVEL_SEGMENTS
    orders = (collect(1:n), arrangement === :parallel ? collect(1:n) : collect(n:-1:1))
    unit = system_level_unit_conductances(sides, heat_W, flows, map(tuple, inlets_K), pressures)
    # 구간 UA가 두 쪽 모두 conductance가 되는 형상 배율.
    geometry(conductance) = (conductance / unit[1], conductance / unit[2])
    function transferred(conductance)
        scaled = ntuple(index -> with_geometry(sides[index], geometry(conductance)[index]), 2)
        return abs(system_level_steady_heat(scaled, flows, inlets_K, pressures, orders))
    end
    capacity = min(flows[1] * side_specific_heat(sides[1], inlets_K[1], pressures[1]),
        flows[2] * side_specific_heat(sides[2], inlets_K[2], pressures[2]))
    low = 1e-9 * capacity
    high = capacity
    while transferred(high) < heat_W
        high *= 2
        if high > 1e9 * capacity
            throw(ArgumentError("nominal heat transfer $heat_W W is not reachable"))
        end
    end
    for _ in 1:100
        middle = sqrt(low * high)
        if transferred(middle) < heat_W
            low = middle
        else
            high = middle
        end
    end
    return geometry(sqrt(low * high))
end

# ---- 생성

function system_level_side(fluid; volume_m3, area_A_m2, area_B_m2, nominal_mass_flow_kg_s, nusselt_a, nusselt_b,
        nusselt_c, laminar_nusselt, blend_exponent, initial_pressure_Pa, initial_temperature_K)
    return SystemLevelSide(positive_liquid_parameter(volume_m3, :volume_m3),
        positive_liquid_parameter(area_A_m2, :area_A_m2), positive_liquid_parameter(area_B_m2, :area_B_m2),
        positive_liquid_parameter(nominal_mass_flow_kg_s, :mdot_nominal_kg_s), 0.0,
        positive_liquid_parameter(nusselt_a, :a), liquid_parameter(nusselt_b, :b), liquid_parameter(nusselt_c, :c),
        positive_liquid_parameter(laminar_nusselt, :laminar_nusselt),
        positive_liquid_parameter(blend_exponent, :blend_exponent), 1.0,
        positive_liquid_parameter(initial_pressure_Pa, :p_init_Pa),
        positive_liquid_parameter(initial_temperature_K, :T_init_K), fluid)
end

# 손실 계수 K를 넣은 쪽: Δp_nominal = 2 K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄).
function with_loss_fit(side::SystemLevelSide, nominal_pressure_drop_Pa, middle_pressure_Pa, inlet_K, outlet_K)
    flow = side.nominal_mass_flow_kg_s
    density = (side_density(side, inlet_K, middle_pressure_Pa) + side_density(side, outlet_K, middle_pressure_Pa)) / 2
    threshold = 1e-4 * flow
    loss_coefficient = 2 * density * nominal_pressure_drop_Pa / (flow * sqrt(flow^2 + threshold^2))
    return SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2, flow, loss_coefficient, side.nusselt_a,
        side.nusselt_b, side.nusselt_c, side.laminar_nusselt, side.blend_exponent, side.geometry_factor,
        side.initial_pressure_Pa, side.initial_temperature_K, side.fluid)
end

# 명목 출구 온도: h(T_out) = h(T_in) + Δh (Newton 되풀이).
function system_level_outlet(side::SystemLevelSide, inlet_K, pressure, enthalpy_change)
    target = side_enthalpy(side, inlet_K, pressure) + enthalpy_change
    temperature = inlet_K
    for _ in 1:50
        temperature -= (side_enthalpy(side, temperature, pressure) - target) /
                       side_specific_heat(side, temperature, pressure)
    end
    return temperature
end

function system_level_heat_exchanger(sides, arrangement, heat_nominal_W, delta_p_nominal_Pa, p_in_nominal_Pa,
        T_in_nominal_K)
    arrangement = liquid_choice(arrangement, :flow_arrangement, SYSTEM_LEVEL_FLOW_ARRANGEMENTS)
    heat = positive_liquid_parameter(heat_nominal_W, :heat_nominal_W)
    drops = ntuple(index -> positive_liquid_parameter(delta_p_nominal_Pa[index], :delta_p_nominal_Pa), 2)
    middle = ntuple(index -> positive_liquid_parameter(p_in_nominal_Pa[index], :p_in_nominal_Pa) - drops[index] / 2, 2)
    inlets = ntuple(index -> positive_liquid_parameter(T_in_nominal_K[index], :T_in_nominal_K), 2)
    flows = ntuple(index -> sides[index].nominal_mass_flow_kg_s, 2)
    geometry = system_level_fit_geometry(sides, heat, flows, inlets, middle, arrangement)
    # 뜨거운 쪽은 Q만큼 엔탈피를 잃는다.
    direction = sign(inlets[2] - inlets[1])
    outlets = (system_level_outlet(sides[1], inlets[1], middle[1], direction * heat / flows[1]),
        system_level_outlet(sides[2], inlets[2], middle[2], -direction * heat / flows[2]))
    fitted = ntuple(index -> with_loss_fit(with_geometry(sides[index], geometry[index]), drops[index], middle[index],
        inlets[index], outlets[index]), 2)
    return SystemLevelHeatExchanger(fitted[1], fitted[2])
end

const SYSTEM_LEVEL_SIDE_KEYWORDS = ("volume_#_m3", "area_A#_m2", "area_B#_m2", "mdot_nominal_#_kg_s", "a_#", "b_#",
    "c_#", "p_init_#_Pa", "T_init_#_K", "delta_p_nominal_#_Pa", "p_in_nominal_#_Pa", "T_in_nominal_#_K")

side_keyword(name, index) = Symbol(replace(name, "#" => string(index)))

const SYSTEM_LEVEL_KEYWORDS = Set(vcat([:flow_arrangement, :heat_nominal_W, :T_out_nominal_1_K, :laminar_nusselt,
        :blend_exponent],
    [side_keyword(name, index) for index in 1:2 for name in SYSTEM_LEVEL_SIDE_KEYWORDS]))

function system_level_keywords_side(fluid, index, keywords, default_volume)
    pick(name, default) = get(keywords, side_keyword(name, index), default)
    return system_level_side(fluid; volume_m3=pick("volume_#_m3", default_volume),
        area_A_m2=pick("area_A#_m2", 0.01), area_B_m2=pick("area_B#_m2", 0.01),
        nominal_mass_flow_kg_s=pick("mdot_nominal_#_kg_s", 0.1), nusselt_a=pick("a_#", 0.023),
        nusselt_b=pick("b_#", 0.8), nusselt_c=pick("c_#", 0.33),
        laminar_nusselt=get(keywords, :laminar_nusselt, 3.66), blend_exponent=get(keywords, :blend_exponent, 2.5),
        initial_pressure_Pa=pick("p_init_#_Pa", 101325.0), initial_temperature_K=pick("T_init_#_K", 293.15))
end

function system_level_build(fluids, default_volumes, default_drops, keywords)
    for key in keys(keywords)
        if key ∉ SYSTEM_LEVEL_KEYWORDS
            throw(ArgumentError("unknown System-Level heat exchanger keyword $key"))
        end
    end
    sides = ntuple(index -> system_level_keywords_side(fluids[index], index, keywords, default_volumes[index]), 2)
    pick(name, index, default) = get(keywords, side_keyword(name, index), default)
    drops = ntuple(index -> pick("delta_p_nominal_#_Pa", index, default_drops[index]), 2)
    pressures = ntuple(index -> pick("p_in_nominal_#_Pa", index, 101325.0), 2)
    inlets = (pick("T_in_nominal_#_K", 1, 333.15), pick("T_in_nominal_#_K", 2, 293.15))
    heat = get(keywords, :heat_nominal_W, 1000.0)
    # 명목 출구 온도로 주면 Q_nominal = ṁ₁ |h(T_in,1, p_in) − h(T_out,1, p_in − Δp)|.
    if haskey(keywords, :T_out_nominal_1_K)
        outlet_pressure = pressures[1] - drops[1]
        change = side_enthalpy(sides[1], inlets[1], pressures[1]) -
                 side_enthalpy(sides[1], keywords[:T_out_nominal_1_K], outlet_pressure)
        heat = sides[1].nominal_mass_flow_kg_s * abs(change)
    end
    return system_level_heat_exchanger(sides, get(keywords, :flow_arrangement, :counter), heat, drops, pressures,
        inlets)
end

"""
    SystemLevelHeatExchangerGG(; gas=DEFAULT_GAS, keywords...)

System-Level Heat Exchanger (G-G)다. 기본 부피 0.1 m³, Δp_nominal 1 kPa (Simscape 대화 상자 기본값).
쪽 i (1, 2)의 키워드: `mdot_nominal_i_kg_s=0.1`, `delta_p_nominal_i_Pa`, `p_in_nominal_i_Pa=101325`,
`T_in_nominal_i_K` (333.15, 293.15), `volume_i_m3`, `area_Ai_m2=0.01`, `area_Bi_m2=0.01`, `p_init_i_Pa=101325`,
`T_init_i_K=293.15`, `a_i=0.023`, `b_i=0.8`, `c_i=0.33`. 공통: `flow_arrangement=:counter` (`:parallel`),
`heat_nominal_W=1000` (또는 `T_out_nominal_1_K`), `laminar_nusselt=3.66`, `blend_exponent=2.5`.
명목점 맞춤은 `gas`로 하고, 회로망에서는 연결 묶음의 Gas Properties (G)를 쓴다. 식은 `SystemLevelHeatExchanger`.
"""
SystemLevelHeatExchangerGG(; gas=DEFAULT_GAS, keywords...) =
    system_level_build((gas, gas), (0.1, 0.1), (1000.0, 1000.0), Dict(keywords))

"""
    SystemLevelHeatExchangerTLTL(; fluid=water_thermal_liquid_predefined(), fluid_1=fluid, fluid_2=fluid, keywords...)

System-Level Heat Exchanger (TL-TL)다. 기본 부피 0.001 m³, Δp_nominal 10 kPa. 키워드는
`SystemLevelHeatExchangerGG`와 같다. 명목점 맞춤은 `fluid_1`, `fluid_2`로 하고, 회로망에서는 연결 묶음의 물성을 쓴다.
"""
function SystemLevelHeatExchangerTLTL(; fluid=water_thermal_liquid_predefined(), fluid_1=fluid, fluid_2=fluid,
        keywords...)
    return system_level_build((fluid_1, fluid_2), (0.001, 0.001), (10000.0, 10000.0), Dict(keywords))
end

"""
    SystemLevelHeatExchangerTLG(; fluid=water_thermal_liquid_predefined(), gas=DEFAULT_GAS, keywords...)

System-Level Heat Exchanger (TL-G)다 (쪽 1 열액체: 부피 0.001 m³, Δp 10 kPa; 쪽 2 기체: 부피 0.1 m³, Δp 1 kPa).
키워드는 `SystemLevelHeatExchangerGG`와 같다.
"""
SystemLevelHeatExchangerTLG(; fluid=water_thermal_liquid_predefined(), gas=DEFAULT_GAS, keywords...) =
    system_level_build((fluid, gas), (0.001, 0.1), (10000.0, 1000.0), Dict(keywords))

with_side_fluid(side::SystemLevelSide, fluid) = SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2,
    side.nominal_mass_flow_kg_s, side.loss_coefficient, side.nusselt_a, side.nusselt_b, side.nusselt_c,
    side.laminar_nusselt, side.blend_exponent, side.geometry_factor, side.initial_pressure_Pa,
    side.initial_temperature_K, fluid)

# ---- 회로망 배치. 쪽마다 포트 절점, 내부 미지수, 상태, 출력의 수가 다르다 (습공기 쪽은 비습도가 더 있다).

# 쪽 하나의 포트 절점 수, 내부 미지수 수, 상태 수, 출력 수.
system_level_side_nodes(::SystemLevelSide) = 4
system_level_side_internals(::SystemLevelSide) = SYSTEM_LEVEL_SIDE_INTERNALS
system_level_side_states(::SystemLevelSide) = SYSTEM_LEVEL_SEGMENTS + 1
system_level_side_outputs(::SystemLevelSide) = 0

system_level_port_domains(::SystemLevelSideG) = GAS_TWO_PORTS
system_level_port_domains(::SystemLevelSideTL) = TL_TWO_PORTS
system_level_port_suffixes(::SystemLevelSideG) = GAS_TWO_PORT_SUFFIXES
system_level_port_suffixes(::SystemLevelSideTL) = TL_TWO_PORT_SUFFIXES

"""
    system_level_offsets(component, index)

쪽 `index`의 (포트 절점, 내부 미지수, 상태, 추가 출력) 앞 칸 수다. 쪽 2는 쪽 1 뒤에 온다.
"""
@inline function system_level_offsets(component::SystemLevelHeatExchanger, index)
    if index == 1
        return (0, 0, 0, 0)
    end
    side = component.side_1
    return (system_level_side_nodes(side), system_level_side_internals(side), system_level_side_states(side),
        system_level_side_outputs(side))
end

system_level_node_count(component::SystemLevelHeatExchanger) =
    system_level_side_nodes(component.side_1) + system_level_side_nodes(component.side_2)
system_level_wall_offset(component::SystemLevelHeatExchanger) =
    system_level_side_internals(component.side_1) + system_level_side_internals(component.side_2)

with_domain_parameters(component::SystemLevelHeatExchanger, port_parameters) =
    SystemLevelHeatExchanger(with_side_fluid(component.side_1, port_parameters[1]),
        with_side_fluid(component.side_2, port_parameters[system_level_side_nodes(component.side_1) + 1]))

port_domains(component::SystemLevelHeatExchanger) =
    (system_level_port_domains(component.side_1)..., system_level_port_domains(component.side_2)...)
port_node_suffixes(component::SystemLevelHeatExchanger) =
    (system_level_port_suffixes(component.side_1)..., system_level_port_suffixes(component.side_2)...)
port_parameter_group(component::SystemLevelHeatExchanger, port) =
    port <= system_level_side_nodes(component.side_1) ? 1 : 2
component_states(component::SystemLevelHeatExchanger) =
    system_level_side_states(component.side_1) + system_level_side_states(component.side_2)
component_internals(component::SystemLevelHeatExchanger) =
    system_level_wall_offset(component) + SYSTEM_LEVEL_SEGMENTS
component_outputs(component::SystemLevelHeatExchanger) =
    2 + system_level_side_outputs(component.side_1) + system_level_side_outputs(component.side_2)
has_state_dependent_coefficients(::SystemLevelHeatExchanger) = true
is_linear(::SystemLevelHeatExchanger) = false

system_level_initial_states(side::SystemLevelSide) =
    [side.initial_pressure_Pa; fill(side.initial_temperature_K, SYSTEM_LEVEL_SEGMENTS)]

function system_level_initial_internals(side::SystemLevelSide)
    T = side.initial_temperature_K
    return [0.0, 0.0, T, 0.0, 0.0, T, T, T]
end

initial_states(component::SystemLevelHeatExchanger) =
    vcat(system_level_initial_states(component.side_1), system_level_initial_states(component.side_2))

function initial_internals(component::SystemLevelHeatExchanger)
    wall = (component.side_1.initial_temperature_K + component.side_2.initial_temperature_K) / 2
    return vcat(system_level_initial_internals(component.side_1), system_level_initial_internals(component.side_2),
        fill(wall, SYSTEM_LEVEL_SEGMENTS))
end

# 쪽 하나의 Newton 보정량 한도 (포트 절점 온도, 나가는 온도, 포트 안쪽 온도).
function system_level_limit_side!(side::SystemLevelSide, view, step, node_offset, internal_offset)
    for k in 1:2
        clip_newton_step!(step, port_node(view, node_offset + 2k), TL_NEWTON_TEMPERATURE_STEP_K)
    end
    for k in (3, 6, 7, 8)
        clip_newton_step!(step, view.internals[internal_offset + k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

function limit_newton_step!(component::SystemLevelHeatExchanger, view, point, step)
    for (index, side) in enumerate((component.side_1, component.side_2))
        node_offset, internal_offset, _, _ = system_level_offsets(component, index)
        system_level_limit_side!(side, view, step, node_offset, internal_offset)
    end
    wall_offset = system_level_wall_offset(component)
    for segment in 1:SYSTEM_LEVEL_SEGMENTS
        clip_newton_step!(step, view.internals[wall_offset + segment], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    for (index, side) in enumerate((component.side_1, component.side_2))
        system_level_limit_walls!(side, view, point, step, system_level_offsets(component, index), wall_offset)
    end
    return nothing
end

# 쪽이 벽 온도 보정량에 더하는 한도 (기체·열액체는 없음).
system_level_limit_walls!(side::SystemLevelSide, view, point, step, offsets, wall_offset) = nothing

# 포트 유량 걸음의 한도 [kg/s]: 기체는 음속 유량의 2배, 열액체는 명목 유량의 4배.
function system_level_flow_limit(side::SystemLevelSideG, view, point, state_offset)
    gas = side.fluid
    pressure = state(point, view, state_offset + 1)
    temperature = state(point, view, state_offset + 2)
    choked = gas_density(gas, temperature, pressure) * gas_sound_speed(gas, temperature) *
             max(side.area_A_m2, side.area_B_m2)
    return 2 * choked
end
system_level_flow_limit(side::SystemLevelSideTL, view, point, state_offset) = 4 * side.nominal_mass_flow_kg_s

"""
    newton_step_scale(component::SystemLevelHeatExchanger, view, p, step)

포트 유량의 Newton 걸음을 |ṁ − s Δṁ| ≤ max(한도, 2 |ṁ|)로 줄이는 비율 s다 (해는 바뀌지 않는다).
"""
@inline function newton_step_scale(component::SystemLevelHeatExchanger, view, p, step)
    scale = 1.0
    for (index, side) in enumerate((component.side_1, component.side_2))
        node_offset, internal_offset, state_offset, _ = system_level_offsets(component, index)
        flow_limit = system_level_flow_limit(side, view, p, state_offset)
        # 포트 유량은 쪽 내부 미지수의 1번과 (기체·열액체 4번, 습공기 4번) 칸이다.
        for column in (view.internals[internal_offset + 1], view.internals[internal_offset + 4])
            mass_flow = p.z[column]
            flow_step = step[column]
            limit = max(flow_limit, 2 * abs(mass_flow))
            next_flow = mass_flow - flow_step
            if abs(next_flow) > limit
                target = next_flow > 0 ? limit : -limit
                scale = min(scale, (mass_flow - target) / flow_step)
            end
        end
        scale = min(scale, system_level_pressure_step_scale(side, view, p, step, node_offset))
    end
    return scale
end

# 포트 절점 압력의 걸음 비율 한도 (기체·열액체는 없음).
system_level_pressure_step_scale(side::SystemLevelSide, view, p, step, node_offset) = 1.0

# ---- 포트 식 (이중수)

"""
    system_level_port_rows(side, area, node_pressure, node_temperature, mass_flow, energy_flow,
        outlet_temperature, port_temperature, pressure, end_temperature, end_density)

포트 하나의 (에너지 식, 나가는 온도 식, 포트 안쪽 온도 식)이다. 기체는 포트 대류 (전엔탈피)와
ht_X = h(T_X) + (ṁ/(ρ(T_X, p) S))²/2 = s ht_node + (1 − s) ht_end, s = ṁ⁺/√(ṁ² + ṁ_rev²)다.
"""
function system_level_port_rows(side::SystemLevelSideG, area, node_pressure, node_temperature, mass_flow,
        energy_flow, outlet_temperature, port_temperature, pressure, end_temperature, end_density)
    gas = side.fluid
    kinetic(density) = (mass_flow / (area * density))^2 / 2
    inner_total = gas_enthalpy(gas, port_temperature) + kinetic(gas_density(gas, port_temperature, pressure))
    energy, outlet = gas_port_convection(gas, area, node_pressure, node_temperature, mass_flow, energy_flow,
        outlet_temperature, inner_total)
    node_density = gas_density(gas, node_temperature, node_pressure)
    reversal = gas.reversal_mach * node_density * gas_sound_speed(gas, node_temperature) * area
    magnitude = sqrt(mass_flow^2 + reversal^2)
    share = (magnitude + mass_flow) / (2 * magnitude)
    node_total = gas_enthalpy(gas, node_temperature) + kinetic(node_density)
    end_total = gas_enthalpy(gas, end_temperature) + kinetic(end_density)
    port = (inner_total - (share * node_total + (1 - share) * end_total)) / gas_specific_heat(gas)
    return energy, outlet, port
end

# 열액체: Nuri 열액체 포트 대류 (`evaluate_port_convection!`과 같은 식), M = √(ṁ² + 4G²),
# Φ − ṁ⁺ u_in + ṁ⁻ u_X − ṁ p_node/ρ(T_c, p_node) = 0, u(T_c, p_node) = (ṁ⁺ u_in + ṁ⁻ u_X)/M,
# 안쪽 상태 h(T_X, p) = s h_node + (1 − s) h(T_end, p), s = ṁ⁺/M.
function system_level_port_rows(side::SystemLevelSideTL, area, node_pressure, node_temperature, mass_flow,
        energy_flow, outlet_temperature, port_temperature, pressure, end_temperature, end_density)
    conductance = port_conductance(side.fluid, area)
    magnitude = sqrt(mass_flow^2 + 4 * conductance^2)
    inflow = (magnitude + mass_flow) / 2
    outflow = (magnitude - mass_flow) / 2
    incoming = side_internal_energy(side, node_temperature, node_pressure)
    inner = side_internal_energy(side, port_temperature, pressure)
    energy = energy_flow - inflow * incoming + outflow * inner -
             mass_flow * node_pressure / side_density(side, outlet_temperature, node_pressure)
    scale = side_specific_heat(side, node_temperature, node_pressure)
    outlet = (side_internal_energy(side, outlet_temperature, node_pressure) -
              (inflow * incoming + outflow * inner) / magnitude) / scale
    share = inflow / magnitude
    node_enthalpy = side_enthalpy(side, node_temperature, node_pressure)
    end_enthalpy = side_enthalpy(side, end_temperature, pressure)
    port = (side_enthalpy(side, port_temperature, pressure) - (share * node_enthalpy + (1 - share) * end_enthalpy)) /
           scale
    return energy, outlet, port
end

"""
    system_level_side_rows!(residual, jacobian, side, view, point, columns, variables, offsets, walls)

쪽 하나의 포트 식을 내부 미지수 행에 넣고, 구간 열 Q_j (이중수, 유체로 들어가는 열)를 돌려준다.
`variables`는 부품 전체의 이중수 (포트 절점 다음 내부 미지수), `offsets`는 `system_level_offsets` 값이다.
"""
function system_level_side_rows!(residual, jacobian, side::SystemLevelSide, view, point, columns, variables,
        offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    node_offset, internal_offset, state_offset, _ = offsets
    pressure = state(point, view, state_offset + 1)
    temperatures = ntuple(segment -> state(point, view, state_offset + 1 + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    densities = map(T -> dual_value(side_density(side, T, pressure)), temperatures)
    local_offset = length(columns) - length(view.internals) + internal_offset
    values = ntuple(k -> variables[local_offset + k], Val(SYSTEM_LEVEL_SIDE_INTERNALS))
    # 손실 밀도 ρ̄ = (ρ(T_A, p) + ρ(T_B, p)) / 2 (포트 안쪽 온도).
    mean_density = (side_density(side, values[7], pressure) + side_density(side, values[8], pressure)) / 2
    threshold = 1e-4 * side.nominal_mass_flow_kg_s
    rows = Vector{eltype(variables)}(undef, SYSTEM_LEVEL_SIDE_INTERNALS)
    for (k, area, end_segment) in ((1, side.area_A_m2, 1), (2, side.area_B_m2, n))
        mass_flow = values[3k - 2]
        add_dual_port_flow!(residual, jacobian, view, node_offset + 2k - 1, columns, mass_flow)
        add_dual_port_flow!(residual, jacobian, view, node_offset + 2k, columns, values[3k - 1])
        # 반쪽 손실: p_X − p = K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄).
        loss = side.loss_coefficient * mass_flow * sqrt(mass_flow^2 + threshold^2) / (4 * mean_density)
        node_pressure = variables[node_offset + 2k - 1]
        rows[3k - 2] = node_pressure - pressure - loss
        energy, outlet, port_row = system_level_port_rows(side, area, node_pressure, variables[node_offset + 2k],
            mass_flow, values[3k - 1], values[3k], values[6 + k], pressure, temperatures[end_segment],
            densities[end_segment])
        rows[3k - 1] = energy
        rows[3k] = outlet
        rows[6 + k] = port_row
    end
    internal_rows = ntuple(k -> view.internals[internal_offset + k], Val(SYSTEM_LEVEL_SIDE_INTERNALS))
    stamp_dual_rows!(residual, jacobian, internal_rows, columns, Tuple(rows))
    segments = system_level_segments(side, values[1], values[4], values[7], values[8], temperatures, pressure)
    return ntuple(segment -> segments[segment][1] * (walls[segment] - segments[segment][2]),
        Val(SYSTEM_LEVEL_SEGMENTS))
end

@inline function evaluate!(residual, jacobian, component::SystemLevelHeatExchanger, view, point, mode)
    node_count = Val(system_level_node_count(component))
    internal_count = Val(component_internals(component))
    columns = gas_local_columns(view, node_count, internal_count)
    variables = seed_duals(gas_local_values(point, view, node_count, internal_count))
    wall_offset = system_level_node_count(component) + system_level_wall_offset(component)
    walls = ntuple(segment -> variables[wall_offset + segment], Val(SYSTEM_LEVEL_SEGMENTS))
    heats_1 = system_level_side_rows!(residual, jacobian, component.side_1, view, point, columns, variables,
        system_level_offsets(component, 1), walls)
    heats_2 = system_level_side_rows!(residual, jacobian, component.side_2, view, point, columns, variables,
        system_level_offsets(component, 2), walls)
    # 벽: 구간마다 Q₁,j + Q₂,j = 0.
    wall_rows = ntuple(segment -> heats_1[segment] + heats_2[segment], Val(SYSTEM_LEVEL_SEGMENTS))
    wall_columns = ntuple(segment -> view.internals[system_level_wall_offset(component) + segment],
        Val(SYSTEM_LEVEL_SEGMENTS))
    stamp_dual_rows!(residual, jacobian, wall_columns, columns, wall_rows)
    return nothing
end

# 벽 온도 T_w,j (실수).
system_level_walls(component::SystemLevelHeatExchanger, view, point) =
    ntuple(segment -> internal(point, view, system_level_wall_offset(component) + segment), Val(SYSTEM_LEVEL_SEGMENTS))

"""
    system_level_side_heats(side, view, point, offsets, walls)

쪽 하나의 구간 열 Q_j [W] (실수, 유체로 들어가는 열)다.
"""
function system_level_side_heats(side::SystemLevelSide, view, point, offsets, walls)
    _, internal_offset, state_offset, _ = offsets
    pressure = state(point, view, state_offset + 1)
    temperatures = ntuple(segment -> state(point, view, state_offset + 1 + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    segments = system_level_segments(side, internal(point, view, internal_offset + 1),
        internal(point, view, internal_offset + 4), internal(point, view, internal_offset + 7),
        internal(point, view, internal_offset + 8), temperatures, pressure)
    return ntuple(segment -> segments[segment][1] * (walls[segment] - segments[segment][2]), Val(SYSTEM_LEVEL_SEGMENTS))
end

# 구간 경계 k (1..N−1)의 에너지 유량 [W] (A → B가 양): 풍상 구간의 h (기체는 + (ṁ/(ρ S))²/2).
function system_level_interfaces(side::SystemLevelSide, flow_A, flow_B, temperatures, pressure)
    n = SYSTEM_LEVEL_SEGMENTS
    area = (side.area_A_m2 + side.area_B_m2) / 2
    return ntuple(Val(SYSTEM_LEVEL_SEGMENTS - 1)) do k
        flow = flow_A - (k / n) * (flow_A + flow_B)
        weight = system_level_weight(side, flow)
        total(segment) = side_enthalpy(side, temperatures[segment], pressure) +
                         side_kinetic(side, flow, side_density(side, temperatures[segment], pressure), area)
        flow * (weight * total(k) + (1 - weight) * total(k + 1))
    end
end

"""
    system_level_rates(side, energies, temperatures, pressure, net_flow)

한 쪽의 (ṗ, Ṫ_j)다. E_j는 구간 j로 들어오는 알짜 에너지 유량 [W], net_flow = ṁ_A + ṁ_B다.
- 기체: (M/N) c_v Ṫ_j + u_j (ṁ_A + ṁ_B)/N = E_j, Σ (V/N)(ρ_j/p ṗ − ρ_j/T_j Ṫ_j) = ṁ_A + ṁ_B.
- 열액체: 구간 질량 m_j = ρ_j V/N, 에너지 U_j = m_j u_j로 ∂U/∂p ṗ + ∂U/∂T Ṫ_j = E_j,
  Σ (∂m/∂p ṗ + ∂m/∂T Ṫ_j) = ṁ_A + ṁ_B.
"""
function system_level_rates(side::SystemLevelSideG, energies, temperatures, pressure, net_flow)
    n = SYSTEM_LEVEL_SEGMENTS
    model = side.fluid.model
    segment_volume = side.volume_m3 / n
    densities = map(T -> gas_density(side.fluid, T, pressure), temperatures)
    total_mass = sum(densities) * segment_volume
    gas_constant = specific_gas_constant(model)
    rates = ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        internal_energy = gas_enthalpy(side.fluid, temperatures[segment]) - gas_constant * temperatures[segment]
        (energies[segment] - internal_energy * net_flow / n) / (total_mass / n * model.specific_heat_volume_J_kgK)
    end
    pressure_coefficient = sum(densities) * segment_volume / pressure
    thermal = sum(segment -> densities[segment] / temperatures[segment] * rates[segment], 1:n) * segment_volume
    return (net_flow + thermal) / pressure_coefficient, rates
end

function system_level_rates(side::SystemLevelSideTL, energies, temperatures, pressure, net_flow)
    fluid = side.fluid
    segment_volume = side.volume_m3 / SYSTEM_LEVEL_SEGMENTS
    coefficients = map(temperatures) do T
        density = tl_density(fluid, T, pressure)
        energy = tl_internal_energy(fluid, T, pressure)
        mass_p = density.slope_p * segment_volume
        mass_T = density.slope_T * segment_volume
        energy_p = (density.slope_p * energy.value + density.value * energy.slope_p) * segment_volume
        energy_T = (density.slope_T * energy.value + density.value * energy.slope_T) * segment_volume
        (mass_p, mass_T, energy_p, energy_T)
    end
    # Ṫ_j = (E_j − ∂U/∂p ṗ) / (∂U/∂T)를 질량 식에 넣어 ṗ를 푼다.
    numerator = net_flow
    denominator = 0.0
    for segment in 1:SYSTEM_LEVEL_SEGMENTS
        mass_p, mass_T, energy_p, energy_T = coefficients[segment]
        numerator -= mass_T * energies[segment] / energy_T
        denominator += mass_p - mass_T * energy_p / energy_T
    end
    pressure_rate = numerator / denominator
    rates = ntuple(segment -> (energies[segment] - coefficients[segment][3] * pressure_rate) / coefficients[segment][4],
        Val(SYSTEM_LEVEL_SEGMENTS))
    return pressure_rate, rates
end

# 쪽 하나의 상태 미분을 dx에 쓴다.
function system_level_side_derivatives!(dx, side::SystemLevelSide, view, point, offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    _, internal_offset, state_offset, _ = offsets
    pressure = state(point, view, state_offset + 1)
    temperatures = ntuple(segment -> state(point, view, state_offset + 1 + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    flow_A = internal(point, view, internal_offset + 1)
    flow_B = internal(point, view, internal_offset + 4)
    heats = system_level_side_heats(side, view, point, offsets, walls)
    interfaces = system_level_interfaces(side, flow_A, flow_B, temperatures, pressure)
    # E_j = 들어옴 − 나감 + Q_j.
    energies = ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        inflow = segment == 1 ? internal(point, view, internal_offset + 2) : interfaces[segment - 1]
        outflow = segment == n ? -internal(point, view, internal_offset + 5) : interfaces[segment]
        inflow - outflow + heats[segment]
    end
    pressure_rate, rates = system_level_rates(side, energies, temperatures, pressure, flow_A + flow_B)
    dx[view.states[state_offset + 1]] = pressure_rate
    for segment in 1:n
        dx[view.states[state_offset + 1 + segment]] = rates[segment]
    end
    return nothing
end

@inline function state_derivatives!(dx, component::SystemLevelHeatExchanger, view, point, mode)
    walls = system_level_walls(component, view, point)
    system_level_side_derivatives!(dx, component.side_1, view, point, system_level_offsets(component, 1), walls)
    system_level_side_derivatives!(dx, component.side_2, view, point, system_level_offsets(component, 2), walls)
    return nothing
end

# 쪽의 추가 출력 (습공기 쪽은 응결 유량)을 y에 쓴다.
system_level_side_outputs!(y, side::SystemLevelSide, view, point, offsets, walls, column) = nothing

"""
    component_outputs!(y, component::SystemLevelHeatExchanger, view, point, mode)

출력은 (Q₁, Q₂) [W] (유체로 들어가는 열)이고, 습공기 쪽이 있으면 그 뒤에 쪽 순서대로 응결 유량 [kg/s]이 온다.
"""
@inline function component_outputs!(y, component::SystemLevelHeatExchanger, view, point, mode)
    walls = system_level_walls(component, view, point)
    for (index, side) in enumerate((component.side_1, component.side_2))
        offsets = system_level_offsets(component, index)
        y[view.outputs[index]] = sum(system_level_side_heats(side, view, point, offsets, walls))
        system_level_side_outputs!(y, side, view, point, offsets, walls, 2 + offsets[4] + 1)
    end
    return nothing
end
