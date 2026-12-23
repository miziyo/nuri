# 작업 400 오리피스 시험 모델 V1 (등온 액체), V2 (유압)의 망과 독립 기준해를 제공한다.
# 기준해는 블록 코드를 쓰지 않고 이 파일에 손으로 다시 쓴 상태 방정식을 DOPRI5 (rtol 1e-12)로 푼 것이다.
# 물성 함수 (liquid_density, hydraulic_bulk_modulus)는 이미 검증된 공통 코드라서 그대로 쓴다.
module Orifices400Fixtures

using NuriNetwork
using NuriNetwork: DEFAULT_ISOTHERMAL_LIQUID, DEFAULT_HYDRAULIC_FLUID, liquid_density, liquid_density_derivative,
    hydraulic_bulk_modulus
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export ORIFICES_400_MODELS, ORIFICES_400_STEPS, ORIFICES_400_END_S,
    ORIFICES_400_MAXIMUM_STEP_S, ORIFICES_400_REFERENCE_LIMITS,
    build_orifices_400_system, orifices_400_reference, orifices_400_relative_error, simscape_orifices_400_file

const ORIFICES_400_MODELS = ("V1", "V2")
const ORIFICES_400_STEPS = 200
const ORIFICES_400_END_S = (V1=1.0, V2=0.2)
# 최대 걸음 [s]. 열림 매끈하게 하기 (Simscape smoothLimit)는 이음점에서 2차 미분이 끊긴다. DOPRI5가 이음점을
# 큰 걸음으로 넘으면 엄격한 허용오차에서 오차 한계를 넘어서 t_end/20000으로 묶는다 (2026-12-23 측정).
const ORIFICES_400_MAXIMUM_STEP_S = (V1=5e-5, V2=Inf)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# V1: 압력 원천 [Pa], Orifice (IL) 위치 [m], Spool Orifice (IL) 위치 [m], Variable Overlapping Orifice (IL) 위치 [m].
# V2: 압력 원천 [Pa], Variable Orifice 변위 [m], 슬롯 오리피스 변위 [m].
const ORIFICES_400_INPUTS = (
    V1=((1e6, 2e6, 1.0, 0.0), (2e-3, 2e-3, 1.5, 0.0), (1.5e-3, 1.5e-3, 2.0, 0.5), (1e-3, 1.5e-3, 0.7, 0.0)),
    V2=((2e6, 5e6, 5.0, 0.0), (2e-4, 2e-4, 7.0, 0.0), (1e-4, 5e-5, 3.0, 0.3)),
)

# 열은 DOPRI5, BDF, NDF 순이고, 각 열은 rtol 1e-6, 1e-8, 1e-10의 상대 오차 한계다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 약 4배를 유효 숫자 1개로 올린 값이다.
const ORIFICES_400_REFERENCE_LIMITS = (
    V1=((2e-5, 2e-7, 3e-10), (8e-6, 1e-7, 2e-9), (3e-5, 3e-7, 3e-9)),
    V2=((9e-7, 4e-8, 2e-9), (9e-6, 2e-7, 2e-8), (2e-5, 2e-7, 2e-8)),
)

# V1 매개변수.
const V1_VOLUME_M3 = 1e-3
const V1_ORIFICE = (maximum_area_m2=1e-5, leakage_area_m2=1e-10, travel_m=4e-3, smoothing_factor=0.01)
const V1_SPOOL = (hole_diameter_m=3e-3, hole_count=2, leakage_area_m2=1e-10, smoothing_factor=0.01)
const V1_OVERLAP = (sleeve_hole_diameter_m=4e-3, spool_hole_diameter_m=3e-3, hole_count=1, leakage_area_m2=1e-10,
    smoothing_factor=0.01)
const V1_ANNULAR = (inner_diameter_m=9.96e-3, outer_diameter_m=1e-2, length_m=1e-2, eccentricity_ratio=0.3)

# V2 매개변수.
const V2_VOLUME_M3 = 2e-4
# 이 기준해는 임계 레이놀즈 수 층류 전이 (laminar_spec=:reynolds)로 쓴다.
const V2_INERTIA = (area_m2=2e-5, discharge_coefficient=0.7, laminar_spec=:reynolds, critical_reynolds=12,
    length_m=0.02)
const V2_VARIABLE = (laminar_spec=:reynolds, maximum_area_m2=3e-5, maximum_opening_m=4e-4, leakage_area_m2=1e-12)
const V2_SLOT = (laminar_spec=:reynolds, slot_width_m=5e-3, leakage_area_m2=1e-12)
const V2_ANNULAR = (radius_m=1e-2, clearance_m=2e-5, length_m=1e-2, eccentricity_ratio=0.5)

function network_v1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "flow", FlowRateSensorIL(), "n1", "n3")
    add_component!(network, "orifice", OrificeIL(; V1_ORIFICE...), "n3", "n2")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=V1_VOLUME_M3, initial_pressure_Pa=101325), "n2")
    add_component!(network, "spool", SpoolOrificeIL(; V1_SPOOL...), "n2", "n0")
    add_component!(network, "overlap", VariableOverlappingOrificeIL(; V1_OVERLAP...), "n2", "n0")
    add_component!(network, "annular", AnnularLeakageIL(; V1_ANNULAR...), "n2", "n0")
    add_component!(network, "pressure", PressureSensorIL(; pressure_measure=:absolute), "n2")
    return network
end

function network_v2()
    network = PhysicalNetwork()
    add_component!(network, "source", HydraulicPressureSource(), "ground", "n1")
    add_component!(network, "inertia", FixedOrificeWithFluidInertiaH(; V2_INERTIA...), "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=V2_VOLUME_M3), "n2")
    add_component!(network, "variable", VariableOrificeH(; V2_VARIABLE...), "n2", "ground")
    add_component!(network, "slot", OrificeVariableAreaSlotH(; V2_SLOT...), "n2", "ground")
    add_component!(network, "annular", AnnularOrificeH(; V2_ANNULAR...), "n2", "ground")
    add_component!(network, "pressure", HydraulicPressureSensor(), "n2", "ground")
    return network
end

"""
    build_orifices_400_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한 시스템을 만든다. 출력은 V1이 (공급 질량 유량, p_chamber),
V2가 (p_chamber)다.
"""
function build_orifices_400_system(name)
    network = name == "V1" ? network_v1() : network_v2()
    inputs = getproperty(ORIFICES_400_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

function sine_input(name, k, t)
    amplitude, bias, frequency_Hz, phase_rad = getproperty(ORIFICES_400_INPUTS, Symbol(name))[k]
    return amplitude * sin(2π * frequency_Hz * t + phase_rad) + bias
end

# 손으로 다시 쓴 매끈한 열림 비 (Simscape smoothLimit, w = f/2): 양 끝 구간은 2차식, 가운데는 직선이다.
function reference_fraction(fraction, factor)
    width = factor / 2
    if fraction <= 0
        return 0.0
    elseif fraction < width
        return fraction^2 / (2 * width * (1 - width))
    elseif fraction <= 1 - width
        return (fraction - width / 2) / (1 - width)
    elseif fraction < 1
        return 1 - (1 - fraction)^2 / (2 * width * (1 - width))
    end
    return 1.0
end

# 손으로 다시 쓴 IL 오리피스 질량 유량 (압력 회복 없음, A_port = ∞).
function reference_il_flow(area_m2, pressure_a_Pa, pressure_b_Pa)
    fluid = DEFAULT_ISOTHERMAL_LIQUID
    density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = density / 2 * (150 * fluid.kinematic_viscosity_m2_s / (0.64 * diameter_m))^2
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    return 0.64 * area_m2 * sqrt(2 * density) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# 반지름 r₁, r₂ 두 원의 중심 거리 c에서의 겹친 면적.
function reference_lens_area(radius_1, radius_2, distance)
    if distance >= radius_1 + radius_2
        return 0.0
    end
    if distance <= abs(radius_1 - radius_2)
        return π * min(radius_1, radius_2)^2
    end
    angle_1 = acos((distance^2 + radius_1^2 - radius_2^2) / (2 * distance * radius_1))
    angle_2 = acos((distance^2 + radius_2^2 - radius_1^2) / (2 * distance * radius_2))
    kite = sqrt((-distance + radius_1 + radius_2) * (distance + radius_1 - radius_2) *
        (distance - radius_1 + radius_2) * (distance + radius_1 + radius_2))
    return radius_1^2 * angle_1 + radius_2^2 * angle_2 - kite / 2
end

# V1의 상태 p (체적실 압력)에 대한 dp/dt. 들어오는 질량 유량을 V dρ/dp로 나눈다.
function v1_derivative(pressure_Pa, t)
    atmosphere_Pa = 101325.0
    supply_Pa = atmosphere_Pa + sine_input("V1", 1, t)
    # Orifice (IL): 선형 면적.
    fraction = reference_fraction(sine_input("V1", 2, t) / V1_ORIFICE.travel_m, V1_ORIFICE.smoothing_factor)
    orifice_area = V1_ORIFICE.leakage_area_m2 + fraction * (V1_ORIFICE.maximum_area_m2 - V1_ORIFICE.leakage_area_m2)
    inflow = reference_il_flow(orifice_area, supply_Pa, pressure_Pa)
    # Spool Orifice (IL): 둥근 구멍의 활꼴 면적.
    diameter = V1_SPOOL.hole_diameter_m
    open_m = reference_fraction(sine_input("V1", 3, t) / diameter, V1_SPOOL.smoothing_factor) * diameter
    segment = 0.0
    if open_m >= diameter
        segment = π * diameter^2 / 4
    elseif open_m > 0
        angle = 2 * acos(1 - 2 * open_m / diameter)
        segment = diameter^2 / 8 * (angle - sin(angle))
    end
    spool_area = V1_SPOOL.hole_count * segment + V1_SPOOL.leakage_area_m2
    spool_flow = reference_il_flow(spool_area, pressure_Pa, atmosphere_Pa)
    # Variable Overlapping Orifice (IL): 두 원의 겹침.
    radius_1 = V1_OVERLAP.sleeve_hole_diameter_m / 2
    radius_2 = V1_OVERLAP.spool_hole_diameter_m / 2
    full_m = 2 * min(radius_1, radius_2)
    overlap_m = reference_fraction(sine_input("V1", 4, t) / full_m, V1_OVERLAP.smoothing_factor) * full_m
    lens_area = V1_OVERLAP.hole_count * reference_lens_area(radius_1, radius_2, radius_1 + radius_2 - overlap_m) +
        V1_OVERLAP.leakage_area_m2
    overlap_flow = reference_il_flow(lens_area, pressure_Pa, atmosphere_Pa)
    # Annular Leakage (IL): 동심 고리 층류에 편심 보정.
    outer = V1_ANNULAR.outer_diameter_m
    inner = V1_ANNULAR.inner_diameter_m
    geometry = π * (outer^4 - inner^4 - (outer^2 - inner^2)^2 / log(outer / inner)) / 128
    annular_flow = geometry * (1 + 1.5 * V1_ANNULAR.eccentricity_ratio^2) * (pressure_Pa - atmosphere_Pa) /
        (DEFAULT_ISOTHERMAL_LIQUID.kinematic_viscosity_m2_s * V1_ANNULAR.length_m)
    net_flow = inflow - spool_flow - overlap_flow - annular_flow
    capacity = V1_VOLUME_M3 * liquid_density_derivative(DEFAULT_ISOTHERMAL_LIQUID, pressure_Pa)
    return net_flow / capacity, inflow
end

# 손으로 다시 쓴 H 오리피스 유량 q(Δp).
function reference_h_flow(area_m2, discharge, drop_Pa)
    fluid = DEFAULT_HYDRAULIC_FLUID
    diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = fluid.density_kg_m3 / 2 * (12 * fluid.kinematic_viscosity_m2_s / (discharge * diameter_m))^2
    return discharge * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# q_orifice(p_o) = q를 이분법으로 풀어 오리피스 압력 강하 p_o를 구한다 (q는 p_o에 단조 증가).
function reference_orifice_drop(flow_m3_s)
    lower = -1e9
    upper = 1e9
    for _ in 1:200
        middle = (lower + upper) / 2
        if reference_h_flow(V2_INERTIA.area_m2, V2_INERTIA.discharge_coefficient, middle) < flow_m3_s
            lower = middle
        else
            upper = middle
        end
    end
    return (lower + upper) / 2
end

# V2의 상태 (q 관성 유량, p 체적실 계기 압력)에 대한 미분.
function v2_derivative!(dx, x, t)
    fluid = DEFAULT_HYDRAULIC_FLUID
    flow_m3_s = x[1]
    pressure_Pa = x[2]
    supply_Pa = sine_input("V2", 1, t)
    orifice_drop_Pa = reference_orifice_drop(flow_m3_s)
    inertance = fluid.density_kg_m3 * V2_INERTIA.length_m / V2_INERTIA.area_m2
    dx[1] = (supply_Pa - pressure_Pa - orifice_drop_Pa) / inertance
    # Variable Orifice: S = S_leak + S_max clamp(h, 0, h_max)/h_max.
    opening = min(max(sine_input("V2", 2, t), 0.0), V2_VARIABLE.maximum_opening_m)
    variable_area = V2_VARIABLE.leakage_area_m2 + V2_VARIABLE.maximum_area_m2 * opening / V2_VARIABLE.maximum_opening_m
    variable_flow = reference_h_flow(variable_area, 0.7, pressure_Pa)
    # 슬롯: S = b max(h, 0) + S_leak.
    slot_area = V2_SLOT.slot_width_m * max(sine_input("V2", 3, t), 0.0) + V2_SLOT.leakage_area_m2
    slot_flow = reference_h_flow(slot_area, 0.7, pressure_Pa)
    # 고리 틈: q = π R c³ (1 + 1.5 ε²)/(6 μ L) Δp.
    viscosity = fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s
    annular_flow = π * V2_ANNULAR.radius_m * V2_ANNULAR.clearance_m^3 * (1 + 1.5 * V2_ANNULAR.eccentricity_ratio^2) /
        (6 * viscosity * V2_ANNULAR.length_m) * pressure_Pa
    net_flow = flow_m3_s - variable_flow - slot_flow - annular_flow
    dx[2] = hydraulic_bulk_modulus(fluid, pressure_Pa, 1.4) / V2_VOLUME_M3 * net_flow
    return nothing
end

"""
    orifices_400_reference(name)

기록 시각 tₖ = k t_end/N (k = 0…N)의 독립 기준해 출력 행렬을 반환한다. 행은 망 출력 순서다.
"""
function orifices_400_reference(name)
    end_s = getproperty(ORIFICES_400_END_S, Symbol(name))
    times = collect(range(0.0, end_s; length=ORIFICES_400_STEPS + 1))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    if name == "V1"
        rhs! = (dx, x, t) -> (dx[1] = first(v1_derivative(x[1], t)); nothing)
        state = [101325.0]
        outputs = zeros(2, length(times))
        outputs[1, 1] = last(v1_derivative(state[1], 0.0))
        outputs[2, 1] = state[1]
        for k in 2:length(times)
            solution = solve_ode(ODEProblem(rhs!, state, (times[k - 1], times[k])), method)
            state = solution.x[:, end]
            outputs[1, k] = last(v1_derivative(state[1], times[k]))
            outputs[2, k] = state[1]
        end
        return outputs
    end
    state = [0.0, 0.0]
    outputs = zeros(1, length(times))
    for k in 2:length(times)
        solution = solve_ode(ODEProblem(v2_derivative!, state, (times[k - 1], times[k])), method)
        state = solution.x[:, end]
        outputs[1, k] = state[2]
    end
    return outputs
end

"""
    orifices_400_relative_error(outputs, reference)

출력마다 maxₖ |y − y_ref| / maxₖ |y_ref|를 구해 가장 큰 값을 반환한다.
"""
function orifices_400_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        worst = max(worst, maximum(abs, output .- expected) / maximum(abs, expected))
    end
    return worst
end

"""
    simscape_orifices_400_file(name)

Simscape 기록 CSV 경로 (PC에서 만든다). 파일이 없으면 Simscape 비교를 건너뛴다.
"""
simscape_orifices_400_file(name) = joinpath(@__DIR__, "..", "data", "simscape_lib_fluid_valves_orifices_400_$name.csv")

end
