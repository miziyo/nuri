# 작업 500 등온 액체 이음 (Local Resistance, Elbow, Area Change, Pipe Bend (IL))의 시험 모델 F1, F2와 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서의 식을 이 파일에서 다시 세워 푼다.
module ILFittingsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export IL_FITTINGS_MODELS, IL_FITTINGS_STEPS, IL_FITTINGS_END_S, IL_FITTINGS_INPUTS, IL_FITTINGS_FLUID,
    IL_FITTINGS_REFERENCE_LIMITS, build_il_fittings_network, build_il_fittings_system, il_fittings_reference,
    il_fittings_simscape, il_fittings_relative_error, reference_liquid_density

const IL_FITTINGS_MODELS = ("F1", "F2")
const IL_FITTINGS_STEPS = 100
const IL_FITTINGS_END_S = 1.0

# 입력 u(t) = A sin(2πνt) + b의 (A [Pa], b [Pa], ν [Hz]). 입구 저장조의 압력이다.
const IL_FITTINGS_INPUTS = (F1=(2.5e5, 3e5, 1.0), F2=(2e5, 2.5e5, 1.0))

# 물성: 공기 없음, 상수 체적 탄성 계수. ρ = ρ_L exp((p − p_atm)/β). β를 낮추어 체적실의 시간 상수를 ms 단위로 둔다.
const IL_FITTINGS_FLUID = (density_kg_m3=870, bulk_modulus_Pa=2e7, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERIC_PA = 101325.0
const GRAVITY_M_S2 = 9.81
const OUTLET_PA = 2e5

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 한계는 측정값 (2026-12-17)의 4배를 유효 숫자 1개로 올린 값이다.
const IL_FITTINGS_REFERENCE_LIMITS = (
    F1=((4e-15, 4e-15, 4e-15), (4e-15, 4e-15, 4e-15), (4e-15, 4e-15, 4e-15)),
    F2=((4e-4, 6e-6, 5e-7), (3e-4, 4e-6, 9e-8), (6e-4, 2e-5, 9e-8)),
)

# 각 블록의 매개변수. 망과 기준해가 같은 값을 쓴다.
const F1_RESISTANCE = (forward_loss_coefficient=2.5, reverse_loss_coefficient=1.2, area_m2=2e-4, critical_reynolds=150)
const F1_SMOOTH_ELBOW = (elbow_type=:smooth, diameter_m=0.016, angle_deg=60, critical_reynolds=150)
const F1_EXPANSION = (loss_spec=:sudden, area_a_m2=2e-4, area_b_m2=5e-4, critical_reynolds=150)
const F1_BEND = (diameter_m=0.025, bend_radius_m=0.05, angle_deg=135, elevation_gain_m=0.4, roughness_m=2e-5)
const F1_CONTRACTION = (loss_spec=:gradual, area_a_m2=5e-4, area_b_m2=1.5e-4, cone_angle_deg=30,
    expansion_correction=1.1, contraction_correction=0.9, critical_reynolds=150)
const F1_MITER_ELBOW = (elbow_type=:miter, diameter_m=0.014, angle_deg=40, critical_reynolds=150)
const F1_TABULATED = (loss_spec=:tabulated, area_m2=1.5e-4, critical_reynolds=150)

# F2의 표는 낮은 Re에서 완만하게 둔다. 기본 표는 K(Re)가 Re 10~30에서 급하게 줄어 Δp(ṁ)가 ṁ ≈ 0 근처에서 단조롭지 않고,
# 역류 확대 쪽은 Re 2000 근처에서도 단조롭지 않다 (해가 여럿이다, 보고서 참고).
const F2_AREA_CHANGE = (loss_spec=:tabulated, area_a_m2=1.5e-4, area_b_m2=1e-4, critical_reynolds=150,
    contraction_loss_table=(1.5, 1.3, 1.2, 1.1, 1.0, 0.9, 0.8, 0.7, 0.6, 0.5),
    expansion_loss_table=(2.0, 1.9, 1.8, 1.7, 1.6, 1.4, 1.2, 1.0, 0.95, 0.9))
const F2_CHAMBER = (volume_m3=5e-3, initial_pressure_Pa=2e5)
const F2_BEND = (diameter_m=0.006, bend_radius_m=0.5, angle_deg=180, elevation_gain_m=-0.5, roughness_m=15e-6,
    dynamic_compressibility=true, initial_pressure_Pa=2e5)
const F2_ELBOW = (elbow_type=:smooth, diameter_m=0.008, angle_deg=90, critical_reynolds=150)

function il_fittings_network_f1()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FITTINGS_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "n0")
    add_component!(network, "flow_sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "resistance", LocalResistanceIL(; F1_RESISTANCE...), "n1", "n2")
    add_component!(network, "smooth_elbow", ElbowIL(; F1_SMOOTH_ELBOW...), "n2", "n3")
    add_component!(network, "expansion", AreaChangeIL(; F1_EXPANSION...), "n3", "n4")
    add_component!(network, "bend", PipeBendIL(; F1_BEND...), "n4", "n5")
    add_component!(network, "contraction", AreaChangeIL(; F1_CONTRACTION...), "n5", "n6")
    add_component!(network, "miter_elbow", ElbowIL(; F1_MITER_ELBOW...), "n6", "n7")
    add_component!(network, "tabulated", LocalResistanceIL(; F1_TABULATED...), "n7", "n8")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA), "n8")
    for node in ("n2", "n3", "n4", "n5", "n6", "n7")
        add_component!(network, "pressure_$node", PressureSensorIL(; pressure_measure=:absolute), node)
    end
    return network
end

function il_fittings_network_f2()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FITTINGS_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "n0")
    add_component!(network, "inlet_flow", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "area_change", AreaChangeIL(; F2_AREA_CHANGE...), "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; F2_CHAMBER...), "n2")
    add_component!(network, "bend", PipeBendIL(; F2_BEND...), "n2", "n3")
    add_component!(network, "outlet_flow", FlowRateSensorIL(), "n3", "n4")
    add_component!(network, "elbow", ElbowIL(; F2_ELBOW...), "n4", "n5")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA), "n5")
    add_component!(network, "pressure_n2", PressureSensorIL(; pressure_measure=:absolute), "n2")
    add_component!(network, "pressure_n3", PressureSensorIL(; pressure_measure=:absolute), "n3")
    return network
end

"""
    build_il_fittings_network(name)

F1 (상태 없는 이음 사슬, 모든 손실 계수 모드), F2 (체적실과 압축성 굽은 관)의 물리망을 만든다.
출력 순서: F1은 (ṁ, p_n2, …, p_n7), F2는 (ṁ_in, ṁ_out, p_n2, p_n3)다.
"""
function build_il_fittings_network(name)
    if name == "F1"
        return il_fittings_network_f1()
    elseif name == "F2"
        return il_fittings_network_f2()
    end
    throw(ArgumentError("unknown fittings model $name"))
end

"""
    build_il_fittings_system(name)

입구 저장조 압력 입력에 u(t) = A sin(2πνt) + b를 연결한다.
"""
function build_il_fittings_system(name)
    amplitude, bias, frequency_Hz = getproperty(IL_FITTINGS_INPUTS, Symbol(name))
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_il_fittings_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해: 문서 식을 블록 코드와 따로 쓴다.
# ---------------------------------------------------------------------------

"""
    reference_liquid_density(p)

공기 없는 상수 탄성 계수 액체의 밀도 ρ = ρ_L exp((max(p, 1) − p_atm)/β) [kg/m³]다.
"""
function reference_liquid_density(pressure_Pa)
    pressure_Pa = max(pressure_Pa, 1.0)
    return IL_FITTINGS_FLUID.density_kg_m3 * exp((pressure_Pa - ATMOSPHERIC_PA) / IL_FITTINGS_FLUID.bulk_modulus_Pa)
end

# dρ/dp = ρ/β.
reference_density_slope(pressure_Pa) = reference_liquid_density(pressure_Pa) / IL_FITTINGS_FLUID.bulk_modulus_Pa

const VISCOSITY_M2_S = IL_FITTINGS_FLUID.kinematic_viscosity_m2_s

# 선형 보간, 표 밖은 끝값.
function reference_lookup(grid, values, x)
    if x <= grid[1]
        return values[1]
    end
    if x >= grid[end]
        return values[end]
    end
    i = findlast(g -> g <= x, grid)
    if i == length(grid)
        return values[end]
    end
    return values[i] + (values[i + 1] - values[i]) * (x - grid[i]) / (grid[i + 1] - grid[i])
end

const FRICTION_DIAMETERS_MM = [5, 10, 15, 20, 25, 32, 40, 50, 72.5, 100, 125, 150, 225, 350, 609.5]
const FRICTION_FACTORS = [0.035, 0.029, 0.027, 0.025, 0.023, 0.022, 0.021, 0.019, 0.018, 0.017, 0.016, 0.015, 0.014,
    0.013, 0.012]
reference_friction_factor(diameter_m) = reference_lookup(FRICTION_DIAMETERS_MM, FRICTION_FACTORS, diameter_m * 1000)
reference_angle_correction(angle_deg) = 0.0148 * angle_deg - 3.9716e-5 * angle_deg^2

function reference_elbow_loss(parameters)
    friction_factor = reference_friction_factor(parameters.diameter_m)
    if parameters.elbow_type === :smooth
        return 30 * friction_factor * reference_angle_correction(parameters.angle_deg)
    end
    miter = reference_lookup([0, 15, 30, 45, 60, 75, 90], [2, 4, 8, 15, 25, 40, 60], parameters.angle_deg)
    return friction_factor * miter
end

function reference_bend_loss(parameters)
    ratios = [1, 1.5, 2, 3, 4, 6, 8, 10, 12, 14, 16, 20, 24]
    losses = [20, 14, 12, 12, 14, 17, 24, 30, 34, 38, 42, 50, 58]
    radius_ratio = parameters.bend_radius_m / parameters.diameter_m
    return reference_angle_correction(parameters.angle_deg) * reference_friction_factor(parameters.diameter_m) *
        reference_lookup(ratios, losses, radius_ratio)
end

const DEFAULT_RESISTANCE_RE = [-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000]
const DEFAULT_RESISTANCE_K = [0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42,
    0.3, 0.2]
const DEFAULT_AREA_RE = [10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000]
const DEFAULT_CONTRACTION_K = [5, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2]
const DEFAULT_EXPANSION_K = [3.1, 2.3, 1.65, 1.35, 1.15, 0.9, 0.75, 0.65, 0.9, 0.65]

# ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4).
function reference_orifice_flow(difference_Pa, density, area_m2, loss, critical_Pa)
    return area_m2 * sqrt(2 * density / loss) * difference_Pa / (difference_Pa^2 + critical_Pa^2)^0.25
end

# 일정 손실 계수 국부 저항의 ṁ(p_A, p_B).
function constant_resistance_flow(parameters, pressure_a_Pa, pressure_b_Pa)
    density = (reference_liquid_density(pressure_a_Pa) + reference_liquid_density(pressure_b_Pa)) / 2
    diameter_m = sqrt(4 * parameters.area_m2 / π)
    forward = parameters.forward_loss_coefficient
    reverse = parameters.reverse_loss_coefficient
    critical_Pa = density / 2 * (forward + reverse) / 2 * (VISCOSITY_M2_S * parameters.critical_reynolds / diameter_m)^2
    difference_Pa = pressure_a_Pa - pressure_b_Pa
    loss = reverse + (forward - reverse) / 2 * (tanh(3 * difference_Pa / critical_Pa) + 1)
    return reference_orifice_flow(difference_Pa, density, parameters.area_m2, loss, critical_Pa)
end

# 엘보의 ṁ(p_A, p_B).
function elbow_flow(parameters, pressure_a_Pa, pressure_b_Pa)
    density = (reference_liquid_density(pressure_a_Pa) + reference_liquid_density(pressure_b_Pa)) / 2
    loss = reference_elbow_loss(parameters)
    area_m2 = π * parameters.diameter_m^2 / 4
    critical_Pa = density / 2 * loss * (VISCOSITY_M2_S * parameters.critical_reynolds / parameters.diameter_m)^2
    return reference_orifice_flow(pressure_a_Pa - pressure_b_Pa, density, area_m2, loss, critical_Pa)
end

# 표 손실 계수 국부 저항의 잔차 S √(2ρ̄/K(Re)) Δp/(Δp² + Δp_cr²)^(1/4) − ṁ. Δp_cr에는 K(Re_cr)을 쓴다.
function tabulated_resistance_residual(parameters, pressure_a_Pa, pressure_b_Pa, mass_flow_kg_s)
    density = (reference_liquid_density(pressure_a_Pa) + reference_liquid_density(pressure_b_Pa)) / 2
    area_m2 = parameters.area_m2
    diameter_m = sqrt(4 * area_m2 / π)
    viscosity = VISCOSITY_M2_S * density
    reynolds = mass_flow_kg_s * diameter_m / (area_m2 * viscosity)
    loss = reference_lookup(DEFAULT_RESISTANCE_RE, DEFAULT_RESISTANCE_K, reynolds)
    critical_loss = reference_lookup(DEFAULT_RESISTANCE_RE, DEFAULT_RESISTANCE_K, parameters.critical_reynolds)
    critical_Pa = density / 2 * critical_loss * (VISCOSITY_M2_S * parameters.critical_reynolds / diameter_m)^2
    return reference_orifice_flow(pressure_a_Pa - pressure_b_Pa, density, area_m2, loss, critical_Pa) - mass_flow_kg_s
end

# 단면 변화의 손실 계수 (축소 K_c, 확대 K_e).
function area_change_losses(parameters, reynolds_size)
    small = min(parameters.area_a_m2, parameters.area_b_m2)
    ratio = small / max(parameters.area_a_m2, parameters.area_b_m2)
    if parameters.loss_spec === :tabulated
        return (reference_lookup(DEFAULT_AREA_RE, collect(get(parameters, :contraction_loss_table, DEFAULT_CONTRACTION_K)),
                reynolds_size),
            reference_lookup(DEFAULT_AREA_RE, collect(get(parameters, :expansion_loss_table, DEFAULT_EXPANSION_K)),
                reynolds_size))
    end
    contraction_factor = get(parameters, :contraction_correction, 1.0)
    expansion_factor = get(parameters, :expansion_correction, 1.0)
    if parameters.loss_spec === :sudden
        return (contraction_factor / 2 * (1 - ratio), expansion_factor * (1 - ratio)^2)
    end
    half_sine = sin(parameters.cone_angle_deg * π / 360)
    if parameters.cone_angle_deg <= 45
        return (0.8 * contraction_factor * half_sine * (1 - ratio), 2.6 * expansion_factor * half_sine * (1 - ratio)^2)
    end
    return (contraction_factor / 2 * sqrt(half_sine) * (1 - ratio), expansion_factor * (1 - ratio)^2)
end

# 단면 변화의 잔차 p_A − p_B − ṁ²/(2ρ̄)(1/S_B² − 1/S_A²) − K/(2ρ̄S_R²) ṁ √(ṁ² + ṁ_th²).
function area_change_residual(parameters, pressure_a_Pa, pressure_b_Pa, mass_flow_kg_s)
    density = (reference_liquid_density(pressure_a_Pa) + reference_liquid_density(pressure_b_Pa)) / 2
    small = min(parameters.area_a_m2, parameters.area_b_m2)
    diameter_m = sqrt(4 * small / π)
    viscosity = VISCOSITY_M2_S * density
    threshold = parameters.critical_reynolds * viscosity * small / diameter_m
    reynolds_size = abs(mass_flow_kg_s) * diameter_m / (small * viscosity)
    contraction, expansion = area_change_losses(parameters, reynolds_size)
    # A가 크면 A→B는 축소다.
    if parameters.area_a_m2 > parameters.area_b_m2
        forward, reverse = contraction, expansion
    else
        forward, reverse = expansion, contraction
    end
    if parameters.loss_spec === :tabulated
        # |Re| < Re₁에서는 두 방향 표의 첫 값을 직선으로 잇는다. 첫 Re에서 조회한 값이 표의 첫 값이다.
        first_reynolds = DEFAULT_AREA_RE[1]
        signed_fraction = clamp(sign(mass_flow_kg_s) * reynolds_size / first_reynolds, -1, 1)
        loss = reverse + (forward - reverse) / 2 * (signed_fraction + 1)
    else
        loss = reverse + (forward - reverse) / 2 * (tanh(3 * mass_flow_kg_s / threshold) + 1)
    end
    recovery = mass_flow_kg_s^2 / (2 * density) * (1 / parameters.area_b_m2^2 - 1 / parameters.area_a_m2^2)
    drop = loss / (2 * density * small^2) * mass_flow_kg_s * sqrt(mass_flow_kg_s^2 + threshold^2)
    return pressure_a_Pa - pressure_b_Pa - recovery - drop
end

# 굽은 관 절반의 손실 (층류, Haaland 난류, 2000 < Re < 4000에서 3u² − 2u³ 이음).
function bend_half_loss(parameters, mass_flow_kg_s, density)
    diameter_m = parameters.diameter_m
    area_m2 = π * diameter_m^2 / 4
    length_m = parameters.bend_radius_m * parameters.angle_deg * π / 180
    laminar = VISCOSITY_M2_S * 64 / (2 * diameter_m^2 * area_m2) * (length_m / 2) * mass_flow_kg_s
    reynolds = abs(mass_flow_kg_s) * diameter_m / (area_m2 * VISCOSITY_M2_S * density)
    if reynolds <= 2000
        return laminar
    end
    friction = 1 / (-1.8 * log10(6.9 / reynolds + (parameters.roughness_m / (3.7 * diameter_m))^1.11))^2
    turbulent = (friction * length_m / (2 * diameter_m) + reference_bend_loss(parameters) / 2) *
        mass_flow_kg_s * abs(mass_flow_kg_s) / (2 * density * area_m2^2)
    if reynolds >= 4000
        return turbulent
    end
    u = (reynolds - 2000) / 2000
    weight = 3 * u^2 - 2 * u^3
    return (1 - weight) * laminar + weight * turbulent
end

# 압축성 없는 굽은 관의 잔차 p_A − p_B − 2Δp(ṁ, ρ(p̄)) − ρ(p̄) g Δz.
function rigid_bend_residual(parameters, pressure_a_Pa, pressure_b_Pa, mass_flow_kg_s)
    density = reference_liquid_density((pressure_a_Pa + pressure_b_Pa) / 2)
    gravity = density * GRAVITY_M_S2 * parameters.elevation_gain_m
    return pressure_a_Pa - pressure_b_Pa - 2 * bend_half_loss(parameters, mass_flow_kg_s, density) - gravity
end

"""
    bisect_root(f, lower, upper)

f(lower)과 f(upper)의 부호가 다른 구간을 반으로 나누어 f = 0의 근을 Float64 한 칸까지 좁힌다.
"""
function bisect_root(f, lower, upper)
    f_lower = f(lower)
    f_upper = f(upper)
    if f_lower == 0
        return lower
    end
    if f_upper == 0
        return upper
    end
    if sign(f_lower) == sign(f_upper)
        throw(ArgumentError("root is not bracketed"))
    end
    for _ in 1:2000
        middle = (lower + upper) / 2
        if middle == lower || middle == upper
            break
        end
        f_middle = f(middle)
        if f_middle == 0
            return middle
        end
        if sign(f_middle) == sign(f_lower)
            lower = middle
            f_lower = f_middle
        else
            upper = middle
        end
    end
    return (lower + upper) / 2
end

const PRESSURE_BRACKET_PA = (-5e6, 5e6)
const FLOW_BRACKET_KG_S = (-50.0, 50.0)

# 아래쪽 압력에 대해 줄어드는 식 f(p_B) = 0을 푼다. 구간 안에 근이 없으면 (유량이 너무 큼 또는 작음)
# 구간 끝을 돌려주어 바깥 이분법이 그 유량을 버리게 한다.
function downstream_pressure(f)
    lower, upper = PRESSURE_BRACKET_PA
    if f(lower) < 0
        return lower
    end
    if f(upper) > 0
        return upper
    end
    return bisect_root(f, lower, upper)
end

# F1: 질량 유량 ṁ이 정해지면 입구에서 출구로 각 이음의 아래쪽 압력을 차례로 푼다.
function f1_march(inlet_Pa, mass_flow_kg_s)
    pressures = zeros(8)
    pressures[1] = inlet_Pa
    flow_elements = (
        (pa, pb) -> constant_resistance_flow(F1_RESISTANCE, pa, pb) - mass_flow_kg_s,
        (pa, pb) -> elbow_flow(F1_SMOOTH_ELBOW, pa, pb) - mass_flow_kg_s,
        (pa, pb) -> area_change_residual(F1_EXPANSION, pa, pb, mass_flow_kg_s),
        (pa, pb) -> rigid_bend_residual(F1_BEND, pa, pb, mass_flow_kg_s),
        (pa, pb) -> area_change_residual(F1_CONTRACTION, pa, pb, mass_flow_kg_s),
        (pa, pb) -> elbow_flow(F1_MITER_ELBOW, pa, pb) - mass_flow_kg_s,
        (pa, pb) -> tabulated_resistance_residual(F1_TABULATED, pa, pb, mass_flow_kg_s),
    )
    for (i, element) in enumerate(flow_elements)
        upstream_Pa = pressures[i]
        pressures[i + 1] = downstream_pressure(pb -> element(upstream_Pa, pb))
    end
    return pressures
end

function f1_reference_outputs(inlet_Pa)
    mass_flow_kg_s = bisect_root(flow -> f1_march(inlet_Pa, flow)[end] - OUTLET_PA, FLOW_BRACKET_KG_S...)
    pressures = f1_march(inlet_Pa, mass_flow_kg_s)
    # 압력 순서: n1, n2, …, n8. n2~n7을 낸다.
    return vcat(mass_flow_kg_s, pressures[2:7])
end

# F2: 상태 (p_n2, p_I)에서 세 유량을 푼다.
function f2_flows(inlet_Pa, chamber_Pa, inside_Pa)
    inlet_flow = bisect_root(flow -> area_change_residual(F2_AREA_CHANGE, inlet_Pa, chamber_Pa, flow), FLOW_BRACKET_KG_S...)
    inside_density = reference_liquid_density(inside_Pa)
    half_gravity = inside_density * GRAVITY_M_S2 * F2_BEND.elevation_gain_m / 2
    # 포트 A: p_n2 − p_I − Δp(ṁ_A, ρ_I) − ρ_I g Δz/2 = 0.
    flow_a = bisect_root(flow -> chamber_Pa - inside_Pa - bend_half_loss(F2_BEND, flow, inside_density) - half_gravity,
        FLOW_BRACKET_KG_S...)
    # 포트 B: p_n3 = p_I + Δp(ṁ_B, ρ_I) − ρ_I g Δz/2, 엘보 흐름 ṁ_e(p_n3, p_out) = −ṁ_B.
    outlet_pressure(flow_b) = inside_Pa + bend_half_loss(F2_BEND, flow_b, inside_density) - half_gravity
    flow_b = bisect_root(flow -> flow + elbow_flow(F2_ELBOW, outlet_pressure(flow), OUTLET_PA), FLOW_BRACKET_KG_S...)
    return inlet_flow, flow_a, flow_b, outlet_pressure(flow_b)
end

function f2_inlet_pressure(t)
    amplitude, bias, frequency_Hz = IL_FITTINGS_INPUTS.F2
    return amplitude * sin(2π * frequency_Hz * t) + bias
end

function f2_rhs!(dx, x, t)
    chamber_Pa, inside_Pa = x
    inlet_flow, flow_a, flow_b, _ = f2_flows(f2_inlet_pressure(t), chamber_Pa, inside_Pa)
    bend_area = π * F2_BEND.diameter_m^2 / 4
    bend_volume = bend_area * F2_BEND.bend_radius_m * F2_BEND.angle_deg * π / 180
    # V ρ′(p) dp/dt = Σṁ.
    dx[1] = (inlet_flow - flow_a) / (F2_CHAMBER.volume_m3 * reference_density_slope(chamber_Pa))
    dx[2] = (flow_a + flow_b) / (bend_volume * reference_density_slope(inside_Pa))
    return nothing
end

function f2_reference_outputs(x, t)
    chamber_Pa, inside_Pa = x
    inlet_flow, _, flow_b, outlet_Pa = f2_flows(f2_inlet_pressure(t), chamber_Pa, inside_Pa)
    return [inlet_flow, -flow_b, chamber_Pa, outlet_Pa]
end

"""
    il_fittings_reference(name)

독립 기준해의 기록 시각 t [s]와 출력 행렬 (행: 센서, 열: 시각)을 만든다.
F1은 시각마다 직렬 이음 사슬을 이분법으로 Float64 한 칸까지 푼다.
F2는 2상태 ODE를 DOPRI5 (rtol 1e-12, atol 1e-6 Pa)로 푼다. 유량은 시각마다 이분법으로 푼다.
"""
function il_fittings_reference(name)
    times_s = collect(range(0.0, IL_FITTINGS_END_S; length=IL_FITTINGS_STEPS + 1))
    if name == "F1"
        amplitude, bias, frequency_Hz = IL_FITTINGS_INPUTS.F1
        columns = [f1_reference_outputs(amplitude * sin(2π * frequency_Hz * t) + bias) for t in times_s]
        return (times_s=times_s, outputs=reduce(hcat, columns))
    elseif name == "F2"
        x0 = [F2_CHAMBER.initial_pressure_Pa, F2_BEND.initial_pressure_Pa]
        problem = ODEProblem(f2_rhs!, x0, (0.0, IL_FITTINGS_END_S))
        integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-6))
        columns = [f2_reference_outputs(x0, 0.0)]
        for t in times_s[2:end]
            state = advance_dopri5_to!(integrator, t)
            push!(columns, f2_reference_outputs(copy(state), t))
        end
        return (times_s=times_s, outputs=reduce(hcat, columns))
    end
    throw(ArgumentError("unknown fittings model $name"))
end

"""
    il_fittings_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_fittings_<name>.csv`가 있으면 (t, 출력)을 읽고,
없으면 nothing을 돌려준다. PC MATLAB 큐가 이 파일을 만든다.
"""
function il_fittings_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_fittings_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    il_fittings_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function il_fittings_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
