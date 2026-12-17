# 작업 500b 열액체 이음 (Local Resistance, Elbow, Area Change (TL))의 시험 모델 T1과 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서 식과 단열 (엔탈피 보존)을 이 파일에서 다시 세워 푼다.
# 물성은 기본 열액체 (물) 표를 NuriNetwork의 표 조회 함수로 읽는다.
module TLFittingsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export TL_FITTINGS_STEPS, TL_FITTINGS_END_S, TL_FITTINGS_REFERENCE_LIMITS, build_tl_fittings_system,
    tl_fittings_reference, tl_fittings_simscape, tl_fittings_relative_error

const TL_FITTINGS_STEPS = 100
const TL_FITTINGS_END_S = 1.0
# 입구 저장조 압력 u(t) = A sin(2πνt) + b (A [Pa], b [Pa], ν [Hz]).
const TL_FITTINGS_INPUT = (2.5e5, 3e5, 1.0)
const INLET_TEMPERATURE_K = 330.0
const OUTLET_TEMPERATURE_K = 300.0
const OUTLET_PA = 2e5

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 한계는 측정값 (2026-12-17)의 4배를 유효 숫자 1개로 올린 값이다.
const TL_FITTINGS_REFERENCE_LIMITS = ((8e-15, 8e-15, 8e-15), (8e-15, 8e-15, 8e-15), (8e-15, 8e-15, 8e-15))

const T1_RESISTANCE = (forward_loss_coefficient=2.5, reverse_loss_coefficient=1.2, area_m2=2e-4, critical_reynolds=150)
const T1_SMOOTH_ELBOW = (elbow_type=:smooth, diameter_m=0.016, angle_deg=60, critical_reynolds=150)
const T1_EXPANSION = (loss_spec=:sudden, area_a_m2=2e-4, area_b_m2=5e-4, critical_reynolds=150)
const T1_CONTRACTION = (loss_spec=:gradual, area_a_m2=5e-4, area_b_m2=1.5e-4, cone_angle_deg=60,
    expansion_correction=1.1, contraction_correction=0.9, critical_reynolds=150)
const T1_MITER_ELBOW = (elbow_type=:miter, diameter_m=0.014, angle_deg=40, critical_reynolds=150)
const T1_TABULATED = (loss_spec=:tabulated, area_m2=1.5e-4, critical_reynolds=150)

"""
    build_tl_fittings_network()

T1: 사인 압력 입구 (330 K) → 유량 센서 → 일정 계수 국부 저항 → 부드러운 엘보 → 급격 확대 → 점진 축소 (60°)
→ 꺾인 엘보 → 표 국부 저항 → 출구 (2e5 Pa, 300 K). 출력: ṁ, Φ, (p, T) at n2, n4, n6.
"""
function build_tl_fittings_network()
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirTL(; pressure_input=true, reservoir_temperature_K=INLET_TEMPERATURE_K,
        area_m2=2e-4), "n0")
    add_component!(network, "flow_sensor", FlowRateSensorTL(), "n0", "n1")
    add_component!(network, "resistance", LocalResistanceTL(; T1_RESISTANCE...), "n1", "n2")
    add_component!(network, "smooth_elbow", ElbowTL(; T1_SMOOTH_ELBOW...), "n2", "n3")
    add_component!(network, "expansion", AreaChangeTL(; T1_EXPANSION...), "n3", "n4")
    add_component!(network, "contraction", AreaChangeTL(; T1_CONTRACTION...), "n4", "n5")
    add_component!(network, "miter_elbow", ElbowTL(; T1_MITER_ELBOW...), "n5", "n6")
    add_component!(network, "tabulated", LocalResistanceTL(; T1_TABULATED...), "n6", "n7")
    add_component!(network, "outlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA,
        reservoir_temperature_K=OUTLET_TEMPERATURE_K, area_m2=1.5e-4), "n7")
    for node in ("n2", "n4", "n6")
        add_component!(network, "sensor_$node", PressureTemperatureSensorTL(; temperature=true), node)
    end
    return network
end

function build_tl_fittings_system()
    amplitude, bias, frequency_Hz = TL_FITTINGS_INPUT
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_tl_fittings_network()))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID

density(T, p) = NuriNetwork.tl_density(FLUID, T, p).value
viscosity(T, p) = NuriNetwork.tl_kinematic_viscosity(FLUID, T, p).value
# 비엔탈피 h = u + p/ρ [J/kg].
enthalpy(T, p) = NuriNetwork.tl_internal_energy(FLUID, T, p).value + p / density(T, p)

# h(T, p) = h를 T에 대해 Newton으로 푼다 (∂h/∂T는 중심 차분).
function temperature_from_enthalpy(h, p, guess)
    T = guess
    for _ in 1:50
        slope = (enthalpy(T + 1e-3, p) - enthalpy(T - 1e-3, p)) / 2e-3
        step = (enthalpy(T, p) - h) / slope
        T -= step
        if abs(step) < 1e-13 * T
            break
        end
    end
    return T
end

function lookup(grid, values, x)
    if x <= grid[1]
        return values[1]
    end
    if x >= grid[end]
        return values[end]
    end
    i = findlast(g -> g <= x, grid)
    return values[i] + (values[i + 1] - values[i]) * (x - grid[i]) / (grid[i + 1] - grid[i])
end

const FRICTION_MM = [5, 10, 15, 20, 25, 32, 40, 50, 72.5, 100, 125, 150, 225, 350, 609.5]
const FRICTION = [0.035, 0.029, 0.027, 0.025, 0.023, 0.022, 0.021, 0.019, 0.018, 0.017, 0.016, 0.015, 0.014, 0.013, 0.012]

function elbow_loss(parameters)
    friction = lookup(FRICTION_MM, FRICTION, parameters.diameter_m * 1000)
    if parameters.elbow_type === :smooth
        angle = parameters.angle_deg
        return 30 * friction * (0.0148 * angle - 3.9716e-5 * angle^2)
    end
    return friction * lookup([0, 15, 30, 45, 60, 75, 90], [2, 4, 8, 15, 25, 40, 60], parameters.angle_deg)
end

orifice(dp, rho, area, loss, critical) = area * sqrt(2 * rho / loss) * dp / (dp^2 + critical^2)^0.25

# 각 이음의 잔차 r(p_A, p_B, ṁ, ρ̄, ν̄). p_B에 대해 줄고 p_A에 대해 는다.
function resistance_residual(pa, pb, flow, rho, nu)
    parameters = T1_RESISTANCE
    diameter = sqrt(4 * parameters.area_m2 / π)
    forward = parameters.forward_loss_coefficient
    reverse = parameters.reverse_loss_coefficient
    critical = rho / 2 * (forward + reverse) / 2 * (nu * parameters.critical_reynolds / diameter)^2
    loss = reverse + (forward - reverse) / 2 * (tanh(3 * (pa - pb) / critical) + 1)
    return orifice(pa - pb, rho, parameters.area_m2, loss, critical) - flow
end

function elbow_residual(parameters, pa, pb, flow, rho, nu)
    loss = elbow_loss(parameters)
    critical = rho / 2 * loss * (nu * parameters.critical_reynolds / parameters.diameter_m)^2
    return orifice(pa - pb, rho, π * parameters.diameter_m^2 / 4, loss, critical) - flow
end

function area_change_residual(parameters, pa, pb, flow, rho, nu)
    small = min(parameters.area_a_m2, parameters.area_b_m2)
    ratio = small / max(parameters.area_a_m2, parameters.area_b_m2)
    diameter = sqrt(4 * small / π)
    threshold = parameters.critical_reynolds * nu * rho * small / diameter
    if parameters.loss_spec === :sudden
        contraction = 0.5 * (1 - ratio)
        expansion = (1 - ratio)^2
    else
        half_sine = sin(parameters.cone_angle_deg * π / 360)
        if parameters.cone_angle_deg <= 45
            contraction = 0.8 * parameters.contraction_correction * half_sine * (1 - ratio)
            expansion = 2.6 * parameters.expansion_correction * half_sine * (1 - ratio)^2
        else
            contraction = parameters.contraction_correction / 2 * sqrt(half_sine) * (1 - ratio)
            expansion = parameters.expansion_correction * (1 - ratio)^2
        end
    end
    if parameters.area_a_m2 > parameters.area_b_m2
        forward, reverse = contraction, expansion
    else
        forward, reverse = expansion, contraction
    end
    loss = reverse + (forward - reverse) / 2 * (tanh(3 * flow / threshold) + 1)
    recovery = flow^2 / (2 * rho) * (1 / parameters.area_b_m2^2 - 1 / parameters.area_a_m2^2)
    drop = loss / (2 * rho * small^2) * flow * sqrt(flow^2 + threshold^2)
    return pa - pb - recovery - drop
end

const DEFAULT_RE = [-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000]
const DEFAULT_K = [0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2]

function tabulated_residual(pa, pb, flow, rho, nu)
    area = T1_TABULATED.area_m2
    diameter = sqrt(4 * area / π)
    reynolds = flow * diameter / (area * nu * rho)
    loss = lookup(DEFAULT_RE, DEFAULT_K, reynolds)
    critical_loss = lookup(DEFAULT_RE, DEFAULT_K, T1_TABULATED.critical_reynolds)
    critical = rho / 2 * critical_loss * (nu * T1_TABULATED.critical_reynolds / diameter)^2
    return orifice(pa - pb, rho, area, loss, critical) - flow
end

const ELEMENTS = (
    (pa, pb, flow, rho, nu) -> resistance_residual(pa, pb, flow, rho, nu),
    (pa, pb, flow, rho, nu) -> elbow_residual(T1_SMOOTH_ELBOW, pa, pb, flow, rho, nu),
    (pa, pb, flow, rho, nu) -> area_change_residual(T1_EXPANSION, pa, pb, flow, rho, nu),
    (pa, pb, flow, rho, nu) -> area_change_residual(T1_CONTRACTION, pa, pb, flow, rho, nu),
    (pa, pb, flow, rho, nu) -> elbow_residual(T1_MITER_ELBOW, pa, pb, flow, rho, nu),
    (pa, pb, flow, rho, nu) -> tabulated_residual(pa, pb, flow, rho, nu),
)

function bisect(f, lower, upper)
    f_lower = f(lower)
    if sign(f_lower) == sign(f(upper))
        throw(ArgumentError("root is not bracketed"))
    end
    for _ in 1:200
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

# 원소 잔차를 (p_A, T_A), (p_B, T_B)에서 계산한다. 풍상 온도는 절점 온도이고 ρ̄, ν̄는 두 절점 값의 평균이다.
function element_residual(element, pa, ta, pb, tb, flow)
    rho = (density(ta, pa) + density(tb, pb)) / 2
    nu = (viscosity(ta, pa) + viscosity(tb, pb)) / 2
    return element(pa, pb, flow, rho, nu)
end

const PRESSURE_RANGE = (2e4, 2e6)

# 압력 구간 안에서 f = 0을 푼다. 근이 없으면 |f|가 작은 끝을 돌려주어 바깥 이분법이 그 유량을 버리게 한다.
function solve_in_range(f)
    lower, upper = PRESSURE_RANGE
    f_lower = f(lower)
    f_upper = f(upper)
    if sign(f_lower) == sign(f_upper)
        return abs(f_lower) < abs(f_upper) ? lower : upper
    end
    return bisect(f, lower, upper)
end

# ṁ ≥ 0: 입구에서 시작해 아래쪽 압력을 차례로 푼다 (단열이라 모든 절점의 h는 입구 h).
# ṁ < 0: 출구에서 시작해 위쪽 압력을 거꾸로 푼다. 압력과 온도를 절점 순서 (n1, …, n7)로 돌려준다.
function march(inlet_Pa, flow)
    pressures = zeros(7)
    temperatures = zeros(7)
    if flow >= 0
        h = enthalpy(INLET_TEMPERATURE_K, inlet_Pa)
        pressures[1] = inlet_Pa
        temperatures[1] = INLET_TEMPERATURE_K
        for (i, element) in enumerate(ELEMENTS)
            pa = pressures[i]
            ta = temperatures[i]
            residual(pb) = element_residual(element, pa, ta, pb, temperature_from_enthalpy(h, pb, ta), flow)
            pressures[i + 1] = solve_in_range(residual)
            temperatures[i + 1] = temperature_from_enthalpy(h, pressures[i + 1], ta)
        end
    else
        h = enthalpy(OUTLET_TEMPERATURE_K, OUTLET_PA)
        pressures[7] = OUTLET_PA
        temperatures[7] = OUTLET_TEMPERATURE_K
        for i in 6:-1:1
            element = ELEMENTS[i]
            pb = pressures[i + 1]
            tb = temperatures[i + 1]
            residual(pa) = element_residual(element, pa, temperature_from_enthalpy(h, pa, tb), pb, tb, flow)
            pressures[i] = solve_in_range(residual)
            temperatures[i] = temperature_from_enthalpy(h, pressures[i], tb)
        end
    end
    return pressures, temperatures, h
end

# 끝 압력의 어긋남 g(ṁ). ṁ에 대해 줄고 ṁ = 0에서 p_in − p_out이다.
function end_mismatch(inlet_Pa, flow)
    pressures, _, _ = march(inlet_Pa, flow)
    if flow >= 0
        return pressures[7] - OUTLET_PA
    end
    return inlet_Pa - pressures[1]
end

function reference_outputs(inlet_Pa)
    if inlet_Pa >= OUTLET_PA
        flow = bisect(m -> end_mismatch(inlet_Pa, m), 0.0, 20.0)
    else
        flow = bisect(m -> end_mismatch(inlet_Pa, m), -20.0, 0.0)
    end
    pressures, temperatures, h = march(inlet_Pa, flow)
    # 절점 n2, n4, n6은 배열 위치 2, 4, 6이다.
    return [flow, flow * h, pressures[2], temperatures[2], pressures[4], temperatures[4], pressures[6], temperatures[6]]
end

"""
    tl_fittings_reference()

T1의 독립 기준해다. 시각마다 단열 직렬 사슬을 이분법으로 푼다 (h는 풍상 저장조 값으로 보존).
포트 대류의 작은 열전도 (G ≈ 2·10⁻⁶ kg/s)는 넣지 않는다.
"""
function tl_fittings_reference()
    amplitude, bias, frequency_Hz = TL_FITTINGS_INPUT
    times_s = collect(range(0.0, TL_FITTINGS_END_S; length=TL_FITTINGS_STEPS + 1))
    columns = [reference_outputs(amplitude * sin(2π * frequency_Hz * t) + bias) for t in times_s]
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    tl_fittings_simscape()

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_fittings_T1.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_fittings_simscape()
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_fittings_T1.csv")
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
    tl_fittings_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다. 온도 행은 273.15 K를 뺀 값으로 잰다.
"""
function tl_fittings_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        offset = row in (4, 6, 8) ? 273.15 : 0.0
        scale = maximum(x -> abs(x - offset), reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
