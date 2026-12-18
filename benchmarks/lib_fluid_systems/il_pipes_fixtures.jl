# 작업 501c, 501d Fluids Pipe (IL)의 시험 모델 P1 (강체 벽), P2 (유연 벽, EL 입력)와 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서 식 (분할 경계 식, 분할 질량 식, 마찰 3방식)을 이 파일에서 다시 세운다.
# 밀도 ρ(p) = ρ₀ exp((p − p_atm)/β) (공기 없음)도 따로 쓴다. 대수 미지수는 이분법, 상태는 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
module ILPipesFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export IL_PIPES_MODELS, IL_PIPES_STEPS, IL_PIPES_END_S, IL_PIPES_REFERENCE_LIMITS, IL_PIPES_FLUID, P1_PIPE1, P1_PIPE2, P1_PIPE3, P2_PIPE1, P2_PIPE2,
    build_il_pipes_network, build_il_pipes_system, il_pipes_reference, il_pipes_simscape, il_pipes_relative_error

const IL_PIPES_MODELS = ("P1", "P2")
const IL_PIPES_STEPS = 100
const IL_PIPES_END_S = 1.0
# 입구 압력 u(t) = A sin(2πνt) + b. 출구 2 bar보다 낮아지는 구간이 있어 역류를 지난다.
const IL_PIPES_INPUT = (3e5, 4e5, 1.0)
const IL_PIPES_FLUID = (density_kg_m3=870, bulk_modulus_Pa=2e7, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERIC_PA = 101325.0
const GRAVITY_M_S2 = 9.81
const OUTLET_PA = 2e5

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
const IL_PIPES_REFERENCE_LIMITS = (P1=((2e-5, 2e-7, 2e-9), (7e-6, 2e-7, 3e-9), (2e-5, 1e-7, 4e-9)),
    P2=((4e-5, 5e-7, 4e-9), (5e-5, 3e-7, 4e-9), (4e-5, 4e-7, 9e-9)))

# 관 1: Haaland, 등가 길이, 원 (d 10 mm), 3분할, 높이 +1.5 m.
const P1_PIPE1 = (segments=3, length_m=5, geometry=:circular, diameter_m=0.01, elevation_gain_m=1.5, friction=:haaland,
    local_resistance=:equivalent_length, added_length_m=1, roughness_m=2e-5, initial_pressure_Pa=[3e5, 2.5e5, 2e5])
# 관 2: 표 마찰, 손실 계수, 직사각형 (12 × 8 mm), 2분할, 높이 −1 m.
const P1_PIPE2 = (segments=2, length_m=3, geometry=:rectangular, width_m=0.012, height_m=0.008, elevation_gain_m=-1.0,
    friction=:tabulated, local_resistance=:loss_coefficient, loss_coefficient=1.5, initial_pressure_Pa=2e5)
# 관 3: 공칭 압력 강하, 압축성 없음, 원 (d 12 mm), 높이 +0.5 m.
const P1_PIPE3 = (length_m=2, geometry=:circular, diameter_m=0.012, elevation_gain_m=0.5, friction=:nominal,
    nominal_mass_flow_kg_s=[0.1, 0.5], nominal_pressure_drop_Pa=[2e3, 4.5e4], dynamic_compressibility=false)

# P2 관 1: 다선형 탄성 벽 (무른 재료, 얇은 벽), 2분할, Haaland, 원 10 mm.
const P2_PIPE1 = (segments=2, length_m=4, geometry=:circular, diameter_m=0.01, elevation_gain_m=0.0, friction=:haaland,
    roughness_m=2e-5, initial_pressure_Pa=[3e5, 2.5e5], wall=:multilinear_elastic, wall_thickness_m=1e-4,
    youngs_modulus_Pa=1e9, poisson_ratio=0.3, stress_table_Pa=[1e6, 5e6], strain_table=[1e-3, 0.02],
    wall_time_constant_s=0.02)
# P2 관 2: 면적 표 벽, 1분할, 높이는 EL 입력 (0.5 sin 2πt [m]).
const P2_PIPE2 = (segments=1, length_m=3, geometry=:circular, diameter_m=0.012, friction=:haaland, roughness_m=2e-5,
    initial_pressure_Pa=2.2e5, wall=:area_table, gauge_pressure_table_Pa=[1e4, 2e5, 5e5],
    area_gain_table_m2=[1e-6, 4e-6, 1.5e-5], wall_time_constant_s=0.01, elevation_input=true)
const P2_ELEVATION = (0.5, 0.0, 1.0)

"""
    build_il_pipes_network(name="P1")

P1: 사인 압력 입구 (1~7 bar) → 유량 센서 → 관 1 → n2 → 관 2 → n3 → 유량 센서 → 관 3 → 출구 (2 bar).
출력: 입구 ṁ, n3 쪽 ṁ, n2의 p, n3의 p.
P2: 사인 압력 입구 → 유량 센서 → 관 1 (다선형 탄성 벽) → n2 → 관 2 (면적 표 벽, EL 입력) → n3 → 유량 센서 → 출구 (2 bar).
입력은 (입구 압력, 관 2의 EL)이다. 출력: 입구 ṁ, 출구 ṁ, n2의 p.
"""
function build_il_pipes_network(name="P1")
    network = PhysicalNetwork()
    if name == "P2"
        add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_PIPES_FLUID...), "n0")
        add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "n0")
        add_component!(network, "sensor_in", FlowRateSensorIL(), "n0", "n1")
        add_component!(network, "pipe1", FluidsPipeIL(; P2_PIPE1...), "n1", "n2")
        add_component!(network, "pipe2", FluidsPipeIL(; P2_PIPE2...), "n2", "n3")
        add_component!(network, "sensor_out", FlowRateSensorIL(), "n3", "n4")
        add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA), "n4")
        add_component!(network, "sensor_p2", PressureSensorIL(; pressure_measure=:absolute), "n2")
        return network
    end
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_PIPES_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_input=true), "n0")
    add_component!(network, "sensor_in", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "pipe1", FluidsPipeIL(; P1_PIPE1...), "n1", "n2")
    add_component!(network, "pipe2", FluidsPipeIL(; P1_PIPE2...), "n2", "n3")
    add_component!(network, "sensor_mid", FlowRateSensorIL(), "n3", "n4")
    add_component!(network, "pipe3", FluidsPipeIL(; P1_PIPE3...), "n4", "n5")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA), "n5")
    add_component!(network, "sensor_p2", PressureSensorIL(; pressure_measure=:absolute), "n2")
    add_component!(network, "sensor_p3", PressureSensorIL(; pressure_measure=:absolute), "n3")
    return network
end

function build_il_pipes_system(name="P1")
    amplitude, bias, frequency_Hz = IL_PIPES_INPUT
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_il_pipes_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    if name == "P2"
        amplitude, bias, frequency_Hz = P2_ELEVATION
        add_block!(system, "u2", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
        connect!(system, ("u2", 1), ("net", 2))
    end
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const RHO0 = IL_PIPES_FLUID.density_kg_m3
const BETA = IL_PIPES_FLUID.bulk_modulus_Pa
const NU = IL_PIPES_FLUID.kinematic_viscosity_m2_s
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
density_slope(p) = density(p) / BETA

function bisect(f, lower, upper)
    f_lower = f(lower)
    for _ in 1:300
        middle = (lower + upper) / 2
        if middle == lower || middle == upper
            break
        end
        f_middle = f(middle)
        if (f_middle > 0) == (f_lower > 0)
            lower, f_lower = middle, f_middle
        else
            upper = middle
        end
    end
    return (lower + upper) / 2
end

const REYNOLDS_TABLE = (400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8)
const FRICTION_TABLE = (0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214)

function table_friction(reynolds)
    reynolds <= REYNOLDS_TABLE[1] && return FRICTION_TABLE[1]
    for k in 1:(length(REYNOLDS_TABLE) - 1)
        if reynolds < REYNOLDS_TABLE[k + 1]
            return FRICTION_TABLE[k] + (FRICTION_TABLE[k + 1] - FRICTION_TABLE[k]) * (reynolds - REYNOLDS_TABLE[k]) /
                (REYNOLDS_TABLE[k + 1] - REYNOLDS_TABLE[k])
        end
    end
    return FRICTION_TABLE[end]
end

# 관마다 (S, D_h, N, 반 분할 길이, 반 분할 손실 계수, 반 분할 높이 g δz, 마찰 방식, 공칭 계수/(2N)).
function pipe_data(p)
    if p.geometry === :circular
        area, diameter = π * p.diameter_m^2 / 4, p.diameter_m
    else
        area, diameter = p.width_m * p.height_m, 2 * p.width_m * p.height_m / (p.width_m + p.height_m)
    end
    segments = get(p, :segments, 1)
    if p.friction === :nominal
        flows, drops = p.nominal_mass_flow_kg_s, p.nominal_pressure_drop_Pa
        nominal = sum(drops .* flows .^ 2) / sum(flows .^ 4) / (2 * segments)
        return (area=area, diameter=diameter, N=segments, half_length=0.0, half_loss=0.0,
            height=GRAVITY_M_S2 * p.elevation_gain_m / (2 * segments), friction=:nominal, nominal=nominal,
            roughness=0.0)
    end
    # 표 마찰은 국부 저항을 쓰지 않는다 (Simscape 손실 계수 시험, 2026-12-18).
    if p.friction === :tabulated
        half_length, half_loss = p.length_m / (2 * segments), 0.0
    elseif p.local_resistance === :equivalent_length
        half_length, half_loss = (p.length_m + p.added_length_m) / (2 * segments), 0.0
    else
        half_length, half_loss = p.length_m / (2 * segments), p.loss_coefficient / (2 * segments)
    end
    roughness = (get(p, :roughness_m, 1.52e-6) / diameter / 3.7)^1.11
    # 층류 계수: 원 64. 직사각형은 Simscape 측정 (α 0.5 → 62.20, α 1 → 56.92 사이 직선)이다.
    shape = 64.0
    if p.geometry === :rectangular
        ratio = min(p.width_m, p.height_m) / max(p.width_m, p.height_m)
        if ratio < 0.5
            throw(ArgumentError("기준해의 직사각형 층류 계수는 α ≥ 0.5만 쓴다"))
        end
        shape = 62.2 + (56.92 - 62.2) * (ratio - 0.5) / 0.5
    end
    return (area=area, diameter=diameter, N=segments, half_length=half_length, half_loss=half_loss, shape=shape,
        height=GRAVITY_M_S2 * p.elevation_gain_m / (2 * segments), friction=p.friction, nominal=0.0,
        roughness=roughness, volume=area * p.length_m / segments)
end

const PIPE1 = pipe_data(P1_PIPE1)
const PIPE2 = pipe_data(P1_PIPE2)
const PIPE3 = pipe_data(P1_PIPE3)

# 반 분할 손실 δ(q, ρ). 층류 λ = 64, Re 2000~4000에서 3u² − 2u³ 이음. 공칭은 K_p/(2N) q √(q² + 1e-12).
function half_loss(d, q, rho)
    if d.friction === :nominal
        return d.nominal * q * sqrt(q^2 + 1e-12)
    end
    laminar = NU * d.shape * d.half_length / (2 * d.diameter^2 * d.area) * q
    reynolds = abs(q) * d.diameter / (d.area * NU * rho)
    reynolds <= 2000 && return laminar
    f = d.friction === :haaland ? 1 / (-1.8 * log10(6.9 / reynolds + d.roughness))^2 : table_friction(reynolds)
    turbulent = (f * d.half_length / d.diameter + d.half_loss) * q * abs(q) / (2 * rho * d.area^2)
    reynolds >= 4000 && return turbulent
    u = (reynolds - 2000) / 2000
    w = 3u^2 - 2u^3
    return (1 - w) * laminar + w * turbulent
end

# 분할 경계 유량: 왼쪽 압력 − 오른쪽 압력 = 손실 + 높이 (왼쪽 분할의 반, 오른쪽 분할의 반, 없는 쪽은 뺀다).
# d_right는 오른쪽 분할의 자료다 (유연 벽은 분할마다 단면이 다르다).
function boundary_flow(d, left, right, left_inside::Bool, right_inside::Bool; d_right=d)
    function residual(q)
        value = left - right
        if left_inside
            value -= half_loss(d, q, density(left)) + density(left) * d.height
        end
        if right_inside
            value -= half_loss(d_right, q, density(right)) + density(right) * d_right.height
        end
        return value
    end
    return bisect(residual, -5.0, 5.0)
end

# 압축성 없는 관 3: p_n − p_out = 2 δ(q, ρ̄) + ρ̄ g Δz (N = 1).
function rigid_flow(d, left, right)
    rho = density((left + right) / 2)
    return bisect(q -> left - right - 2 * half_loss(d, q, rho) - rho * 2 * d.height, -5.0, 5.0)
end

# 상태 x = [관 1 분할 압력 3개, 관 2 분할 압력 2개]에서 경계 유량과 절점 압력을 푼다.
function solve(x, t)
    amplitude, bias, frequency = IL_PIPES_INPUT
    inlet = amplitude * sin(2π * frequency * t) + bias
    p1 = x[1:3]
    p2 = x[4:5]
    q1 = zeros(4)
    q2 = zeros(3)
    q1[1] = boundary_flow(PIPE1, inlet, p1[1], false, true)
    q1[2] = boundary_flow(PIPE1, p1[1], p1[2], true, true)
    q1[3] = boundary_flow(PIPE1, p1[2], p1[3], true, true)
    # n2: 관 1 끝 유량 = 관 2 처음 유량.
    out1(pn) = boundary_flow(PIPE1, p1[3], pn, true, false)
    in2(pn) = boundary_flow(PIPE2, pn, p2[1], false, true)
    p_n2 = bisect(pn -> out1(pn) - in2(pn), 0.0, 2e6)
    q1[4] = out1(p_n2)
    q2[1] = q1[4]
    q2[2] = boundary_flow(PIPE2, p2[1], p2[2], true, true)
    # n3: 관 2 끝 유량 = 관 3 유량.
    out2(pn) = boundary_flow(PIPE2, p2[2], pn, true, false)
    p_n3 = bisect(pn -> out2(pn) - rigid_flow(PIPE3, pn, OUTLET_PA), 0.0, 2e6)
    q2[3] = out2(p_n3)
    return (q1=q1, q2=q2, p_n2=p_n2, p_n3=p_n3)
end

function rhs!(dx, x, t)
    s = solve(x, t)
    for i in 1:3
        dx[i] = (s.q1[i] - s.q1[i + 1]) / (PIPE1.volume * density_slope(x[i]))
    end
    for i in 1:2
        dx[3 + i] = (s.q2[i] - s.q2[i + 1]) / (PIPE2.volume * density_slope(x[3 + i]))
    end
    return nothing
end

function p1_outputs(x, t)
    s = solve(x, t)
    return [s.q1[1], s.q2[3], s.p_n2, s.p_n3]
end

# ---------------------------------------------------------------------------
# P2: 유연 벽 (벽 법칙은 문서 식을 따로 쓴다)
# ---------------------------------------------------------------------------

const W1 = merge(pipe_data(merge(P2_PIPE1, (local_resistance=:equivalent_length, added_length_m=1.0))), (volume=0.0,))
const W2 = merge(pipe_data(merge(P2_PIPE2, (local_resistance=:equivalent_length, added_length_m=1.0, elevation_gain_m=0.0))),
    (volume=0.0,))
const W1_NOMINAL_VOLUME = π * 0.01^2 / 4 * 4 / 2
const W2_NOMINAL_AREA = π * 0.012^2 / 4

# 다선형 탄성: ε = (σ_h − ν σ_h/2)/E + (3/2)(1/E_s − 1/E) σ_h/2, σ_h = p_g D/(2t), σ_v = √(3/4) σ_h, E_s = σ_v/ε_tot(σ_v).
# D는 현재 지름이다 (Simscape 기록: 정적 지름 0.01034385801 m at p_g 198675 Pa와 3e-10까지 맞음).
function w1_static_diameter(gauge, D)
    E, nu, t = 1e9, 0.3, 1e-4
    hoop = gauge * D / (2t)
    strain = (hoop - nu * hoop / 2) / E
    von_mises = abs(sqrt(3 / 4) * hoop)
    total = von_mises <= 1e6 ? von_mises / E : 1e-3 + (0.02 - 1e-3) * (von_mises - 1e6) / (5e6 - 1e6)
    if total > 0
        strain += 3 / 2 * (total / von_mises - 1 / E) * hoop / 2
    end
    return 0.01 * (1 + strain)
end

# 정적 지름의 고정점 D = D_static(p_g, D).
function w1_initial_diameter(gauge)
    D = 0.01
    for _ in 1:1000
        D = w1_static_diameter(gauge, D)
    end
    return D
end

# 늘어난 단면의 분할 자료: 관 1은 지름 D (S = πD²/4), 관 2는 면적 S (D_h = D_N √(S/S_N)).
# 상대 거칠기도 현재 지름을 쓴다.
w1_segment(D) = merge(W1, (area=π * D^2 / 4, diameter=D, roughness=(2e-5 / D / 3.7)^1.11))
function w2_segment(S)
    D = 0.012 * sqrt(S / W2_NOMINAL_AREA)
    return merge(W2, (area=S, diameter=D, roughness=(2e-5 / D / 3.7)^1.11))
end

# 면적 표: S_static = S_N + ΔS(p_g), 선형 보간과 선형 연장.
function w2_static_area(gauge)
    table, values = (1e4, 2e5, 5e5), (1e-6, 4e-6, 1.5e-5)
    k = gauge < table[2] ? 1 : 2
    return W2_NOMINAL_AREA + values[k] + (values[k + 1] - values[k]) * (gauge - table[k]) / (table[k + 1] - table[k])
end

# 관 2의 경계 유량 (높이 g EL/2를 반 분할마다).
function w2_flow(left, right, left_inside, right_inside, elevation, area)
    d = merge(w2_segment(area), (height=GRAVITY_M_S2 * elevation / 2,))
    return boundary_flow(d, left, right, left_inside, right_inside)
end

# 상태 x = [관 1 p₁, p₂, D₁, D₂, 관 2 p, S].
function p2_solve(x, t)
    amplitude, bias, frequency = IL_PIPES_INPUT
    inlet = amplitude * sin(2π * frequency * t) + bias
    elevation = P2_ELEVATION[1] * sin(2π * P2_ELEVATION[3] * t) + P2_ELEVATION[2]
    q1 = zeros(3)
    q1[1] = boundary_flow(w1_segment(x[3]), inlet, x[1], false, true)
    q1[2] = boundary_flow(w1_segment(x[3]), x[1], x[2], true, true; d_right=w1_segment(x[4]))
    out1(pn) = boundary_flow(w1_segment(x[4]), x[2], pn, true, false)
    p_n2 = bisect(pn -> out1(pn) - w2_flow(pn, x[5], false, true, elevation, x[6]), 0.0, 2e6)
    q1[3] = out1(p_n2)
    q2 = (q1[3], w2_flow(x[5], OUTLET_PA, true, false, elevation, x[6]))
    return (q1=q1, q2=q2, p_n2=p_n2)
end

function p2_rhs!(dx, x, t)
    s = p2_solve(x, t)
    for i in 1:2
        diameter_rate = (w1_static_diameter(x[i] - ATMOSPHERIC_PA, x[2 + i]) - x[2 + i]) / 0.02
        ratio = x[2 + i] / 0.01
        volume = W1_NOMINAL_VOLUME * ratio^2
        volume_rate = W1_NOMINAL_VOLUME * 2 * ratio * diameter_rate / 0.01
        dx[2 + i] = diameter_rate
        dx[i] = (s.q1[i] - s.q1[i + 1] - density(x[i]) * volume_rate) / (volume * density_slope(x[i]))
    end
    area_rate = (w2_static_area(x[5] - ATMOSPHERIC_PA) - x[6]) / 0.01
    dx[6] = area_rate
    dx[5] = (s.q2[1] - s.q2[2] - density(x[5]) * area_rate * 3) / (x[6] * 3 * density_slope(x[5]))
    return nothing
end

function p2_outputs(x, t)
    s = p2_solve(x, t)
    return [s.q1[1], s.q2[2], s.p_n2]
end

"""
    il_pipes_reference(name="P1")

P1, P2의 독립 기준해다. 상태 (P1 분할 압력 5개, P2 압력과 벽 변수 6개)를 NuriODE DOPRI5 (rtol 1e-12)로 적분하고
시각마다 경계 유량과 절점 압력을 이분법으로 푼다.
"""
function il_pipes_reference(name="P1")
    times_s = collect(range(0.0, IL_PIPES_END_S; length=IL_PIPES_STEPS + 1))
    if name == "P2"
        x0 = [P2_PIPE1.initial_pressure_Pa; w1_initial_diameter.(P2_PIPE1.initial_pressure_Pa .- ATMOSPHERIC_PA); P2_PIPE2.initial_pressure_Pa; w2_static_area(P2_PIPE2.initial_pressure_Pa - ATMOSPHERIC_PA)]
        f!, outputs = p2_rhs!, p2_outputs
    else
        x0 = [P1_PIPE1.initial_pressure_Pa; fill(P1_PIPE2.initial_pressure_Pa, 2)]
        f!, outputs = rhs!, p1_outputs
    end
    problem = ODEProblem(f!, x0, (0.0, IL_PIPES_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-6))
    columns = [outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    il_pipes_simscape(name="P1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_pipes_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function il_pipes_simscape(name="P1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_pipes_$name.csv")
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
    il_pipes_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function il_pipes_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
