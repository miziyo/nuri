# 작업 501l 부분 충전 관 (IL)의 시험 모델 PF1, PF2와 독립 기준해다.
# 회로 (MATLAB simscape_lib_fluid_systems_partially_filled_pipe.m과 같다): 물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0.
#   대기 저장조 n0 = 관 A 쪽 (유량 센서 a → n0). 압력 입력 저장조 nb (p = p_atm + u1, u1 = 30000 + 15000 sin(πt) Pa)
#   → 유량 센서 → b → 관 B. 관은 기본값 (길이 5, 면적 0.01, D_h 0.1128, H 5, L_add 1, ε 15e-6), 시작 수위 5 m.
#   액위 신호 AL: PF1 = 1 m (늘 잠김), PF2 = 0.5 sin(πt/2 + π/4) m (1.5 s에 드러나고 3.5 s에 다시 잠긴다).
#   ρ₀는 시작 평균 압력 p_atm + 15000 Pa의 밀도다.
# 출력: a → n0 유량 (= −ṁ_A), ṁ_B [kg/s], 관 수위 l [m].
# 기준해는 블록 코드를 쓰지 않는다: 시각마다 운동량 식을 ṁ에 대해 이분법으로 풀고, 드러난 구간의 수위는
# 4차 Runge-Kutta (간격 2e-5 s)로 적분한다.
module PartiallyFilledPipeFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!, simulate

export PARTIALLY_FILLED_PIPE_MODELS, PARTIALLY_FILLED_PIPE_STEPS, PARTIALLY_FILLED_PIPE_END_S,
    build_partially_filled_pipe_system, partially_filled_pipe_reference, partially_filled_pipe_simscape,
    partially_filled_pipe_relative_error

const PARTIALLY_FILLED_PIPE_MODELS = ("PF1", "PF2")
const PARTIALLY_FILLED_PIPE_STEPS = 200
const PARTIALLY_FILLED_PIPE_END_S = 4.0
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERE_PA = 101325.0
# u1 = 30000 + 15000 sin(πt) [Pa].
const B_PRESSURE = (amplitude=15000.0, bias=30000.0, frequency_Hz=0.5)
# PF2 AL = 0.5 sin(πt/2 + π/4) [m].
const LEVEL_SIGNAL = (amplitude=0.5, frequency_Hz=0.25, phase_rad=π / 4)
const DENSITY_PRESSURE_PA = ATMOSPHERE_PA + 15000.0
const PIPE = (length_m=5.0, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5.0, initial_level_m=5.0,
    gravity_m_s2=9.81, added_length_m=1.0, roughness_m=15e-6, laminar_reynolds=2000.0, turbulent_reynolds=4000.0,
    shape_factor=64.0)

function partially_filled_pipe_network()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", ReservoirIL(; pressure_input=true), "nb")
    add_component!(network, "flow_a", FlowRateSensorIL(), "a", "n0")
    add_component!(network, "flow_b", FlowRateSensorIL(), "nb", "b")
    add_component!(network, "pipe", PartiallyFilledPipeIL(; PIPE..., density_pressure_Pa=DENSITY_PRESSURE_PA), "a", "b")
    return network
end

"""
    build_partially_filled_pipe_system(name)

입력: (1) B 저장조 압력 p_atm + u1, (2) AL. 출력: a → n0 유량, ṁ_B [kg/s], 관 수위 [m].
"""
function build_partially_filled_pipe_system(name)
    system = BlockSystem()
    add_block!(system, "pressure", SineWave(; amplitude=B_PRESSURE.amplitude, bias=ATMOSPHERE_PA + B_PRESSURE.bias,
        frequency_Hz=B_PRESSURE.frequency_Hz, phase_rad=0.0))
    if name == "PF1"
        add_block!(system, "level", Constant(1.0))
    else
        add_block!(system, "level", SineWave(; amplitude=LEVEL_SIGNAL.amplitude, bias=0.0,
            frequency_Hz=LEVEL_SIGNAL.frequency_Hz, phase_rad=LEVEL_SIGNAL.phase_rad))
    end
    add_block!(system, "net", NetworkBlock(partially_filled_pipe_network()))
    connect!(system, ("pressure", 1), ("net", 1))
    connect!(system, ("level", 1), ("net", 2))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

# 선형 체적 탄성 계수의 액체 밀도 ρ(p) = ρ_atm exp((p − p_atm)/β) (공기 0).
reference_density(p) = IL_FLUID.density_kg_m3 * exp((p - ATMOSPHERE_PA) / IL_FLUID.bulk_modulus_Pa)

b_pressure(t) = ATMOSPHERE_PA + B_PRESSURE.bias + B_PRESSURE.amplitude * sin(2π * B_PRESSURE.frequency_Hz * t)

function level_signal(name, t)
    if name == "PF1"
        return 1.0
    end
    return LEVEL_SIGNAL.amplitude * sin(2π * LEVEL_SIGNAL.frequency_Hz * t + LEVEL_SIGNAL.phase_rad)
end

# A → B 유량 q의 마찰 손실 [Pa] (문서 식과 PC 탐침 식을 따로 적었다).
function friction_drop(q, mean_density, level)
    ν = IL_FLUID.kinematic_viscosity_m2_s
    D = PIPE.hydraulic_diameter_m
    S = PIPE.area_m2
    L_eff = (PIPE.length_m + PIPE.added_length_m) * max(level / PIPE.elevation_drop_m, 0.01)
    if q == 0
        return 0.0
    end
    Re = abs(q) * D / (mean_density * ν * S)
    x = clamp((Re - PIPE.laminar_reynolds) / (PIPE.turbulent_reynolds - PIPE.laminar_reynolds), 0.0, 1.0)
    s = 3x^2 - 2x^3
    f_lam = PIPE.shape_factor / Re
    f_haaland = (-1.8 * log10(6.9 / Re + (PIPE.roughness_m / (3.7 * D))^1.11))^-2
    f = (1 - s) * f_lam + s * f_haaland
    return f * L_eff / D * q * abs(q) / (2 * mean_density * S^2)
end

# p_A − p_B + ρ₀ g l = Δp_f(q)를 q에 대해 이분법으로 푼다 (Δp_f는 q에 단조 증가).
function solve_flow(t, level)
    p_a = ATMOSPHERE_PA
    p_b = b_pressure(t)
    mean_density = (reference_density(p_a) + reference_density(p_b)) / 2
    drive = p_a - p_b + reference_density(DENSITY_PRESSURE_PA) * PIPE.gravity_m_s2 * level
    lower = -1e4
    upper = 1e4
    for _ in 1:200
        middle = (lower + upper) / 2
        if friction_drop(middle, mean_density, level) > drive
            upper = middle
        else
            lower = middle
        end
    end
    return (lower + upper) / 2
end

# 드러난 관의 dl/dt. 꽉 찬 관 (l ≥ H)에 ṁ_B > 0이면 A로 넘쳐 수위가 멈춘다.
function level_rate(t, level)
    flow_b = -solve_flow(t, level)
    if level >= PIPE.elevation_drop_m
        if flow_b > 0
            return 0.0
        end
    end
    return flow_b * PIPE.elevation_drop_m / (reference_density(DENSITY_PRESSURE_PA) * PIPE.area_m2 * PIPE.length_m)
end

"""
    partially_filled_pipe_reference(name)

기록 시각마다 출력 (a → n0 유량, ṁ_B, 수위)이다. AL > 0이면 수위가 멈추고 ṁ_A = −ṁ_B,
AL ≤ 0이면 ṁ_A = 0이고 수위를 RK4 (간격 2e-5 s, 드러남이 시작·끝나는 1.5 s, 3.5 s는 격자점)로 적분한다.
수위가 H에 닿으면 H로 자르고, l = H이고 ṁ_B > 0인 동안 넘친다 (ṁ_A = −ṁ_B, 수위 멈춤). PF2는 약 2.4 s에 넘친다.
"""
function partially_filled_pipe_reference(name)
    times_s = collect(range(0.0, PARTIALLY_FILLED_PIPE_END_S; length=PARTIALLY_FILLED_PIPE_STEPS + 1))
    outputs = zeros(3, length(times_s))
    level = PIPE.initial_level_m
    t = 0.0
    dt = 2e-5
    for (k, record_time) in enumerate(times_s)
        while t < record_time - 1e-12
            if level_signal(name, t + dt / 2) > 0
                t += dt
                continue
            end
            k1 = level_rate(t, level)
            k2 = level_rate(t + dt / 2, level + dt / 2 * k1)
            k3 = level_rate(t + dt / 2, level + dt / 2 * k2)
            k4 = level_rate(t + dt, level + dt * k3)
            level = min(level + dt / 6 * (k1 + 2k2 + 2k3 + k4), PIPE.elevation_drop_m)
            t += dt
        end
        t = record_time
        flow_b = -solve_flow(record_time, level)
        submerged = level_signal(name, record_time) > 0
        # A로 흐르는 경우: 잠김, 또는 꽉 찬 관에서 넘침.
        through_a = submerged
        if level >= PIPE.elevation_drop_m
            if flow_b > 0
                through_a = true
            end
        end
        outputs[1, k] = through_a ? flow_b : 0.0
        outputs[2, k] = flow_b
        outputs[3, k] = level
    end
    return (times_s=times_s, outputs=outputs)
end

"""
    partially_filled_pipe_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function partially_filled_pipe_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_partially_filled_pipe_$name.csv")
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
    partially_filled_pipe_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function partially_filled_pipe_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
