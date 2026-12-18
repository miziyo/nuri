# 작업 501 굽은 관 (Pipe Bend (TL), (G), (MA))의 시험 모델 B1, B2, B3과 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 Simscape 원본 식 (pipe_bend.ssc, port_convection.ssc)을 이 파일에서 다시 세운다.
# 대수 미지수 (유량, 가운데 압력, 절점 온도)는 이분법으로, 상태는 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# 물성 (표, 완전 기체)은 NuriNetwork의 조회 함수로 읽는다. 마찰 식은 `pipe_bend_half_loss`를 따로 다시 쓴다.
module PipeBendsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export PIPE_BENDS_MODELS, PIPE_BENDS_STEPS, PIPE_BENDS_END_S, PIPE_BENDS_REFERENCE_LIMITS, build_pipe_bends_system,
    pipe_bends_reference, pipe_bends_simscape, pipe_bends_relative_error

const PIPE_BENDS_MODELS = ("B1", "B2", "B3")
const PIPE_BENDS_STEPS = 100
const PIPE_BENDS_END_S = 1.0
# 입구 압력 u(t) = A sin(2πνt) + b. 출구보다 늘 높다 (역류 없음).
const PIPE_BENDS_INPUTS = (B1=(1e5, 3e5, 1.0), B2=(1.5e4, 1.35e5, 1.0), B3=(1.5e4, 1.35e5, 1.0))

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
const PIPE_BENDS_REFERENCE_LIMITS = (
    B1=((6e-7, 5e-8, 8e-10), (7e-7, 2e-8, 5e-10), (2e-6, 3e-8, 4e-10)),
    B2=((3e-5, 2e-7, 2e-9), (2e-5, 5e-7, 2e-8), (4e-5, 6e-7, 2e-8)),
    B3=((1e-4, 1e-6, 8e-9), (4e-5, 3e-7, 7e-9), (4e-5, 4e-7, 7e-9)))

# B1 (열액체, 물): 굽은 관 두 개 모두 압축성 없음 (상태 p_c, T_I).
const B1_INLET_K = 330.0
const B1_OUTLET = (pressure_Pa=1.5e5, temperature_K=300.0)
const B1_BEND1 = (diameter_m=0.01, bend_radius_m=0.5, angle_deg=180, elevation_gain_m=0.3, roughness_m=15e-6,
    dynamic_compressibility=false, initial_pressure_Pa=266658.2142218343, initial_temperature_K=300.0,
    nominal_pressure_Pa=2.5e5, nominal_temperature_K=300.0)
const B1_BEND2 = (diameter_m=0.008, bend_radius_m=0.3, angle_deg=90, elevation_gain_m=-0.2, roughness_m=2e-5,
    dynamic_compressibility=false, initial_pressure_Pa=191658.21422183432, initial_temperature_K=310.0,
    nominal_pressure_Pa=2e5, nominal_temperature_K=310.0)
const B1_PORT_AREA = π * 0.01^2 / 4

# B2 (기체, 공기): 굽은 관 1은 압축성 있음 (상태 p_I, T_I), 굽은 관 2는 없음 (상태 p_c, T_I). 모든 포트 면적이 같다.
const B2_DIAMETER = 0.01
const B2_AREA = π * B2_DIAMETER^2 / 4
const B2_INLET_K = 330.0
const B2_OUTLET = (pressure_Pa=1.1e5, temperature_K=300.0)
const B2_BEND1 = (diameter_m=B2_DIAMETER, bend_radius_m=0.5, angle_deg=180, roughness_m=15e-6,
    dynamic_compressibility=true, initial_pressure_Pa=1.2e5, initial_temperature_K=300.0)
const B2_BEND2 = (diameter_m=B2_DIAMETER, bend_radius_m=0.2, angle_deg=90, roughness_m=15e-6,
    dynamic_compressibility=false, initial_temperature_K=310.0, nominal_pressure_Pa=1.15e5, nominal_temperature_K=310.0)

# B3 (습공기): 굽은 관 두 개 (늘 압축성, 상태 p, T, x_w). 비습도 0.01은 포화보다 낮아 응결이 없다.
const B3_INLET = (temperature_K=330.0, humidity=0.01)
const B3_OUTLET = (pressure_Pa=1.1e5, temperature_K=300.0, humidity=0.01)
const B3_BEND1 = (diameter_m=B2_DIAMETER, bend_radius_m=0.5, angle_deg=180, roughness_m=15e-6, initial_pressure_Pa=1.2e5,
    initial_temperature_K=300.0, humidity_spec=:specific_humidity, initial_humidity=0.005)
const B3_BEND2 = (diameter_m=B2_DIAMETER, bend_radius_m=0.2, angle_deg=90, roughness_m=15e-6, initial_pressure_Pa=1.15e5,
    initial_temperature_K=310.0, humidity_spec=:specific_humidity, initial_humidity=0.008)

"""
    build_pipe_bends_network(name)

B1: 사인 압력 입구 (330 K, 2~4 bar) → 유량 센서 → 굽은 관 1 (d 10 mm, r 0.5 m, 180°, Δz 0.3 m) → n2
→ 굽은 관 2 (d 8 mm, r 0.3 m, 90°, Δz −0.2 m) → 유량 센서 → 출구 (1.5 bar, 300 K). 둘 다 압축성 없음.
출력: 입구 ṁ, Φ, 출구 ṁ, n2의 p, T.
B2: 사인 압력 입구 (330 K, 1.2~1.5 bar) → 유량 센서 → 굽은 관 1 (압축성, r 0.5 m, 180°) → n2
→ 굽은 관 2 (압축성 없음, r 0.2 m, 90°) → 유량 센서 → 출구 (1.1 bar, 300 K). 지름은 모두 10 mm. 출력은 B1과 같다.
B3: B2와 같은 배치의 습공기 (비습도 0.01, 입구 330 K, 출구 300 K). 굽은 관은 `PipeBendMA` (늘 압축성)다.
"""
function build_pipe_bends_network(name)
    network = PhysicalNetwork()
    if name == "B1"
        add_component!(network, "inlet", ReservoirTL(; pressure_input=true, reservoir_temperature_K=B1_INLET_K,
            area_m2=B1_PORT_AREA), "n0")
        add_component!(network, "sensor_in", FlowRateSensorTL(), "n0", "n1")
        add_component!(network, "bend1", PipeBendTL(; B1_BEND1...), "n1", "n2")
        add_component!(network, "bend2", PipeBendTL(; B1_BEND2...), "n2", "n3")
        add_component!(network, "sensor_out", FlowRateSensorTL(; energy_flow=false), "n3", "n4")
        add_component!(network, "outlet", ReservoirTL(; pressure_spec=:specified,
            reservoir_pressure_Pa=B1_OUTLET.pressure_Pa, reservoir_temperature_K=B1_OUTLET.temperature_K,
            area_m2=B1_PORT_AREA), "n4")
        add_component!(network, "sensor_n2", PressureTemperatureSensorTL(; temperature=true), "n2")
    elseif name == "B2"
        add_component!(network, "inlet", ReservoirG(; pressure_input=true, reservoir_temperature_K=B2_INLET_K,
            area_m2=B2_AREA), "n0")
        add_component!(network, "sensor_in", FlowRateSensorG(), "n0", "n1")
        add_component!(network, "bend1", PipeBendG(; B2_BEND1...), "n1", "n2")
        add_component!(network, "bend2", PipeBendG(; B2_BEND2...), "n2", "n3")
        add_component!(network, "sensor_out", FlowRateSensorG(; energy_flow=false), "n3", "n4")
        add_component!(network, "outlet", ReservoirG(; pressure_spec=:specified,
            reservoir_pressure_Pa=B2_OUTLET.pressure_Pa, reservoir_temperature_K=B2_OUTLET.temperature_K,
            area_m2=B2_AREA), "n4")
        add_component!(network, "sensor_n2", PressureTemperatureSensorG(; temperature=true), "n2")
    elseif name == "B3"
        add_component!(network, "inlet", ReservoirMA(; pressure_input=true, temperature_spec=:specified,
            reservoir_temperature_K=B3_INLET.temperature_K, humidity_spec=:specific_humidity,
            humidity_value=B3_INLET.humidity, area_m2=B2_AREA), "n0")
        add_component!(network, "sensor_in", FlowRateSensorMA(; energy_flow=true), "n0", "n1")
        add_component!(network, "bend1", PipeBendMA(; B3_BEND1...), "n1", "n2")
        add_component!(network, "bend2", PipeBendMA(; B3_BEND2...), "n2", "n3")
        add_component!(network, "sensor_out", FlowRateSensorMA(), "n3", "n4")
        add_component!(network, "outlet", ReservoirMA(; pressure_spec=:specified,
            reservoir_pressure_Pa=B3_OUTLET.pressure_Pa, temperature_spec=:specified,
            reservoir_temperature_K=B3_OUTLET.temperature_K, humidity_spec=:specific_humidity,
            humidity_value=B3_OUTLET.humidity, area_m2=B2_AREA), "n4")
        add_component!(network, "sensor_n2", PressureTemperatureSensorMA(; temperature=true), "n2")
    else
        throw(ArgumentError("unknown pipe bend model $name"))
    end
    return network
end

function build_pipe_bends_system(name)
    amplitude, bias, frequency_Hz = getproperty(PIPE_BENDS_INPUTS, Symbol(name))
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_pipe_bends_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해: 공통 도구
# ---------------------------------------------------------------------------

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

# Crane 표 (pipe_bend.ssc의 표와 같다).
const CRANE_D = (5, 10, 15, 20, 25, 32, 40, 50, 72.5, 100, 125, 150, 225, 350, 609.5) .* 1e-3
const CRANE_F = (0.035, 0.029, 0.027, 0.025, 0.023, 0.022, 0.021, 0.019, 0.018, 0.017, 0.016, 0.015, 0.014, 0.013, 0.012)
const CRANE_RD = (1, 1.5, 2, 3, 4, 6, 8, 10, 12, 14, 16, 20, 24)
const CRANE_KB = (20, 14, 12, 12, 14, 17, 24, 30, 34, 38, 42, 50, 58)

function linear_nearest(grid, values, x)
    x <= grid[1] && return float(values[1])
    x >= grid[end] && return float(values[end])
    k = findlast(g -> g <= x, grid)
    return values[k] + (values[k + 1] - values[k]) * (x - grid[k]) / (grid[k + 1] - grid[k])
end

# 굽은 관의 기하: 면적, 길이, K, 거칠기 항.
function bend_geometry(p)
    angle = p.angle_deg
    loss = (0.0148 * angle - 3.9716e-5 * angle^2) * linear_nearest(CRANE_RD, CRANE_KB, p.bend_radius_m / p.diameter_m) *
        linear_nearest(CRANE_D, CRANE_F, p.diameter_m)
    return (d=p.diameter_m, area=π * p.diameter_m^2 / 4, length=p.bend_radius_m * angle * π / 180, loss=loss,
        roughness=(p.roughness_m / p.diameter_m / 3.7)^1.11)
end

# 절반 마찰 손실 (Haaland, 층류 λ = 64, Re 2000~4000에서 3u² − 2u³ 이음). μ는 점성 계수 [Pa s].
function half_loss(g, flow, rho, mu)
    laminar = flow * mu * 64 * (g.length / 2) / (2 * rho * g.d^2 * g.area)
    reynolds = abs(flow) * g.d / (g.area * mu)
    reynolds <= 2000 && return laminar
    friction = 1 / (-1.8 * log10(6.9 / reynolds + g.roughness))^2
    turbulent = (friction * (g.length / 2) / g.d + g.loss / 2) * flow * abs(flow) / (2 * rho * g.area^2)
    reynolds >= 4000 && return turbulent
    u = (reynolds - 2000) / 2000
    w = 3u^2 - 2u^3
    return (1 - w) * laminar + w * turbulent
end

# ---------------------------------------------------------------------------
# B1: 열액체
# ---------------------------------------------------------------------------

const FLUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
tl_rho(T, p) = NuriNetwork.tl_density(FLUID, T, p).value
tl_u(T, p) = NuriNetwork.tl_internal_energy(FLUID, T, p).value
tl_mu(T, p) = NuriNetwork.tl_dynamic_viscosity(FLUID, T, p).value
const B1_G1 = bend_geometry(B1_BEND1)
const B1_G2 = bend_geometry(B1_BEND2)
const GRAVITY = 9.81
# 포트 대류의 열전도 컨덕턴스 G = k_cv S/L, L = min(길이 척도, 5 √(4S/π)). 저장조는 L = √(4S/π).
tl_conductance(area, length_scale) = FLUID.conduction_ratio_kg_ms * area / min(length_scale, 5 * sqrt(4 * area / π))
const B1_G_RESERVOIR = FLUID.conduction_ratio_kg_ms * B1_PORT_AREA / sqrt(4 * B1_PORT_AREA / π)

# port_convection.ssc (열액체): 부품으로 들어가는 ṁ, 절점 온도 T_n, 부품 안 u_I에서 Φ.
function tl_port_energy(flow, node_T, p, inner_u, conductance)
    magnitude = sqrt(flow^2 + 4 * conductance^2)
    positive = (1 + flow / magnitude) / 2
    negative = (1 - flow / magnitude) / 2
    u_in = tl_u(node_T, p)
    upwind_u = positive * u_in + negative * inner_u
    upwind_T = bisect(T -> tl_u(T, p) - upwind_u, 250.0, 400.0)
    return magnitude * (positive * u_in - negative * inner_u) + flow * p / tl_rho(upwind_T, p)
end

# 절점 온도: 위쪽 부품 (유량 −ṁ이 들어감)과 아래쪽 부품 (ṁ이 들어감)의 에너지 유량 합이 0이다.
function tl_node_temperature(flow, p, upstream_u, upstream_G, downstream_u, downstream_G)
    balance(T) = tl_port_energy(-flow, T, p, upstream_u, upstream_G) + tl_port_energy(flow, T, p, downstream_u, downstream_G)
    return bisect(balance, 250.0, 400.0)
end

# 압축성 없는 굽은 관의 운동량 잔차 p_A − p_B − 2Δp − ρ g Δz, 물성은 (T_I, (p_A + p_B)/2).
function b1_momentum(g, bend, T, pa, pb, flow)
    pm = (pa + pb) / 2
    rho = tl_rho(T, pm)
    return pa - pb - 2 * half_loss(g, flow, rho, tl_mu(T, pm)) - rho * GRAVITY * bend.elevation_gain_m
end

# 유량 ṁ과 가운데 압력 p_mid: 굽은 관 2에서 ṁ마다 p_mid를 풀고 굽은 관 1의 잔차로 ṁ을 푼다.
function b1_flow(inlet_Pa, T1, T2)
    p_out = B1_OUTLET.pressure_Pa
    middle(flow) = bisect(pm -> b1_momentum(B1_G2, B1_BEND2, T2, pm, p_out, flow), p_out - 1e5, inlet_Pa + 1e5)
    flow = bisect(m -> b1_momentum(B1_G1, B1_BEND1, T1, inlet_Pa, middle(m), m), 0.0, 1.0)
    return flow, middle(flow)
end

# 압축성 없는 상태의 변화율: ṗ_c = β α Ṫ, (ṗ_c ∂U/∂p + Ṫ ∂U/∂T) ρ_nom/ρ_c = E.
function b1_rates(bend, g, pc, T, energy)
    rho = tl_rho(T, pc)
    u = tl_u(T, pc)
    beta = NuriNetwork.tl_bulk_modulus(FLUID, T, pc).value
    alpha = NuriNetwork.tl_expansion(FLUID, T, pc).value
    cp = NuriNetwork.tl_specific_heat(FLUID, T, pc).value
    h = u + pc / rho
    volume = g.area * g.length
    dUdp = (rho * h / beta - T * alpha) * volume
    dUdT = (cp - h * alpha) * rho * volume
    rho_nominal = tl_rho(bend.nominal_temperature_K, bend.nominal_pressure_Pa)
    temperature_rate = energy * rho / rho_nominal / (beta * alpha * dUdp + dUdT)
    return beta * alpha * temperature_rate, temperature_rate
end

# 상태 x = [p_c1, T1, p_c2, T2]에서 유량, 압력, 에너지 유량을 푼다.
function b1_solve(x, t)
    amplitude, bias, frequency = PIPE_BENDS_INPUTS.B1
    inlet_Pa = amplitude * sin(2π * frequency * t) + bias
    pc1, T1, pc2, T2 = x
    flow, p_mid = b1_flow(inlet_Pa, T1, T2)
    p_out = B1_OUTLET.pressure_Pa
    u1 = tl_u(T1, (inlet_Pa + p_mid) / 2)
    u2 = tl_u(T2, (p_mid + p_out) / 2)
    G1 = tl_conductance(B1_G1.area, B1_G1.length / 2)
    G2 = tl_conductance(B1_G2.area, B1_G2.length / 2)
    T_in = tl_node_temperature(flow, inlet_Pa, tl_u(B1_INLET_K, inlet_Pa), B1_G_RESERVOIR, u1, G1)
    T_mid = tl_node_temperature(flow, p_mid, u1, G1, u2, G2)
    T_out = tl_node_temperature(flow, p_out, u2, G2, tl_u(B1_OUTLET.temperature_K, p_out), B1_G_RESERVOIR)
    phi_a1 = tl_port_energy(flow, T_in, inlet_Pa, u1, G1)
    phi_b1 = tl_port_energy(-flow, T_mid, p_mid, u1, G1)
    phi_a2 = tl_port_energy(flow, T_mid, p_mid, u2, G2)
    phi_b2 = tl_port_energy(-flow, T_out, p_out, u2, G2)
    energy1 = phi_a1 + phi_b1 - flow * GRAVITY * B1_BEND1.elevation_gain_m
    energy2 = phi_a2 + phi_b2 - flow * GRAVITY * B1_BEND2.elevation_gain_m
    return (flow=flow, p_mid=p_mid, T_mid=T_mid, phi_in=phi_a1, energy1=energy1, energy2=energy2)
end

function b1_rhs!(dx, x, t)
    s = b1_solve(x, t)
    dx[1], dx[2] = b1_rates(B1_BEND1, B1_G1, x[1], x[2], s.energy1)
    dx[3], dx[4] = b1_rates(B1_BEND2, B1_G2, x[3], x[4], s.energy2)
    return nothing
end

function b1_outputs(x, t)
    s = b1_solve(x, t)
    return [s.flow, s.phi_in, s.flow, s.p_mid, s.T_mid]
end

# ---------------------------------------------------------------------------
# B2: 기체 (완전 기체)
# ---------------------------------------------------------------------------

const GAS = NuriNetwork.DEFAULT_GAS
const B2_G1 = bend_geometry(B2_BEND1)
const B2_G2 = bend_geometry(B2_BEND2)
g_rho(T, p) = NuriNetwork.gas_density(GAS, T, p)
g_h(T) = NuriNetwork.gas_enthalpy(GAS, T)
const G_MU = NuriNetwork.gas_dynamic_viscosity(GAS)

# port_convection.ssc (기체): Φ = (M + ṁ)/2 ht_in − (M − ṁ)/2 ht_I, M = √(ṁ² + ṁ_rev²), ṁ_rev = Mach ρ_in a_in S.
function g_port_energy(flow, node_T, p, inner_ht)
    rho_in = g_rho(node_T, p)
    ht_in = g_h(node_T) + (flow / (B2_AREA * rho_in))^2 / 2
    reversal = GAS.reversal_mach * rho_in * NuriNetwork.gas_sound_speed(GAS, node_T) * B2_AREA
    magnitude = sqrt(flow^2 + reversal^2)
    return (magnitude + flow) / 2 * ht_in - (magnitude - flow) / 2 * inner_ht
end

# 굽은 관 안 전엔탈피 ht_I = h_I + (ṁ/(S ρ_I))²/2. 저장조도 같은 꼴 (ρ, h는 저장조 상태).
inner_total_enthalpy(T, rho, flow) = g_h(T) + (flow / (B2_AREA * rho))^2 / 2

function g_node_temperature(upstream_ht, downstream_ht, flow, p)
    balance(T) = g_port_energy(-flow, T, p, upstream_ht) + g_port_energy(flow, T, p, downstream_ht)
    return bisect(balance, 200.0, 450.0)
end

# 상태 x = [p1, T1, p_c2, T2].
function b2_solve(x, t)
    amplitude, bias, frequency = PIPE_BENDS_INPUTS.B2
    inlet_Pa = amplitude * sin(2π * frequency * t) + bias
    p1, T1, pc2, T2 = x
    p_out = B2_OUTLET.pressure_Pa
    rho1 = g_rho(T1, p1)
    flow_a1 = bisect(m -> inlet_Pa - p1 - half_loss(B2_G1, m, rho1, G_MU), -1.0, 1.0)
    # 굽은 관 1의 B 쪽: p_mid = p1 + Δp(ṁ_B1), ṁ_B1 = −ṁ2. 굽은 관 2: p_mid − p_out = 2Δp(ṁ2), ρ2 = ρ(T2, (p_mid + p_out)/2).
    middle(flow) = p1 + half_loss(B2_G1, -flow, rho1, G_MU)
    function residual2(flow)
        pm = middle(flow)
        rho2 = g_rho(T2, (pm + p_out) / 2)
        return pm - p_out - 2 * half_loss(B2_G2, flow, rho2, G_MU)
    end
    flow2 = bisect(residual2, -1.0, 1.0)
    p_mid = middle(flow2)
    rho2 = g_rho(T2, (p_mid + p_out) / 2)
    rho_in = g_rho(B2_INLET_K, inlet_Pa)
    rho_out = g_rho(B2_OUTLET.temperature_K, p_out)
    # 절점 온도 (n0 = n1, n2, n3 = n4).
    T_in = g_node_temperature(inner_total_enthalpy(B2_INLET_K, rho_in, -flow_a1),
        inner_total_enthalpy(T1, rho1, flow_a1), flow_a1, inlet_Pa)
    T_mid = g_node_temperature(inner_total_enthalpy(T1, rho1, -flow2), inner_total_enthalpy(T2, rho2, flow2), flow2, p_mid)
    T_out = g_node_temperature(inner_total_enthalpy(T2, rho2, -flow2),
        inner_total_enthalpy(B2_OUTLET.temperature_K, rho_out, flow2), flow2, p_out)
    phi_a1 = g_port_energy(flow_a1, T_in, inlet_Pa, inner_total_enthalpy(T1, rho1, flow_a1))
    phi_b1 = g_port_energy(-flow2, T_mid, p_mid, inner_total_enthalpy(T1, rho1, -flow2))
    phi_a2 = g_port_energy(flow2, T_mid, p_mid, inner_total_enthalpy(T2, rho2, flow2))
    phi_b2 = g_port_energy(-flow2, T_out, p_out, inner_total_enthalpy(T2, rho2, -flow2))
    return (flow_a1=flow_a1, flow2=flow2, p_mid=p_mid, T_mid=T_mid, phi_in=phi_a1,
        mass1=flow_a1 - flow2, energy1=phi_a1 + phi_b1, energy2=phi_a2 + phi_b2)
end

# 완전 기체 체적: [Vρ/p, −Vρ/T; V(h/(Z R T) − 1), Vρ(c_p − h/T)] [ṗ; Ṫ] = [Σṁ; ΣΦ].
function gas_rates(g, p, T, mass, energy)
    model = GAS.model
    volume = g.area * g.length
    rho = g_rho(T, p)
    h = g_h(T)
    zr = model.compressibility_factor * model.gas_constant_J_kgK
    a11, a12 = volume * rho / p, -volume * rho / T
    a21, a22 = volume * (h / (zr * T) - 1), volume * rho * (model.specific_heat_J_kgK - h / T)
    det = a11 * a22 - a12 * a21
    return (a22 * mass - a12 * energy) / det, (a11 * energy - a21 * mass) / det
end

function b2_rhs!(dx, x, t)
    s = b2_solve(x, t)
    dx[1], dx[2] = gas_rates(B2_G1, x[1], x[2], s.mass1, s.energy1)
    rho_nominal = g_rho(B2_BEND2.nominal_temperature_K, B2_BEND2.nominal_pressure_Pa)
    dx[3], dx[4] = gas_rates(B2_G2, x[3], x[4], 0.0, s.energy2 * g_rho(x[4], x[3]) / rho_nominal)
    return nothing
end

function b2_outputs(x, t)
    s = b2_solve(x, t)
    return [s.flow_a1, s.phi_in, s.flow2, s.p_mid, s.T_mid]
end

# ---------------------------------------------------------------------------
# B3: 습공기 (건공기 + 수증기, 응결 없음)
# ---------------------------------------------------------------------------

const AIR = NuriNetwork.DEFAULT_MOIST_AIR
const B3_G1 = bend_geometry(B3_BEND1)
const B3_G2 = bend_geometry(B3_BEND2)
ma_R(x) = (1 - x) * AIR.dry_air_gas_constant_J_kgK + x * AIR.vapor_gas_constant_J_kgK
ma_h(T, x) = (1 - x) * NuriNetwork.dry_air_enthalpy(AIR, T) + x * NuriNetwork.water_vapor_enthalpy(AIR, T)
ma_cp(T, x) = NuriNetwork.moist_air_specific_heat(AIR, T, x)
ma_mu(T, x) = NuriNetwork.moist_air_transport_mixture(AIR, AIR.air_viscosity_Pa_s, AIR.vapor_viscosity_Pa_s, T, x)
# 전엔탈피 ht = h + (R T/p)²(ṁ/S)²/2.
ma_ht(p, T, x, flow) = ma_h(T, x) + (ma_R(x) * T / p)^2 * (flow / B2_AREA)^2 / 2
# 포트 대류의 열전도·확산 컨덕턴스: G_th = k_atm/c_p,atm S/L, G_w = D_w ρ_atm S/L.
# 저장조는 L = √(4S/π), 굽은 관은 L = min(L_bend/2, 3√(4S/π)).
ma_conductances(length_scale) = (AIR.atmospheric_air_conductivity_W_mK / AIR.atmospheric_air_specific_heat_J_kgK,
    AIR.vapor_diffusivity_m2_s * AIR.atmospheric_air_density_kg_m3) .* (B2_AREA / length_scale)
const B3_RESERVOIR_G = ma_conductances(sqrt(4 * B2_AREA / π))
const B3_BEND1_G = ma_conductances(min(B3_G1.length / 2, 3 * sqrt(4 * B2_AREA / π)))
const B3_BEND2_G = ma_conductances(min(B3_G2.length / 2, 3 * sqrt(4 * B2_AREA / π)))

# 부품 하나의 포트 쪽 (부품으로 들어가는 ṁ, 부품 안 ht_I(ṁ), x_I, 컨덕턴스).
struct MASide
    flow::Float64
    inner_ht::Float64
    inner_x::Float64
    conductances::Tuple{Float64, Float64}
end

ma_vapor(side, x_n) = (sqrt(side.flow^2 + 4 * side.conductances[2]^2) + side.flow) / 2 * x_n -
    (sqrt(side.flow^2 + 4 * side.conductances[2]^2) - side.flow) / 2 * side.inner_x
ma_energy(side, p, T_n, x_n) = (sqrt(side.flow^2 + 4 * side.conductances[1]^2) + side.flow) / 2 *
    ma_ht(p, T_n, x_n, side.flow) - (sqrt(side.flow^2 + 4 * side.conductances[1]^2) - side.flow) / 2 * side.inner_ht

# 절점 두 쪽의 수증기 합 (x_n에 선형)과 에너지 합이 0인 (T_n, x_n).
function ma_node_state(p, side1, side2)
    slope = ma_vapor(side1, 1.0) - ma_vapor(side1, 0.0) + ma_vapor(side2, 1.0) - ma_vapor(side2, 0.0)
    x_n = -(ma_vapor(side1, 0.0) + ma_vapor(side2, 0.0)) / slope
    T_n = bisect(T -> ma_energy(side1, p, T, x_n) + ma_energy(side2, p, T, x_n), 200.0, 450.0)
    return T_n, x_n
end

# 굽은 관 포트 유량: p_node − p_I = Δp(ṁ; ρ_I, ν_I) (ν_I는 half_loss 안에서 μ/ρ).
ma_bend_flow(g, p_node, p, T, x) = bisect(m -> p_node - p - half_loss(g, m, p / (ma_R(x) * T), ma_mu(T, x)), -1.0, 1.0)
ma_bend_side(g, G, p, T, x, flow) = MASide(flow, ma_ht(p, T, x, flow), x, G)

# 상태 x = [p1, T1, x1, p2, T2, x2].
function b3_solve(state, t)
    amplitude, bias, frequency = PIPE_BENDS_INPUTS.B3
    inlet_Pa = amplitude * sin(2π * frequency * t) + bias
    p1, T1, x1, p2, T2, x2 = state
    p_out = B3_OUTLET.pressure_Pa
    flow_a1 = ma_bend_flow(B3_G1, inlet_Pa, p1, T1, x1)
    # 가운데 절점: ṁ_B1(p_m) + ṁ_A2(p_m) = 0.
    p_mid = bisect(pm -> ma_bend_flow(B3_G1, pm, p1, T1, x1) + ma_bend_flow(B3_G2, pm, p2, T2, x2),
        min(p1, p2), max(p1, p2))
    flow_b1 = ma_bend_flow(B3_G1, p_mid, p1, T1, x1)
    flow_a2 = -flow_b1
    flow_b2 = ma_bend_flow(B3_G2, p_out, p2, T2, x2)
    # 저장조 쪽: 저장조로 들어가는 ṁ, 저장조 상태의 ht_I.
    reservoir_side(p, T, x, flow) = MASide(flow, ma_ht(p, T, x, flow), x, B3_RESERVOIR_G)
    a1 = ma_bend_side(B3_G1, B3_BEND1_G, p1, T1, x1, flow_a1)
    b1 = ma_bend_side(B3_G1, B3_BEND1_G, p1, T1, x1, flow_b1)
    a2 = ma_bend_side(B3_G2, B3_BEND2_G, p2, T2, x2, flow_a2)
    b2 = ma_bend_side(B3_G2, B3_BEND2_G, p2, T2, x2, flow_b2)
    T_in, x_in = ma_node_state(inlet_Pa, reservoir_side(inlet_Pa, B3_INLET.temperature_K, B3_INLET.humidity, -flow_a1), a1)
    T_mid, x_mid = ma_node_state(p_mid, b1, a2)
    T_out, x_out = ma_node_state(p_out,
        reservoir_side(p_out, B3_OUTLET.temperature_K, B3_OUTLET.humidity, -flow_b2), b2)
    energy = (ma_energy(a1, inlet_Pa, T_in, x_in), ma_energy(b1, p_mid, T_mid, x_mid),
        ma_energy(a2, p_mid, T_mid, x_mid), ma_energy(b2, p_out, T_out, x_out))
    vapor = (ma_vapor(a1, x_in), ma_vapor(b1, x_mid), ma_vapor(a2, x_mid), ma_vapor(b2, x_out))
    return (flows=(flow_a1, flow_b1, flow_a2, flow_b2), energy=energy, vapor=vapor, p_mid=p_mid, T_mid=T_mid)
end

# 습공기 체적 (Simscape Constant Volume Chamber (MA)의 식, 응결 없음):
# 질량 (ṗ − Ṫ p/T) V/(R T) = R_a/R ṁ − (R_a − R_w)/R ṁ_w, 에너지 Ṫ (c_p/R − 1) p V/T = Φ − u_a ṁ − (u_w − u_a) ṁ_w,
# 수증기 ẋ ρ V = ṁ_w − x ṁ.
function ma_volume_rates(g, p, T, x, mass, energy, vapor)
    R_a, R_w = AIR.dry_air_gas_constant_J_kgK, AIR.vapor_gas_constant_J_kgK
    R = ma_R(x)
    volume = g.area * g.length
    u_a = NuriNetwork.dry_air_enthalpy(AIR, T) - R_a * T
    u_w = NuriNetwork.water_vapor_enthalpy(AIR, T) - R_w * T
    temperature_rate = (energy - u_a * mass - (u_w - u_a) * vapor) * T / ((ma_cp(T, x) / R - 1) * p * volume)
    pressure_rate = (R_a / R * mass - (R_a - R_w) / R * vapor) * R * T / volume + temperature_rate * p / T
    humidity_rate = (vapor - x * mass) / (p / (R * T) * volume)
    return pressure_rate, temperature_rate, humidity_rate
end

function b3_rhs!(dx, x, t)
    s = b3_solve(x, t)
    dx[1:3] .= ma_volume_rates(B3_G1, x[1], x[2], x[3], s.flows[1] + s.flows[2], s.energy[1] + s.energy[2],
        s.vapor[1] + s.vapor[2])
    dx[4:6] .= ma_volume_rates(B3_G2, x[4], x[5], x[6], s.flows[3] + s.flows[4], s.energy[3] + s.energy[4],
        s.vapor[3] + s.vapor[4])
    return nothing
end

function b3_outputs(x, t)
    s = b3_solve(x, t)
    return [s.flows[1], s.energy[1], -s.flows[4], s.p_mid, s.T_mid]
end

"""
    pipe_bends_reference(name)

B1, B2, B3의 독립 기준해다. 상태 (B1, B2 4개, B3 6개)를 NuriODE DOPRI5 (rtol 1e-12)로 적분하고 시각마다 대수 미지수를 이분법으로 푼다.
"""
function pipe_bends_reference(name)
    times_s = collect(range(0.0, PIPE_BENDS_END_S; length=PIPE_BENDS_STEPS + 1))
    if name == "B1"
        x0 = [B1_BEND1.initial_pressure_Pa, B1_BEND1.initial_temperature_K, B1_BEND2.initial_pressure_Pa,
            B1_BEND2.initial_temperature_K]
        rhs!, outputs = b1_rhs!, b1_outputs
    elseif name == "B2"
        x0 = [B2_BEND1.initial_pressure_Pa, B2_BEND1.initial_temperature_K, B2_BEND2.nominal_pressure_Pa,
            B2_BEND2.initial_temperature_K]
        rhs!, outputs = b2_rhs!, b2_outputs
    elseif name == "B3"
        x0 = [B3_BEND1.initial_pressure_Pa, B3_BEND1.initial_temperature_K, B3_BEND1.initial_humidity,
            B3_BEND2.initial_pressure_Pa, B3_BEND2.initial_temperature_K, B3_BEND2.initial_humidity]
        rhs!, outputs = b3_rhs!, b3_outputs
    else
        throw(ArgumentError("unknown pipe bend model $name"))
    end
    problem = ODEProblem(rhs!, x0, (0.0, PIPE_BENDS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-9))
    columns = [outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    pipe_bends_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_pipe_bends_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function pipe_bends_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_pipe_bends_$name.csv")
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
    pipe_bends_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다. 온도 행 (5)은 273.15 K를 뺀 값으로 잰다.
"""
function pipe_bends_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        offset = row == 5 ? 273.15 : 0.0
        scale = maximum(x -> abs(x - offset), reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
