# 작업 304d: 트랜지스터 6종의 시험 모델 Q1~Q6과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 회로 풀이다. 마디 전압, 전압원 전류, 용량 전류를 미지수로 두고 KCL,
# 전압원 식, 용량 식 (v_a − v_b = 용량 상태)을 Newton (차분 야코비안)으로 푼다. 용량 상태는 접합 컨덕턴스와 작은 단자
# 저항 때문에 시간 상수가 ps까지 내려가 강성이라서 NDF (rtol 1e-12)로 적분한다.
# 소자 식은 MathWorks 문서 식을 다시 썼고 단자 저항과 용량은 넷리스트에 따로 넣었다.
# 모든 원천은 t = 0에서 0인 사인이라서 용량 처음 값 0과 맞는다 (시작 순간의 ns 과도가 없다). 입력 1 kHz, 전원 250 Hz
# (0 → 최대 → 0), 드레인 구동 750 Hz다. 모델은 2 ms, 기록 400 구간이다. 출력은 컬렉터 또는 드레인 전압 하나다.
# - Q1: NPN 데이터시트 기본값. 전원 10 V, R_L 2 kΩ, 베이스 1 V 사인 → 10 kΩ (차단·능동·포화).
# - Q2: PNP 식 매개변수 (IS 1e-14, BF 50, VAF 100), 온도 T_s 350 K (XTB 1.5). 이미터 전원 5 V, 컬렉터 1 kΩ → 접지,
#       베이스 = 이미터 − 1 V 사인 → 20 kΩ.
# - Q3: N-JFET 데이터시트 기본값. 전원 15 V, R_D 2 kΩ, 게이트 3 V 사인 → 1 kΩ (게이트 접합 켜짐, 핀치오프).
# - Q4: P-JFET 식 매개변수 (β 6.2e-4, V_t0 2.3, λ 0.003, IS 5e-10), C_GS 3 pF, C_GD 1.5 pF, T_s 320 K.
#       게이트 3 V 사인 → 1 kΩ, 드레인 5 V 사인 (750 Hz) → 500 Ω (V_DS 부호가 바뀐다).
# - Q5: N-MOSFET 데이터시트 기본값. 전원 20 V, 부하 10 Ω, 게이트 12 V 사인 → 10 Ω.
# - Q6: P-MOSFET 식 매개변수 (K 2, V_th −1.7, λ 0.02), C_oss 200 pF, T_s 350 K (BEX −1.5, dV_th/dT −3 mV/K).
#       게이트 10 V 사인 → 10 Ω, 드레인 5 V 사인 (750 Hz) → 5 Ω (V_DS 부호가 바뀐다, 용량 고리).
module ElectricalTransistorsFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: NDF, ODEProblem, solve_ode
using NuriSystem

export TRANSISTOR_CASE_NAMES, TRANSISTOR_CASES, transistor_case_system, transistor_reference_outputs,
    transistor_relative_error

const TRANSISTOR_CASE_NAMES = ("Q1", "Q2", "Q3", "Q4", "Q5", "Q6")
const TRANSISTOR_CASES = Dict(name => (stop_s=2e-3, steps=400) for name in TRANSISTOR_CASE_NAMES)
const INPUT_HZ = 1000.0
const SUPPLY_HZ = 250.0
const DRAIN_HZ = 750.0

const CHARGE_C = 1.602176e-19
const BOLTZMANN_J_K = 1.3806503e-23
const MEASUREMENT_K = 298.15
thermal_voltage(temperature_K) = BOLTZMANN_J_K * temperature_K / CHARGE_C

# ---------------------------------------------------------------------------------------------------------------
# Nuri 회로망

# 사인 원천 amplitude sin(2π f t + φ). 모든 원천이 t = 0에서 0이라서 용량 처음 값 0과 맞는다.
function add_sine!(network, name, amplitude_V, frequency_Hz, positive, negative; shift_deg=0)
    source = ACVoltageSource(; amplitude_V, frequency_Hz, shift_deg)
    add_component!(network, name, source, positive, negative)
    return nothing
end

function transistor_case_system(name)
    network = PhysicalNetwork()
    if name == "Q1"
        add_sine!(network, "supply", 10.0, SUPPLY_HZ, "vcc", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=2000), "vcc", "c")
        add_sine!(network, "input", 1.0, INPUT_HZ, "in", "ground")
        add_component!(network, "base", Resistor(; resistance_Ohm=10e3), "in", "b")
        add_component!(network, "q", NPNBipolarTransistor(), "b", "c", "ground")
        add_component!(network, "sensor", VoltageSensor(), "c", "ground")
    elseif name == "Q2"
        add_sine!(network, "supply", 5.0, SUPPLY_HZ, "ve", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=1000), "c", "ground")
        add_sine!(network, "input", 1.0, INPUT_HZ, "in", "ve"; shift_deg=180)
        add_component!(network, "base", Resistor(; resistance_Ohm=20e3), "in", "b")
        q = PNPBipolarTransistor(; parameterization=:equation, IS=1e-14, BF=50, VAF=100, temperature=:equation,
            XTB=1.5, simulation_temperature_K=350)
        add_component!(network, "q", q, "b", "c", "ve")
        add_component!(network, "sensor", VoltageSensor(), "c", "ground")
    elseif name == "Q3"
        add_sine!(network, "supply", 15.0, SUPPLY_HZ, "vdd", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=2000), "vdd", "d")
        add_sine!(network, "input", 3.0, INPUT_HZ, "in", "ground")
        add_component!(network, "gate", Resistor(; resistance_Ohm=1000), "in", "g")
        add_component!(network, "q", NChannelJFET(), "g", "d", "ground")
        add_component!(network, "sensor", VoltageSensor(), "d", "ground")
    elseif name == "Q4"
        add_sine!(network, "input", 3.0, INPUT_HZ, "in", "ground")
        add_component!(network, "gate", Resistor(; resistance_Ohm=1000), "in", "g")
        add_sine!(network, "drive", 5.0, DRAIN_HZ, "vd", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=500), "vd", "d")
        q = PChannelJFET(; parameterization=:equation, capacitance=:equation, temperature=:equation,
            simulation_temperature_K=320)
        add_component!(network, "q", q, "g", "d", "ground")
        add_component!(network, "sensor", VoltageSensor(), "d", "ground")
    elseif name == "Q5"
        add_sine!(network, "supply", 20.0, SUPPLY_HZ, "vdd", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=10), "vdd", "d")
        add_sine!(network, "input", 12.0, INPUT_HZ, "in", "ground")
        add_component!(network, "gate", Resistor(; resistance_Ohm=10), "in", "g")
        add_component!(network, "q", NChannelMOSFET(), "g", "d", "ground")
        add_component!(network, "sensor", VoltageSensor(), "d", "ground")
    elseif name == "Q6"
        add_sine!(network, "input", 10.0, INPUT_HZ, "in", "ground")
        add_component!(network, "gate", Resistor(; resistance_Ohm=10), "in", "g")
        add_sine!(network, "drive", 5.0, DRAIN_HZ, "vd", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=5), "vd", "d")
        q = PChannelMOSFET(; parameterization=:equation, K=2, lambda_1_V=0.02, Coss=200e-12, temperature=:equation,
            BEX=-1.5, dVth_dT=-3e-3, simulation_temperature_K=350)
        add_component!(network, "q", q, "g", "d", "ground")
        add_component!(network, "sensor", VoltageSensor(), "d", "ground")
    else
        throw(ArgumentError("unknown case $name"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준 소자식 (단자로 들어가는 물리 전류)

function limited_exp(x)
    if x > 40
        return (x - 39) * exp(40.0)
    elseif x < -39
        return (x + 40) * exp(-39.0)
    end
    return exp(x)
end

# Ebers-Moll: (b, c, e) 전압 → (i_b, i_c, i_e).
function bjt_currents(device, vb, vc, ve)
    p = device.p
    vbe = p * (vb - ve)
    vbc = p * (vb - vc)
    ef = limited_exp(vbe / device.Vt)
    er = limited_exp(vbc / device.Vt)
    ic = device.IS * ((ef - er) * (1 - vbc / device.VA) - (er - 1) / device.BR)
    ib = device.IS * ((ef - 1) / device.BF + (er - 1) / device.BR)
    return p * ib, p * ic, -p * (ib + ic)
end

# Shichman-Hodges JFET 채널 (극성 전압).
function jfet_channel(device, vgs, vds)
    if vds >= 0
        x = vgs - device.Vt0
        if x <= 0
            return 0.0
        elseif vds < x
            return device.beta * vds * (2x - vds) * (1 + device.lambda * vds)
        end
        return device.beta * x^2 * (1 + device.lambda * vds)
    end
    y = vgs - vds - device.Vt0
    if y <= 0
        return 0.0
    elseif -vds < y
        return device.beta * vds * (2y + vds) * (1 - device.lambda * vds)
    end
    return -device.beta * y^2 * (1 - device.lambda * vds)
end

# JFET: (g, d, s) 전압 → (i_g, i_d, i_s).
function jfet_currents(device, vg, vd, vs)
    p = device.p
    vgs = p * (vg - vs)
    vgd = p * (vg - vd)
    channel = jfet_channel(device, vgs, vgs - vgd)
    igd = device.IS * (limited_exp(vgd / device.Vt) - 1)
    igs = device.IS * (limited_exp(vgs / device.Vt) - 1)
    # Simscape: 게이트–드레인 접합 전류가 드레인에 두 번 들어가고 소스에서 그만큼 빠진다 (docs/problems/171 3번).
    id = p * (channel - 2 * igd)
    ig = p * (igd + igs)
    return ig, id, -ig - id
end

function mosfet_forward(device, vgs, vds)
    x = vgs - device.Vth
    if x <= 0
        return 0.0
    elseif vds < x
        return device.K * (x * vds - vds^2 / 2) * (1 + device.lambda * vds)
    end
    return device.K / 2 * x^2 * (1 + device.lambda * vds)
end

function mosfet_currents(device, vg, vd, vs)
    p = device.p
    vgs = p * (vg - vs)
    vds = p * (vd - vs)
    if vds >= 0
        channel = mosfet_forward(device, vgs, vds)
    else
        channel = -mosfet_forward(device, vgs - vds, -vds)
    end
    return 0.0, p * channel, -p * channel
end

# ---------------------------------------------------------------------------------------------------------------
# 기준 넷리스트
# 원소: (:R, a, b, R), (:V, a, b, f(t)), (:C, a, b, C), (:D, 소자식, (마디 3개), 소자 매개변수),
# (:T, g, d, s, C_GS, C_GD, C_DS) 용량 삼각형. 마디 "0"은 접지다.

sine(amplitude_V, frequency_Hz; shift_rad=0.0) = t -> amplitude_V * sin(2pi * frequency_Hz * t + shift_rad)

function bjt_netlist(device, base, collector, emitter; RB=1.0, RC=0.01, RE=1e-4, CBE=5e-12, CBC=5e-12)
    return [(:R, base, "bi", RB), (:R, collector, "ci", RC), (:R, emitter, "ei", RE),
        (:D, bjt_currents, ("bi", "ci", "ei"), device), (:C, "bi", "ei", CBE), (:C, "bi", "ci", CBC)]
end

function fet_netlist(currents, device, gate, drain, source; RD=0.01, RS=1e-4, CGS=0.0, CGD=0.0, CDS=0.0)
    elements = Any[(:R, drain, "di", RD), (:R, source, "si", RS), (:D, currents, (gate, "di", "si"), device)]
    if CGS > 0 && CGD > 0 && CDS > 0
        # 용량 고리: 상태 x₁ = v_G − v_S, x₂ = v_G − v_D와 두 가지 전류를 쓴다.
        push!(elements, (:T, gate, "di", "si", CGS, CGD, CDS))
        return elements
    end
    if CGS > 0
        push!(elements, (:C, gate, "si", CGS))
    end
    if CGD > 0
        push!(elements, (:C, gate, "di", CGD))
    end
    if CDS > 0
        push!(elements, (:C, "di", "si", CDS))
    end
    return elements
end

function reference_netlist(name)
    Vt = thermal_voltage(MEASUREMENT_K)
    if name == "Q1"
        # 데이터시트 (Simscape 방식, docs/problems/171 1번): I_S/β_F = I_b/(e^{(V_be − I_b RB)/U} − 1),
        # V_be,h = U ln((I_c/h_fe)/(I_S/β_F) + 1), V_A = I_c/h_oe − V_ce + V_be,h, β_F = h_fe/(1 + (V_ce − V_be,h − U)/V_A).
        ratio = 0.5e-3 / (exp((0.55 - 0.5e-3 * 1.0) / Vt) - 1)
        vbe_h = Vt * log(1e-3 / 100 / ratio + 1)
        VA = 1e-3 / 50e-6 - 5 + vbe_h
        BF = 100 / (1 + (5 - vbe_h - Vt) / VA)
        device = (p=1.0, IS=BF * ratio, BF=BF, BR=1.0, VA=VA, Vt=Vt)
        elements = Any[(:V, "vcc", "0", sine(10.0, SUPPLY_HZ)), (:R, "vcc", "c", 2000.0), (:V, "in", "0", sine(1.0, INPUT_HZ)),
            (:R, "in", "b", 10e3)]
        append!(elements, bjt_netlist(device, "b", "c", "0"))
        return elements, "c"
    elseif name == "Q2"
        ratio = 350 / MEASUREMENT_K
        IS = 1e-14 * ratio^3 * exp(-(1.11 * CHARGE_C / (BOLTZMANN_J_K * 350)) * (1 - ratio))
        # 온도 모델을 켜면 열전압도 모의 온도로 계산한다 (docs/problems/171 2번).
        device = (p=-1.0, IS=IS, BF=50 * ratio^1.5, BR=ratio^1.5, VA=100.0, Vt=thermal_voltage(350.0))
        elements = Any[(:V, "ve", "0", sine(5.0, SUPPLY_HZ)), (:R, "c", "0", 1000.0), (:V, "in", "ve", sine(1.0, INPUT_HZ; shift_rad=pi)),
            (:R, "in", "b", 20e3)]
        append!(elements, bjt_netlist(device, "b", "c", "ve"))
        return elements, "c"
    elseif name == "Q3"
        # 데이터시트: x = 2 I_dss/g_fs, λ = (g_os/I_dss)/(1 − 15 g_os/I_dss), β = I_dss/(x² (1 + 15 λ)), I_S = 0.5 nA.
        x = 2 * 3e-3 / 3000e-6
        ratio = 10e-6 / 3e-3
        lambda = ratio / (1 - 15 * ratio)
        device = (p=1.0, beta=3e-3 / (x^2 * (1 + 15 * lambda)), Vt0=-x, lambda=lambda, IS=0.5e-9, Vt=Vt)
        elements = Any[(:V, "vdd", "0", sine(15.0, SUPPLY_HZ)), (:R, "vdd", "d", 2000.0), (:V, "in", "0", sine(3.0, INPUT_HZ)),
            (:R, "in", "g", 1000.0)]
        append!(elements, fet_netlist(jfet_currents, device, "g", "d", "0"; CGS=3e-12, CGD=1.5e-12))
        return elements, "d"
    elseif name == "Q4"
        T = 320.0
        ratio = T / MEASUREMENT_K
        IS = 5e-10 * ratio^3 * exp(-(1.11 * CHARGE_C / (BOLTZMANN_J_K * T)) * (1 - ratio))
        # 극성 문턱: p (V_t0 + α ΔT) = −(2.3 − 2e-3 ΔT).
        Vt0 = -(2.3 - 2e-3 * (T - MEASUREMENT_K))
        device = (p=-1.0, beta=6.2e-4 * ratio^-1.5, Vt0=Vt0, lambda=0.003, IS=IS, Vt=thermal_voltage(T))
        elements = Any[(:V, "in", "0", sine(3.0, INPUT_HZ)), (:R, "in", "g", 1000.0), (:V, "vd", "0", sine(5.0, DRAIN_HZ)),
            (:R, "vd", "d", 500.0)]
        append!(elements, fet_netlist(jfet_currents, device, "g", "d", "0"; CGS=3e-12, CGD=1.5e-12))
        return elements, "d"
    elseif name == "Q5"
        # 데이터시트: R_DS(on)은 RS + RD를 포함한다 (docs/problems/171 4번). 채널 V_DS = I_D (R_DS(on) − RS − RD),
        # 채널 V_GS = V_GS − I_D RS, K = I_D/((V_GS − I_D RS − V_th) V_DS − V_DS²/2).
        vds = 6 * (0.025 - 1e-4 - 0.01)
        device = (p=1.0, K=6 / ((10 - 6 * 1e-4 - 1.7) * vds - vds^2 / 2), Vth=1.7, lambda=0.0)
        elements = Any[(:V, "vdd", "0", sine(20.0, SUPPLY_HZ)), (:R, "vdd", "d", 10.0), (:V, "in", "0", sine(12.0, INPUT_HZ)),
            (:R, "in", "g", 10.0)]
        append!(elements, fet_netlist(mosfet_currents, device, "g", "d", "0"; CGS=270e-12, CGD=80e-12))
        return elements, "d"
    elseif name == "Q6"
        T = 350.0
        device = (p=-1.0, K=2 * (T / MEASUREMENT_K)^-1.5, Vth=-(-1.7 - 3e-3 * (T - MEASUREMENT_K)), lambda=0.02)
        elements = Any[(:V, "in", "0", sine(10.0, INPUT_HZ)), (:R, "in", "g", 10.0), (:V, "vd", "0", sine(5.0, DRAIN_HZ)),
            (:R, "vd", "d", 5.0)]
        append!(elements, fet_netlist(mosfet_currents, device, "g", "d", "0"; CGS=270e-12, CGD=80e-12,
            CDS=120e-12))
        return elements, "d"
    end
    throw(ArgumentError("unknown case $name"))
end

# ---------------------------------------------------------------------------------------------------------------
# 회로 풀이

# 저장 원소 (용량 :C는 상태 1개, 삼각형 :T는 상태 2개)마다 상태 하나에 미지수 하나를 둔다.
# :C의 미지수는 전류 (dx = i/C), :T의 미지수는 G-S, G-D 가지 전류 (dx₁ = i_GS/C_GS, dx₂ = i_GD/C_GD)다.
struct ReferenceCircuit
    elements::Vector{Any}
    nodes::Dict{String, Int}
    source_count::Int
    state_count::Int
end

function ReferenceCircuit(elements)
    nodes = Dict{String, Int}()
    function register(node)
        if node != "0" && !haskey(nodes, node)
            nodes[node] = length(nodes) + 1
        end
    end
    source_count = 0
    state_count = 0
    for element in elements
        kind = element[1]
        if kind == :D
            foreach(register, element[3])
        elseif kind == :T
            foreach(register, element[2:4])
            state_count += 2
        else
            register(element[2])
            register(element[3])
        end
        if kind == :V
            source_count += 1
        elseif kind == :C
            state_count += 1
        end
    end
    return ReferenceCircuit(elements, nodes, source_count, state_count)
end

voltage(circuit, y, node) = node == "0" ? 0.0 : y[circuit.nodes[node]]

function add_current!(residual, circuit, node, current_A)
    if node != "0"
        residual[circuit.nodes[node]] += current_A
    end
    return nothing
end

# 미지수 y = [마디 전압, 전압원 전류, 저장 원소 미지수], 저장 상태 x에서의 잔차.
function circuit_residual(circuit, y, x, t)
    node_count = length(circuit.nodes)
    storage_offset = node_count + circuit.source_count
    residual = zeros(length(y))
    source = 0
    slot = 0
    for element in circuit.elements
        kind = element[1]
        if kind == :R
            current_A = (voltage(circuit, y, element[2]) - voltage(circuit, y, element[3])) / element[4]
            add_current!(residual, circuit, element[2], current_A)
            add_current!(residual, circuit, element[3], -current_A)
        elseif kind == :V
            source += 1
            row = node_count + source
            current_A = y[row]
            add_current!(residual, circuit, element[2], current_A)
            add_current!(residual, circuit, element[3], -current_A)
            residual[row] = voltage(circuit, y, element[2]) - voltage(circuit, y, element[3]) - element[4](t)
        elseif kind == :C
            slot += 1
            row = storage_offset + slot
            current_A = y[row]
            add_current!(residual, circuit, element[2], current_A)
            add_current!(residual, circuit, element[3], -current_A)
            residual[row] = voltage(circuit, y, element[2]) - voltage(circuit, y, element[3]) - x[slot]
        elseif kind == :T
            gate, drain, source_node, gs_F, gd_F, ds_F = element[2:7]
            gs_row = storage_offset + slot + 1
            gd_row = storage_offset + slot + 2
            gs_current = y[gs_row]
            gd_current = y[gd_row]
            # 세 가지 전류: G→S i_GS, G→D i_GD, D→S C_DS d(x₁ − x₂)/dt = C_DS (i_GS/C_GS − i_GD/C_GD).
            ds_current = ds_F * (gs_current / gs_F - gd_current / gd_F)
            add_current!(residual, circuit, gate, gs_current + gd_current)
            add_current!(residual, circuit, drain, -gd_current + ds_current)
            add_current!(residual, circuit, source_node, -gs_current - ds_current)
            residual[gs_row] = voltage(circuit, y, gate) - voltage(circuit, y, source_node) - x[slot + 1]
            residual[gd_row] = voltage(circuit, y, gate) - voltage(circuit, y, drain) - x[slot + 2]
            slot += 2
        else
            terminals = element[3]
            currents = element[2](element[4], voltage(circuit, y, terminals[1]), voltage(circuit, y, terminals[2]),
                voltage(circuit, y, terminals[3]))
            for k in 1:3
                add_current!(residual, circuit, terminals[k], currents[k])
            end
        end
    end
    return residual
end

# 저장 상태의 변화율 dx를 미지수 y에서 계산한다.
function storage_derivatives!(dx, circuit, y)
    offset = length(circuit.nodes) + circuit.source_count
    slot = 0
    for element in circuit.elements
        if element[1] == :C
            slot += 1
            dx[slot] = y[offset + slot] / element[4]
        elseif element[1] == :T
            dx[slot + 1] = y[offset + slot + 1] / element[5]
            dx[slot + 2] = y[offset + slot + 2] / element[6]
            slot += 2
        end
    end
    return dx
end

# 중앙 차분 야코비안.
function circuit_jacobian(circuit, y, x, t)
    jacobian = zeros(length(y), length(y))
    for k in eachindex(y)
        step = 1e-7 * max(1.0, abs(y[k]))
        plus = copy(y)
        minus = copy(y)
        plus[k] += step
        minus[k] -= step
        jacobian[:, k] = (circuit_residual(circuit, plus, x, t) - circuit_residual(circuit, minus, x, t)) / (2step)
    end
    return lu(jacobian)
end

# 현 Newton: 야코비안을 처음에 한 번 만들고, 10번 안에 수렴하지 않으면 다시 만든다.
# 마디 전압 보정은 한 번에 2 V 이하로 줄인다 (지수 구간의 큰 걸음 방지). 접합 지수는 x > 40에서 직선이라 넘치지 않는다.
# 수렴하면 두 번 더 반복해 반올림 수준까지 줄인다 (적분기 오차 추정에 Newton 잡음이 섞이지 않게).
function solve_circuit!(y, circuit, x, t)
    node_count = length(circuit.nodes)
    converged_count = 0
    factorization = circuit_jacobian(circuit, y, x, t)
    for iteration in 1:2000
        if iteration % 10 == 0
            factorization = circuit_jacobian(circuit, y, x, t)
        end
        correction = factorization \ circuit_residual(circuit, y, x, t)
        largest_V = maximum(abs, correction[1:node_count])
        if largest_V > 2
            correction .*= 2 / largest_V
        end
        y .-= correction
        if maximum(abs, correction) <= 1e-13 * max(1.0, maximum(abs, y))
            converged_count += 1
            if converged_count == 3
                return y
            end
        end
    end
    residual = circuit_residual(circuit, y, x, t)
    if maximum(abs, residual) > 1e-10
        throw(ErrorException("reference circuit Newton did not converge at t = $t, x = $x, residual = $(maximum(abs, residual))"))
    end
    return y
end

function transistor_reference_outputs(name, times_s)
    elements, output_node = reference_netlist(name)
    circuit = ReferenceCircuit(elements)
    unknown_count = length(circuit.nodes) + circuit.source_count + circuit.state_count
    guess = zeros(unknown_count)
    function rhs!(dx, x, t)
        solve_circuit!(guess, circuit, x, t)
        storage_derivatives!(dx, circuit, guess)
        return nothing
    end
    method = NDF(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(circuit.state_count)
    values = zeros(length(times_s))
    solve_circuit!(guess, circuit, state, times_s[1])
    values[1] = voltage(circuit, guess, output_node)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        solve_circuit!(guess, circuit, state, times_s[k])
        values[k] = voltage(circuit, guess, output_node)
    end
    return reshape(values, 1, :)
end

function transistor_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
