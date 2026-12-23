# 작업 311s: Zigzag-Delta-Wye Transformer. 자기 회로 합성 부품이다.
#
# 식 출처: MathWorks 문서 (zigzagdeltawyetransformer)는 매개변수만 있다. 반권선 권수, 배치, pu 기준, 자기 회로는
# PC Simscape 단자 어드미턴스 측정 (10가지 설정, 60·600 Hz)으로 정했고 측정 행렬과 3e-12로 맞음.

const EE_ZIGZAG_SECONDARIES = (:delta, :wye, :wye_delta)

"""
    ZigzagDeltaWyeTransformer(; rated_power_VA=100e6, rated_frequency_Hz=60, primary_voltage_V=24e3,
        interconnects=:internal, secondary=:wye_delta, delta_connection=:delta1, delta_voltage_V=4160,
        wye_voltage_V=4160, phase_shift_deg=-7.5, primary_resistance_pu=0.01, delta_resistance_pu=0.01,
        wye_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001, delta_leakage_pu=0.001,
        wye_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500)

Simscape Zigzag-Delta-Wye Transformer (3다리, 포화 없음)다. 포트는 (a1, b1, c1, [a1i, b1i, c1i], [a2, b2, c2],
[a3, b3, c3, n3])다. `interconnects=:accessible`이면 1i 포트가 있다 (N₂ 반권선의 중성점 쪽 끝, 아니면 내부 중성점에 묶음).
`secondary`는 `:delta` (2만), `:wye` (3만), `:wye_delta` (둘 다)다. 전압은 선간 실효값이다.

V_f = V₁/√3, φ = 위상 이동 (−60°는 −59.9°로)이고 반권선 권수는 N₁ = (2/√3) V_f sin(60° − |φ|), N₂ = (2/√3) V_f sin|φ|다.
상 k: 단자 → 다리 k의 N₁ (+) → 옆 다리의 N₂ (−) → 중성점. 옆 다리는 φ < 0이면 k+1, φ > 0이면 k−1이다.
pu 기준: Z_b1 = V₁²/S (1차, L_m, R_m), Z_b2 = 3V₂²/S (Δ, 권수 V₂), Z_b3 = V₃²/S (Y, 권수 V₃/√3).
1차 저항은 N₁ : N₂, 1차 누설은 N₁² : N₂²로 나눈다. 누설 R_l = N²/L은 권선마다 병렬이다.
다리 k (위 요크 T에서): N₁ → 옆 상의 N₂ → Δ 권선 → Y 권선 → R = N_m²/L_m → 맴돌이 (G = N_m²/R_m) → 아래 요크.
N_m은 φ < 0이면 N₁, φ > 0이면 N₁ + N₂다. 영상 가지 T → 아래 요크는 다리와 같은 R과 맴돌이 고리다.
"""
struct ZigzagDeltaWyeTransformer <: CompositeComponent
    rated_power_VA::Float64
    rated_frequency_Hz::Float64
    primary_voltage_V::Float64
    interconnects::Symbol
    secondary::Symbol
    delta_connection::Symbol
    delta_voltage_V::Float64
    wye_voltage_V::Float64
    phase_shift_deg::Float64
    primary_resistance_pu::Float64
    delta_resistance_pu::Float64
    wye_resistance_pu::Float64
    leakage::Bool
    primary_leakage_pu::Float64
    delta_leakage_pu::Float64
    wye_leakage_pu::Float64
    magnetizing_resistance::Bool
    magnetizing_resistance_pu::Float64
    magnetizing_reactance::Bool
    magnetizing_reactance_pu::Float64
end

function ZigzagDeltaWyeTransformer(; rated_power_VA=100e6, rated_frequency_Hz=60, primary_voltage_V=24e3,
        interconnects=:internal, secondary=:wye_delta, delta_connection=:delta1, delta_voltage_V=4160,
        wye_voltage_V=4160, phase_shift_deg=-7.5, primary_resistance_pu=0.01, delta_resistance_pu=0.01,
        wye_resistance_pu=0.01, leakage=false, primary_leakage_pu=0.001, delta_leakage_pu=0.001,
        wye_leakage_pu=0.001, magnetizing_resistance=false, magnetizing_resistance_pu=500,
        magnetizing_reactance=false, magnetizing_reactance_pu=500)
    if interconnects ∉ (:internal, :accessible)
        throw(ArgumentError("interconnects must be :internal or :accessible"))
    end
    if secondary ∉ EE_ZIGZAG_SECONDARIES
        throw(ArgumentError("secondary must be one of $(EE_ZIGZAG_SECONDARIES)"))
    end
    if delta_connection ∉ (:delta1, :delta11)
        throw(ArgumentError("delta_connection must be :delta1 or :delta11"))
    end
    shift_deg = finite_electrical_parameter(phase_shift_deg, "phase_shift_deg")
    if abs(shift_deg) > 60
        throw(ArgumentError("phase_shift_deg must be in [-60, 60]"))
    end
    return ZigzagDeltaWyeTransformer(ee_positive_parameter(rated_power_VA, :rated_power_VA),
        ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz),
        ee_positive_parameter(primary_voltage_V, :primary_voltage_V), interconnects, secondary, delta_connection,
        ee_positive_parameter(delta_voltage_V, :delta_voltage_V), ee_positive_parameter(wye_voltage_V, :wye_voltage_V),
        shift_deg == -60 ? -59.9 : shift_deg, ee_nonnegative_parameter(primary_resistance_pu, :primary_resistance_pu),
        ee_nonnegative_parameter(delta_resistance_pu, :delta_resistance_pu),
        ee_nonnegative_parameter(wye_resistance_pu, :wye_resistance_pu), Bool(leakage),
        ee_positive_parameter(primary_leakage_pu, :primary_leakage_pu),
        ee_positive_parameter(delta_leakage_pu, :delta_leakage_pu),
        ee_positive_parameter(wye_leakage_pu, :wye_leakage_pu), Bool(magnetizing_resistance),
        ee_positive_parameter(magnetizing_resistance_pu, :magnetizing_resistance_pu), Bool(magnetizing_reactance),
        ee_positive_parameter(magnetizing_reactance_pu, :magnetizing_reactance_pu))
end

"""
    zigzag_turns(transformer)

반권선 권수 (N₁, N₂)와 자화 기준 권수 N_m이다.
"""
function zigzag_turns(transformer::ZigzagDeltaWyeTransformer)
    phase_V = transformer.primary_voltage_V / sqrt(3)
    shift = abs(transformer.phase_shift_deg)
    turns1 = 2 / sqrt(3) * phase_V * sind(60 - shift)
    turns2 = 2 / sqrt(3) * phase_V * sind(shift)
    return turns1, turns2, transformer.phase_shift_deg < 0 ? turns1 : turns1 + turns2
end

ee_zigzag_has_delta(transformer) = transformer.secondary in (:delta, :wye_delta)
ee_zigzag_has_wye(transformer) = transformer.secondary in (:wye, :wye_delta)

composite_port_domains(transformer::ZigzagDeltaWyeTransformer) = ntuple(_ -> Electrical,
    3 + 3 * (transformer.interconnects === :accessible) + 3 * ee_zigzag_has_delta(transformer) +
    4 * ee_zigzag_has_wye(transformer))

function composite_parts(transformer::ZigzagDeltaWyeTransformer)
    parts = Tuple{String, Component, Tuple}[]
    omega = 2pi * transformer.rated_frequency_Hz
    power_VA = transformer.rated_power_VA
    base1 = transformer.primary_voltage_V^2 / power_VA
    base2 = 3transformer.delta_voltage_V^2 / power_VA
    base3 = transformer.wye_voltage_V^2 / power_VA
    turns1, turns2, magnetizing_turns = zigzag_turns(transformer)
    phases = ("a", "b", "c")
    next_port = 4
    open_ports = (0, 0, 0)
    if transformer.interconnects === :accessible
        open_ports = (4, 5, 6)
        next_port = 7
    end
    delta_ports = (0, 0, 0)
    if ee_zigzag_has_delta(transformer)
        delta_ports = (next_port, next_port + 1, next_port + 2)
        next_port += 3
    end
    wye_ports = (next_port, next_port + 1, next_port + 2)
    wye_neutral = next_port + 3
    neighbor(k) = transformer.phase_shift_deg < 0 ? mod1(k + 1, 3) : mod1(k - 1, 3)
    # 다리 k의 사슬 (위에서 아래로): (이름, 권수, 전기 시작, 전기 끝, 저항 [Ω], 누설 [H]).
    chains = [Any[] for _ in 1:3]
    primary_resistance_Ohm = transformer.primary_resistance_pu * base1
    primary_leakage_H = transformer.primary_leakage_pu * base1 / omega
    for (k, phase) in enumerate(phases)
        push!(chains[k], ("primary_$phase", turns1, k, "p$phase", primary_resistance_Ohm * turns1 / (turns1 + turns2),
            primary_leakage_H * turns1^2 / (turns1^2 + turns2^2)))
    end
    if turns2 > 0
        for (k, phase) in enumerate(phases)
            neutral = transformer.interconnects === :accessible ? open_ports[k] : "neutral"
            # (−) 반권선: 전류가 p → 중성점으로 흐르면 mmf가 음수 (전기 끝을 바꿔 둔다).
            push!(chains[neighbor(k)], ("zigzag_$phase", turns2, neutral, "p$phase",
                primary_resistance_Ohm * turns2 / (turns1 + turns2), primary_leakage_H * turns2^2 / (turns1^2 + turns2^2)))
        end
    end
    for (k, phase) in enumerate(phases)
        if ee_zigzag_has_delta(transformer)
            start, finish = ee_winding_nodes(transformer.delta_connection, delta_ports, 0, k)
            push!(chains[k], ("delta_$phase", transformer.delta_voltage_V, start, finish,
                transformer.delta_resistance_pu * base2, transformer.delta_leakage_pu * base2 / omega))
        end
        if ee_zigzag_has_wye(transformer)
            push!(chains[k], ("wye_$phase", transformer.wye_voltage_V / sqrt(3), wye_ports[k], wye_neutral,
                transformer.wye_resistance_pu * base3, transformer.wye_leakage_pu * base3 / omega))
        end
    end
    magnetizing_H = transformer.magnetizing_reactance_pu * base1 / omega
    limb_reluctance = transformer.magnetizing_reactance ? magnetizing_turns^2 / magnetizing_H : 0.0
    conductance_S = magnetizing_turns^2 / (transformer.magnetizing_resistance_pu * base1)
    for (k, phase) in enumerate(phases)
        upper = "T"
        for (position, (name, turns, start, finish, resistance_Ohm, leakage_H)) in enumerate(chains[k])
            lower = "m$(phase)$(position)"
            coil_start = start
            if resistance_Ohm > 0
                coil_start = "r_$name"
                push!(parts, ("$(name)_resistor", Resistor(; resistance_Ohm=resistance_Ohm), (start, coil_start)))
            end
            push!(parts, (name, ElectromagneticConverter(; turns=turns), (coil_start, finish, upper, lower)))
            if transformer.leakage
                push!(parts, ("$(name)_leakage", FundamentalReluctance(; reluctance_1_H=turns^2 / leakage_H),
                    (lower, upper)))
            end
            upper = lower
        end
        ee_zigzag_limb!(parts, transformer, "limb_$phase", upper, "e$phase", limb_reluctance, conductance_S)
    end
    ee_zigzag_limb!(parts, transformer, "zero_sequence", "T", "e0", limb_reluctance, conductance_S)
    push!(parts, ("core_reference", EECoreReference(), ("core",)))
    return parts
end

# 다리 (또는 영상 가지): 릴럭턴스, R_m이 있으면 맴돌이 고리를 거쳐 아래 요크로.
function ee_zigzag_limb!(parts, transformer, name, upper, middle, reluctance, conductance_S)
    bottom = transformer.magnetizing_resistance ? middle : "core"
    push!(parts, (name, FundamentalReluctance(; reluctance_1_H=reluctance), (upper, bottom)))
    if transformer.magnetizing_resistance
        push!(parts, ("$(name)_eddy", EddyCurrent(; conductance_S=conductance_S, series_reluctance_1_H=0,
            parallel_permeance_H=0), (middle, "core")))
    end
    return parts
end
