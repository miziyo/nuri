# 작업 311c: Busbar, Busbar (DC), Cable and Connectors.
#
# 식 출처는 MathWorks 문서 (busbar, busbardc, cableandconnectors)다. Busbar 두 종은 연결 포트를 이상적으로 잇고, 측정 포트
# (load-flow 근사 값)는 없다. Cable and Connectors는 도체 저항 (표피 효과), 선택 인덕턴스, 접점 저항, 핀 사이 누설로 짓는다.

"""
    BusbarThreePhase(; connections=2, rated_voltage_V=√3·100/√2, frequency_Hz=60)

Busbar다. 포트 (a₁, b₁, c₁, …, a_n, b_n, c_n) (연결 n = 1~4). 연결 k ≥ 2의 각 상을 연결 1의 같은 상에 0 Ω으로 잇는다.
측정 포트 (Vt, ph, P, Q)는 없다 (문서 기본 "No", 시간 영역 값은 근사라고만 쓴다). 정격 전압·주파수는 측정에만 쓰여 저장만 한다.
"""
struct BusbarThreePhase <: CompositeComponent
    connections::Int
    rated_voltage_V::Float64
    frequency_Hz::Float64
end

function BusbarThreePhase(; connections=2, rated_voltage_V=sqrt(3) * 100 / sqrt(2), frequency_Hz=60)
    if connections < 1 || connections > 4
        throw(ArgumentError("connections must be 1, 2, 3 or 4"))
    end
    return BusbarThreePhase(Int(connections), ee_positive_parameter(rated_voltage_V, :rated_voltage_V),
        ee_positive_parameter(frequency_Hz, :frequency_Hz))
end

composite_port_domains(busbar::BusbarThreePhase) = ntuple(_ -> Electrical, 3 * busbar.connections)

function composite_parts(busbar::BusbarThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    if busbar.connections == 1
        push!(parts, ("open", OpenCircuitThreePhase(), (1, 2, 3)))
        return parts
    end
    for connection in 2:busbar.connections
        for phase in 1:3
            push!(parts, ("short_$(connection)_$phase", ElectricalShort(), (phase, 3 * (connection - 1) + phase)))
        end
    end
    return parts
end

"""
    BusbarDC(; connections=2, rated_voltage_V=1e3)

Busbar (DC)다. 포트 (1+, 1−, …, n+, n−) (연결 n = 1~4). 연결 k ≥ 2의 +, −를 연결 1의 +, −에 0 Ω으로 잇는다.
측정 포트 (Vt, P)는 없다.
"""
struct BusbarDC <: CompositeComponent
    connections::Int
    rated_voltage_V::Float64
end

function BusbarDC(; connections=2, rated_voltage_V=1e3)
    if connections < 1 || connections > 4
        throw(ArgumentError("connections must be 1, 2, 3 or 4"))
    end
    return BusbarDC(Int(connections), ee_positive_parameter(rated_voltage_V, :rated_voltage_V))
end

composite_port_domains(busbar::BusbarDC) = ntuple(_ -> Electrical, 2 * busbar.connections)

function composite_parts(busbar::BusbarDC)
    parts = Tuple{String, Component, Tuple}[]
    if busbar.connections == 1
        push!(parts, ("open", OpenCircuit(), (1, 2)))
        return parts
    end
    for connection in 2:busbar.connections
        push!(parts, ("short_$(connection)_positive", ElectricalShort(), (1, 2 * connection - 1)))
        push!(parts, ("short_$(connection)_negative", ElectricalShort(), (2, 2 * connection)))
    end
    return parts
end

const EE_VACUUM_PERMEABILITY_H_M = 4pi * 1e-7

"""
    awg_diameter_m(gauge)

AWG 번호 n의 도체 지름 d = 0.127 mm × 92^((36 − n)/39) [m]다.
"""
awg_diameter_m(gauge) = 0.127e-3 * 92^((36 - gauge) / 39)

"""
    cable_conductor_values(; conductivity_S_m=5.96e7, relative_permeability=1, length_m=1, diameter_m=0.5e-3,
                           skin_effect=false, frequency_Hz=50)

도체 하나의 저항과 인덕턴스 (R, L)를 구한다. r = 지름/2, ρ = 1/σ, μ = μ₀ μ_r, f = 표피 효과가 있으면 정격 주파수, 없으면 0:

    δ = 1/√(π μ σ f) (r ≥ δ일 때), 아니면 δ = r,   R = ρ L_c/(π (r² − (r − δ)²))
    Y = 1/(1 + r √(π/4 · μ σ f)),   L = (μ₀/2π) L_c (ln(2 L_c/r) − Y)
"""
function cable_conductor_values(; conductivity_S_m=5.96e7, relative_permeability=1, length_m=1, diameter_m=0.5e-3,
                                skin_effect=false, frequency_Hz=50)
    sigma = ee_positive_parameter(conductivity_S_m, :conductivity_S_m)
    mu = EE_VACUUM_PERMEABILITY_H_M * ee_positive_parameter(relative_permeability, :relative_permeability)
    conductor_length = ee_positive_parameter(length_m, :length_m)
    r = ee_positive_parameter(diameter_m, :diameter_m) / 2
    frequency = skin_effect ? ee_positive_parameter(frequency_Hz, :frequency_Hz) : 0.0
    depth = r
    if frequency > 0
        skin_depth = 1 / sqrt(pi * mu * sigma * frequency)
        if r >= skin_depth
            depth = skin_depth
        end
    end
    resistance = conductor_length / (sigma * pi * (r^2 - (r - depth)^2))
    shape = 1 / (1 + r * sqrt(pi / 4 * mu * sigma * frequency))
    inductance = EE_VACUUM_PERMEABILITY_H_M / (2pi) * conductor_length * (log(2 * conductor_length / r) - shape)
    return (resistance_Ohm=resistance, inductance_H=inductance)
end

"""
    CableAndConnectors(; conductors=1, input_connector=true, output_connector=true, conductivity_S_m=5.96e7,
                       relative_permeability=1, length_m=1, gauge=:custom, diameter_m=0.5e-3, model_inductance=false,
                       skin_effect=false, frequency_Hz=50, contact_resistance_Ohm=1, pin_conductance_S=1e-12)

Cable and Connectors다. 포트 (In₁ … In_N, Out₁ … Out_N) (도체 N개). 도체 k:

    In_k — 접점 저항 R_c (입력 연결자가 있으면) — 도체 R (+ L) — 접점 저항 R_c (출력 연결자가 있으면) — Out_k

N ≥ 2이면 각 연결자의 핀 쌍마다 누설 G (pin_conductance_S)를 둔다. 도체 값은 `cable_conductor_values`, gauge가 정수이면
지름은 `awg_diameter_m(gauge)`다. 재료 표는 없고 전도도를 직접 준다 (기본값은 문서 Custom 기본값). 열과 고장 선택지는 없다.
"""
struct CableAndConnectors <: CompositeComponent
    conductors::Int
    input_connector::Bool
    output_connector::Bool
    resistance_Ohm::Float64
    inductance_H::Float64
    contact_resistance_Ohm::Float64
    pin_conductance_S::Float64
end

function CableAndConnectors(; conductors=1, input_connector=true, output_connector=true, conductivity_S_m=5.96e7,
                            relative_permeability=1, length_m=1, gauge=:custom, diameter_m=0.5e-3,
                            model_inductance=false, skin_effect=false, frequency_Hz=50, contact_resistance_Ohm=1,
                            pin_conductance_S=1e-12)
    if conductors < 1
        throw(ArgumentError("conductors must be at least 1"))
    end
    if gauge === :custom || gauge == "custom"
        diameter = diameter_m
    elseif gauge isa Integer && 1 <= gauge <= 40
        diameter = awg_diameter_m(gauge)
    else
        throw(ArgumentError("gauge must be :custom or an AWG number from 1 to 40"))
    end
    values = cable_conductor_values(; conductivity_S_m, relative_permeability, length_m, diameter_m=diameter,
        skin_effect, frequency_Hz)
    inductance = Bool(model_inductance) ? values.inductance_H : 0.0
    return CableAndConnectors(Int(conductors), Bool(input_connector), Bool(output_connector), values.resistance_Ohm,
        inductance, ee_positive_parameter(contact_resistance_Ohm, :contact_resistance_Ohm),
        ee_nonnegative_parameter(pin_conductance_S, :pin_conductance_S))
end

composite_port_domains(cable::CableAndConnectors) = ntuple(_ -> Electrical, 2 * cable.conductors)

# 연결자 하나: 핀 k를 접점 저항으로 바깥 포트에 잇고, 바깥 포트 핀 쌍마다 누설을 둔다.
function cable_connector_parts!(parts, cable, name, outer_ports, pins)
    for k in 1:cable.conductors
        push!(parts, ("$(name)_contact_$k", Resistor(; resistance_Ohm=cable.contact_resistance_Ohm),
            (outer_ports[k], pins[k])))
    end
    if cable.pin_conductance_S > 0
        for k in 1:cable.conductors
            for j in (k + 1):cable.conductors
                push!(parts, ("$(name)_leakage_$(k)_$j", Resistor(; resistance_Ohm=1 / cable.pin_conductance_S),
                    (pins[k], pins[j])))
            end
        end
    end
    return parts
end

function composite_parts(cable::CableAndConnectors)
    parts = Tuple{String, Component, Tuple}[]
    N = cable.conductors
    inputs = collect(1:N)
    outputs = collect(N + 1:2N)
    starts = cable.input_connector ? ["input_pin_$k" for k in 1:N] : inputs
    finishes = cable.output_connector ? ["output_pin_$k" for k in 1:N] : outputs
    if cable.input_connector
        cable_connector_parts!(parts, cable, "input", inputs, starts)
    end
    if cable.output_connector
        cable_connector_parts!(parts, cable, "output", outputs, finishes)
    end
    for k in 1:N
        if cable.inductance_H > 0
            push!(parts, ("conductor_R_$k", Resistor(; resistance_Ohm=cable.resistance_Ohm), (starts[k], "middle_$k")))
            push!(parts, ("conductor_L_$k", Inductor(; inductance_H=cable.inductance_H, parallel_conductance_S=0),
                ("middle_$k", finishes[k])))
        else
            push!(parts, ("conductor_R_$k", Resistor(; resistance_Ohm=cable.resistance_Ohm), (starts[k], finishes[k])))
        end
    end
    return parts
end
