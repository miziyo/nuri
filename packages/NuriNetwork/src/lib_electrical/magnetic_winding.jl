# 작업 310h: Winding (전기-자기 권선, 누설·저항 포함).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다:
#     F = N i,   v = −N dφ/dt + (N²/ℛ_l) di/dt + R_w i
# Foundation `ElectromagneticConverter` (mmf = N i, dφ/dt = −v_core/N)에 직렬 R_w, 직렬 누설 인덕턴스 N²/ℛ_l,
# 단자 사이 병렬 컨덕턴스 G_p를 붙인 합성 부품으로 만든다.

"""
    Winding(; turns=10, resistance_Ohm=1e-3, leakage_reluctance_1_H=1e5, parallel_conductance_S=0,
            initial_current_A=0, initial_flux_Wb=0)

Simscape Electrical Winding다. 포트 (+, −, N, S). 내부 구성: + → R_w → L_l = N²/ℛ_l → 변환기 (N 권선) → −,
+와 − 사이 G_p. `leakage_reluctance_1_H=Inf`이면 누설이 없고, `resistance_Ohm=0`이면 저항이 없다.
처음 조건은 누설 인덕터 전류 (`initial_current_A`)와 변환기 자속 (`initial_flux_Wb`, 권선 안에서 N → S,
v = −N dφ/dt)이다. 바깥 자기 회로에서 N → S로 흐르는 자속은 −φ다.
고장 (Winding fault)과 열 포트는 없다.
"""
struct Winding <: CompositeComponent
    turns::Float64
    resistance_Ohm::Float64
    leakage_inductance_H::Float64
    parallel_conductance_S::Float64
    initial_current_A::Float64
    initial_flux_Wb::Float64
end

function Winding(; turns=10, resistance_Ohm=1e-3, leakage_reluctance_1_H=1e5, parallel_conductance_S=0,
        initial_current_A=0, initial_flux_Wb=0)
    turns = ee_positive_parameter(turns, :turns)
    if leakage_reluctance_1_H == Inf
        leakage_H = 0.0
    else
        leakage_H = turns^2 / ee_positive_parameter(leakage_reluctance_1_H, :leakage_reluctance_1_H)
    end
    return Winding(turns, ee_nonnegative_parameter(resistance_Ohm, :resistance_Ohm), leakage_H,
        ee_nonnegative_parameter(parallel_conductance_S, :parallel_conductance_S),
        finite_electrical_parameter(initial_current_A, :initial_current_A),
        finite_electrical_parameter(initial_flux_Wb, :initial_flux_Wb))
end

composite_port_domains(::Winding) = (Electrical, Electrical, Magnetic, Magnetic)

function composite_parts(composite::Winding)
    parts = Tuple{String, Component, Tuple}[]
    # 직렬 사슬: 1 (+) → [R_w] → [L_l] → 변환기 → 2 (−). 없는 소자는 건너뛴다.
    chain_node = 1
    if composite.resistance_Ohm > 0
        resistor = Resistor(; resistance_Ohm=composite.resistance_Ohm)
        push!(parts, ("resistance", resistor, (chain_node, "after_resistance")))
        chain_node = "after_resistance"
    end
    if composite.leakage_inductance_H > 0
        push!(parts, ("leakage", Inductor(; inductance_H=composite.leakage_inductance_H, parallel_conductance_S=0,
            initial_current_A=composite.initial_current_A), (chain_node, "core")))
        chain_node = "core"
    end
    push!(parts, ("converter", ElectromagneticConverter(; turns=composite.turns,
        initial_flux_Wb=composite.initial_flux_Wb), (chain_node, 2, 3, 4)))
    if composite.parallel_conductance_S > 0
        push!(parts, ("parallel", Resistor(; resistance_Ohm=1 / composite.parallel_conductance_S), (1, 2)))
    end
    return parts
end
