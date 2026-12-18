# 작업 301b: SPICE 다항식 제어 원천 8개의 시험 모델 Q1과 기준해를 만든다.
#
# 제어 전압 x₁ = 2 sin(2π 50 t) [V], x₂ = 1 + sin(2π 30 t) [V]다.
# 제어 전류는 같은 전압을 2 Ω에 걸어 만든다: x₁ = sin(2π 50 t) [A], x₂ = (1 + sin(2π 30 t))/2 [A].
# 원천마다 출력에 1 Ω 부하를 달고 그 전압을 기록한다. 전류 출력이면 v = 1 Ω · y다.
# 기준해는 블록 코드와 따로 전개한 다항식이다.
module ElectricalPolynomialSourcesFixtures

using NuriNetwork
using NuriSystem

export POLYNOMIAL_STOP_S, polynomial_case_system, polynomial_reference_outputs

const POLYNOMIAL_STOP_S = 0.1
const ONE_CONTROL = [0.5, 1.0, 0.3]
const TWO_CONTROL = [0.1, 1.0, -0.5, 0.2, 0.3, 0.1]
const SOURCE_NAMES = ("pvcvs", "pvccs", "pccvs", "pcccs", "pvcvs2", "pvccs2", "pccvs2", "pcccs2")

function first_source()
    return ElectricalVoltageSource(; amplitude_V=2.0, frequency_Hz=50.0)
end

function second_source()
    return ElectricalVoltageSource(; dc_voltage_V=1.0, amplitude_V=1.0, frequency_Hz=30.0)
end

# 제어 단자쌍 하나를 만들어 그 두 절점 이름을 돌려준다. 전류 제어면 원천 → 2 Ω → 제어 단락이다.
function add_control!(network, prefix, source, current_control)
    add_component!(network, "$(prefix)_source", source, "$(prefix)_s", "ground")
    if current_control
        add_component!(network, "$(prefix)_resistor", Resistor(; resistance_Ohm=2.0), "$(prefix)_s", "$(prefix)_c")
        return ("$(prefix)_c", "ground")
    end
    return ("$(prefix)_s", "ground")
end

"""
    polynomial_case_system()

다항식 제어 원천 8개의 BlockSystem이다. 회로망 블록 이름은 "net"이고 출력은 부하 전압 8개다.
"""
function polynomial_case_system()
    network = PhysicalNetwork()
    sources = (PVCVS(; coefficients=ONE_CONTROL), PVCCS(; coefficients=ONE_CONTROL),
        PCCVS(; coefficients=ONE_CONTROL), PCCCS(; coefficients=ONE_CONTROL),
        PVCVS2(; coefficients=TWO_CONTROL), PVCCS2(; coefficients=TWO_CONTROL),
        PCCVS2(; coefficients=TWO_CONTROL), PCCCS2(; coefficients=TWO_CONTROL))
    for (name, source) in zip(SOURCE_NAMES, sources)
        current_control = source.control === :current
        nodes = String[]
        append!(nodes, add_control!(network, "$(name)_x1", first_source(), current_control))
        if source.control_count == 2
            append!(nodes, add_control!(network, "$(name)_x2", second_source(), current_control))
        end
        push!(nodes, "$(name)_out", "ground")
        add_component!(network, name, source, nodes...)
        add_component!(network, "$(name)_load", Resistor(; resistance_Ohm=1.0), "$(name)_out", "ground")
        add_component!(network, "$(name)_sensor", VoltageSensor(), "$(name)_out", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

"""
    polynomial_reference_outputs(times_s)

기준 출력 (8 × 시각 수)을 돌려준다.
"""
function polynomial_reference_outputs(times_s)
    outputs = zeros(length(SOURCE_NAMES), length(times_s))
    for (column, t) in enumerate(times_s)
        first_voltage = 2 * sin(2pi * 50 * t)
        second_voltage = 1 + sin(2pi * 30 * t)
        voltage_controls = (first_voltage, second_voltage)
        current_controls = (first_voltage / 2, second_voltage / 2)
        for (row, name) in enumerate(SOURCE_NAMES)
            controls = startswith(name, "pv") ? voltage_controls : current_controls
            x1 = controls[1]
            x2 = controls[2]
            if endswith(name, "2")
                p = TWO_CONTROL
                outputs[row, column] = p[1] + p[2] * x1 + p[3] * x2 + p[4] * x1^2 + p[5] * x1 * x2 + p[6] * x2^2
            else
                p = ONE_CONTROL
                outputs[row, column] = p[1] + p[2] * x1 + p[3] * x1^2
            end
        end
    end
    return outputs
end

end
