# 작업 312k: Synchronous Machine Field Circuit.
#
# 식 출처: PC Simscape 측정 (docs/problems/312k-pc-probe.md 1절, 블록 원본은 열지 않음)과 MathWorks 문서의 기본값.
# 이상 전압원과 전류계다. 저항도 상태도 없다.

"""
    ee_field_circuit_bases(rated_power_VA, mutual_inductance_pu, field_resistance_pu; field_current_A=nothing,
                           field_voltage_V=nothing)

계자 회로의 pu 기준 (E_base [V], I_base [A])을 돌려준다. 무부하에서 정격 전압을 내는 값이다.

    E_base · I_base = R_fd S / L_adu²

`field_current_A`를 주면 I_base = field_current_A, `field_voltage_V`를 주면 E_base = field_voltage_V다.
"""
function ee_field_circuit_bases(rated_power_VA, mutual_inductance_pu, field_resistance_pu; field_current_A=nothing,
        field_voltage_V=nothing)
    product = field_resistance_pu * rated_power_VA / mutual_inductance_pu^2
    if field_current_A !== nothing
        return product / field_current_A, Float64(field_current_A)
    end
    if field_voltage_V === nothing
        throw(ArgumentError("give field_current_A or field_voltage_V"))
    end
    return Float64(field_voltage_V), product / field_voltage_V
end

"""
    SynchronousMachineFieldCircuit(; unit=:si, rated_power_VA=555e6, base_source=:current, field_current_A=1300,
        field_voltage_V=92.95, mutual_inductance_pu=1.66, field_resistance_pu=0.0006)

Synchronous Machine Field Circuit다. 포트 (fd+, fd−), 입력 E_fd, 출력 I_fd.

    v_fd+ − v_fd− = E_fd · E_base,   I_fd = i_fd / I_base   (i_fd는 fd+로 나가는 전류)

`unit=:si`면 E_base = 1 V, I_base = 1 A다. `unit=:pu`면 기준은 `ee_field_circuit_bases`다
(`base_source=:current`는 field_current_A, `:voltage`는 field_voltage_V로 정함). 기본값에서 92.9576 V, 1300 A다.
standard 매개변수 (X_d, T'_d0 등)는 없다.
"""
struct SynchronousMachineFieldCircuit <: Component
    voltage_base_V::Float64
    current_base_A::Float64
end

function SynchronousMachineFieldCircuit(; unit=:si, rated_power_VA=555e6, base_source=:current, field_current_A=1300,
        field_voltage_V=92.95, mutual_inductance_pu=1.66, field_resistance_pu=0.0006)
    if unit == :si
        return SynchronousMachineFieldCircuit(1.0, 1.0)
    end
    if unit != :pu
        throw(ArgumentError("unit must be :si or :pu"))
    end
    power = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    mutual = ee_positive_parameter(mutual_inductance_pu, :mutual_inductance_pu)
    resistance = ee_positive_parameter(field_resistance_pu, :field_resistance_pu)
    if base_source == :current
        bases = ee_field_circuit_bases(power, mutual, resistance;
            field_current_A=ee_positive_parameter(field_current_A, :field_current_A))
    elseif base_source == :voltage
        bases = ee_field_circuit_bases(power, mutual, resistance;
            field_voltage_V=ee_positive_parameter(field_voltage_V, :field_voltage_V))
    else
        throw(ArgumentError("base_source must be :current or :voltage"))
    end
    return SynchronousMachineFieldCircuit(bases[1], bases[2])
end

port_domains(::SynchronousMachineFieldCircuit) = (Electrical, Electrical)
component_internals(::SynchronousMachineFieldCircuit) = 1
component_inputs(::SynchronousMachineFieldCircuit) = 1
component_outputs(::SynchronousMachineFieldCircuit) = 1

@inline function evaluate!(residual, jacobian, component::SynchronousMachineFieldCircuit, view, point, mode)
    return ee_stamp_voltage_source!(residual, jacobian, view, point, 1, 2, 1,
        input(point, view, 1) * component.voltage_base_V)
end

@inline function component_outputs!(y, component::SynchronousMachineFieldCircuit, view, point, mode)
    # 내부 미지수는 fd+에서 부품으로 들어가는 전류다. 출력은 fd+로 나가는 전류.
    y[view.outputs[1]] = -internal(point, view, 1) / component.current_base_A
    return nothing
end
