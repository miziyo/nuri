# Driveline Air Spring: 갇힌 기체의 폴리트로프 압축으로 힘을 내는 병진 스프링이다.

"""
    AirSpring(; piston_area_m2=0.01, initial_length_m=0.2, initial_pressure_Pa=3e5,
              atmospheric_pressure_Pa=101325, polytropic_index=1.4, initial_compression_m=0)

Simscape Driveline Air Spring. 포트는 (R, C)이고 압축량 x [m]는 dx/dt = v_R − v_C다.
피스톤 넓이 A [m²], 처음 기둥 길이 L₀ [m]에서 기체 부피는 V = A (L₀ − x)이고, 폴리트로프 지수 n으로

    p = p₀ (L₀ / (L₀ − x))ⁿ,  F = (p − p_atm) A

를 R에서 C로 전한다 (압축을 막는 쪽). L₀ − x ≤ 0.01 L₀이면 그 부피에서 압력을 고정해 0 나눗셈을 피한다.
"""
struct AirSpring <: Component
    piston_area_m2::Float64
    initial_length_m::Float64
    initial_pressure_Pa::Float64
    atmospheric_pressure_Pa::Float64
    polytropic_index::Float64
    initial_compression_m::Float64

    function AirSpring(; piston_area_m2=0.01, initial_length_m=0.2, initial_pressure_Pa=3e5,
                       atmospheric_pressure_Pa=101325, polytropic_index=1.4, initial_compression_m=0)
        piston_area_m2 = finite_mechanical_parameter(piston_area_m2, :piston_area_m2)
        if piston_area_m2 <= 0
            throw(ArgumentError("piston_area_m2 must be positive"))
        end
        initial_length_m = finite_mechanical_parameter(initial_length_m, :initial_length_m)
        if initial_length_m <= 0
            throw(ArgumentError("initial_length_m must be positive"))
        end
        initial_pressure_Pa = finite_mechanical_parameter(initial_pressure_Pa, :initial_pressure_Pa)
        if initial_pressure_Pa <= 0
            throw(ArgumentError("initial_pressure_Pa must be positive"))
        end
        atmospheric_pressure_Pa = finite_mechanical_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
        if atmospheric_pressure_Pa < 0
            throw(ArgumentError("atmospheric_pressure_Pa must be nonnegative"))
        end
        polytropic_index = finite_mechanical_parameter(polytropic_index, :polytropic_index)
        if polytropic_index < 1
            throw(ArgumentError("polytropic_index must be at least 1"))
        end
        initial_compression_m = finite_mechanical_parameter(initial_compression_m, :initial_compression_m)
        if initial_compression_m >= initial_length_m
            throw(ArgumentError("initial_compression_m must be smaller than initial_length_m"))
        end
        return new(piston_area_m2, initial_length_m, initial_pressure_Pa, atmospheric_pressure_Pa,
            polytropic_index, initial_compression_m)
    end
end

port_domains(::AirSpring) = (MechanicalTranslational, MechanicalTranslational)
component_states(::AirSpring) = 1
initial_states(component::AirSpring) = [component.initial_compression_m]

"""
    air_spring_force(component, compression_m)

압축량 x [m]에서 공기 스프링 힘 F = (p₀ (L₀/(L₀ − x))ⁿ − p_atm) A [N]를 반환한다.
"""
function air_spring_force(component::AirSpring, compression_m)
    length_m = component.initial_length_m
    # 남은 기둥 길이를 처음 길이의 1%에서 자른다.
    gas_length_m = max(length_m - compression_m, 0.01 * length_m)
    pressure_Pa = component.initial_pressure_Pa * (length_m / gas_length_m)^component.polytropic_index
    return (pressure_Pa - component.atmospheric_pressure_Pa) * component.piston_area_m2
end

@inline function evaluate!(residual, jacobian, component::AirSpring, view, point, mode)
    force_N = air_spring_force(component, state(point, view, 1))
    return evaluate_dissipator!(residual, jacobian, view, point, 0.0, force_N)
end

@inline function state_derivatives!(dx, ::AirSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end
