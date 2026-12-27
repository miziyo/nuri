# 역전달 정전용량을 표에서 구하고 각 분기의 직렬 저항을 따로 고려한다.

"""
    EEIGBTSeriesCapacitors(tables, resistance_Ohm)

게이트와 이미터, 컬렉터와 이미터, 컬렉터와 게이트 사이의 분기를 이 순서로 둔다.
단자 전압 V와 용량 전압 v는 V = v + R i로 다르다. 따라서 용량 전압 세 개는 각각 상태다.
각각의 전류는 i = C(v) dv/dt이다. C_GE와 C_CE는 v_CE에서, C_GC는 v_CG에서 읽는다.
C_CE가 항상 0이면 그 분기를 만들지 않는다.
"""
struct EEIGBTSeriesCapacitors <: Component
    tables::EEIGBTCapacitors
    resistance_Ohm::Float64
    has_collector::Bool
    function EEIGBTSeriesCapacitors(tables::EEIGBTCapacitors, resistance_Ohm)
        resistance = ee_positive_parameter(resistance_Ohm, :capacitance_series_Ohm)
        if !tables.reverse_transfer_table
            throw(ArgumentError("분기 직렬 저항은 역전달 용량표에서만 지정할 수 있습니다."))
        end
        collector_F = tables.collector_emitter_F
        has_collector = !all(iszero, collector_F)
        if has_collector && any(iszero, collector_F)
            throw(ArgumentError("직렬 저항을 쓸 때 C_CE는 표 전체에서 양수이거나 모두 0이어야 합니다."))
        end
        return new(tables, resistance, has_collector)
    end
end

port_domains(::EEIGBTSeriesCapacitors) = (Electrical, Electrical, Electrical)
component_states(component::EEIGBTSeriesCapacitors) = component.has_collector ? 3 : 2
component_internals(component::EEIGBTSeriesCapacitors) = component_states(component)
initial_states(component::EEIGBTSeriesCapacitors) = zeros(component_states(component))
is_linear(::EEIGBTSeriesCapacitors) = false

@inline function evaluate!(residual, jacobian, component::EEIGBTSeriesCapacitors, view, point, mode)
    resistance = component.resistance_Ohm
    ee_stamp_voltage_branch!(residual, jacobian, view, point, 1, 3, 1, state(point, view, 1), resistance)
    if component.has_collector
        ee_stamp_voltage_branch!(residual, jacobian, view, point, 2, 3, 2, state(point, view, 2), resistance)
    end
    index = component_states(component)
    ee_stamp_voltage_branch!(residual, jacobian, view, point, 2, 1, index, state(point, view, index), resistance)
    return nothing
end

@inline function state_derivatives!(dx, component::EEIGBTSeriesCapacitors, view, point, mode)
    tables = component.tables
    index = component_states(component)
    gate_V = state(point, view, 1)
    reverse_V = state(point, view, index)
    collector_V = component.has_collector ? state(point, view, 2) : across(point, view, 2) - across(point, view, 3)
    gate_F = ee_igbt_clamped_lookup(tables.gate_emitter_F, tables.gate_V, tables.collector_V, gate_V, collector_V)
    reverse_F = ee_igbt_clamped_lookup(tables.gate_collector_F, tables.gate_V, tables.collector_V, gate_V, reverse_V)
    if tables.oxide && reverse_V < tables.oxide_V
        reverse_F = tables.oxide_F
    end
    dx[view.states[1]] = internal(point, view, 1) / gate_F
    if component.has_collector
        i, fraction = ee_igbt_clamped_segment(tables.collector_V, collector_V)
        collector_F = (1 - fraction) * tables.collector_emitter_F[i] + fraction * tables.collector_emitter_F[i + 1]
        dx[view.states[2]] = internal(point, view, 2) / collector_F
    end
    dx[view.states[index]] = internal(point, view, index) / reverse_F
    return nothing
end
