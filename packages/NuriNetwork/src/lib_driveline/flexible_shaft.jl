# Driveline Flexible Shaft: 비틀림 축을 집중 질량 요소 N개로 나눈 합성 부품이다.

"""
    FlexibleShaft(; inertia_kg_m2=0.01, stiffness_N_m_rad=1e4, damping_N_m_s_rad=0.1, segments=5)

Simscape Driveline Flexible Shaft의 집중 질량 모델이다. 포트는 (B, F)다. 축 전체의 관성 J [kg·m²],
비틀림 강성 k [N·m/rad], 감쇠 c [N·m·s/rad]를 요소 N개로 나눈다.

- 마디 0 (= B) … N (= F). 안쪽 마디의 관성은 J/N, 양 끝 마디의 관성은 J/(2N)이다.
- 요소 i (마디 i−1과 i 사이)는 강성 N k와 감쇠 N c의 스프링·감쇠기 병렬이다 (직렬 N개의 합이 k, c).

N = 1이면 양 끝 관성 J/2와 스프링·감쇠기 하나다. 모든 처음 각속도와 변형은 0이다.
"""
struct FlexibleShaft <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function FlexibleShaft(; inertia_kg_m2=0.01, stiffness_N_m_rad=1e4, damping_N_m_s_rad=0.1, segments=5)
        inertia_kg_m2 = finite_mechanical_parameter(inertia_kg_m2, :inertia_kg_m2)
        if inertia_kg_m2 <= 0
            throw(ArgumentError("inertia_kg_m2 must be positive"))
        end
        stiffness_N_m_rad, damping_N_m_s_rad = checked_compliance(stiffness_N_m_rad, damping_N_m_s_rad)
        if segments isa Integer
            if segments < 1
                throw(ArgumentError("segments must be a positive integer"))
            end
        else
            throw(ArgumentError("segments must be a positive integer"))
        end
        parts = Tuple{String, Component, Tuple}[]
        segment_inertia_kg_m2 = inertia_kg_m2 / segments
        segment_stiffness_N_m_rad = segments * stiffness_N_m_rad
        segment_damping_N_m_s_rad = segments * damping_N_m_s_rad
        for node in 0:segments
            # 양 끝 마디는 반 요소의 관성을 가진다.
            node_inertia_kg_m2 = segment_inertia_kg_m2
            if node == 0 || node == segments
                node_inertia_kg_m2 = segment_inertia_kg_m2 / 2
            end
            push!(parts, ("inertia_$node", Inertia(; inertia_kg_m2=node_inertia_kg_m2),
                (flexible_shaft_node(node, segments),)))
        end
        for i in 1:segments
            ports = (flexible_shaft_node(i - 1, segments), flexible_shaft_node(i, segments))
            push!(parts, ("spring_$i", RotationalSpring(; stiffness_N_m_rad=segment_stiffness_N_m_rad), ports))
            if segment_damping_N_m_s_rad > 0
                push!(parts, ("damper_$i", RotationalDamper(; damping_N_m_s_rad=segment_damping_N_m_s_rad), ports))
            end
        end
        return new(parts)
    end
end

# 마디 번호를 바깥 포트 번호 (0 → 1, N → 2) 또는 안쪽 마디 이름으로 바꾼다.
function flexible_shaft_node(node, segments)
    if node == 0
        return 1
    end
    if node == segments
        return 2
    end
    return "node_$node"
end

composite_parts(shaft::FlexibleShaft) = shaft.parts
composite_port_domains(::FlexibleShaft) = (MechanicalRotational, MechanicalRotational)
