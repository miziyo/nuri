# Driveline Tire (Friction Parameterized): 바퀴 축과 노면 사이의 미끄럼을 마찰 클러치로 나타낸다.

"""
    TireSlipOutput(; radius_m=0.3, velocity_tolerance_m_s=1e-3, slip_output=:relative)

포트 (A 축, W 바퀴, H 허브)의 미끄럼 출력 부품이다. 흐름은 없다. S = ω_A − ω_W [rad/s]이고
`:relative`면 S_rel = r S / √(V_H² + v_tol²) [무차원], `:absolute`면 S를 출력한다.
"""
struct TireSlipOutput <: Component
    radius_m::Float64
    velocity_tolerance_m_s::Float64
    relative::Bool

    function TireSlipOutput(; radius_m=0.3, velocity_tolerance_m_s=1e-3, slip_output=:relative)
        radius_m = checked_positive_parameter(radius_m, :radius_m)
        velocity_tolerance_m_s = checked_positive_parameter(velocity_tolerance_m_s, :velocity_tolerance_m_s)
        if slip_output !== :relative && slip_output !== :absolute
            throw(ArgumentError("slip_output must be :relative or :absolute"))
        end
        return new(radius_m, velocity_tolerance_m_s, slip_output === :relative)
    end
end

port_domains(::TireSlipOutput) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_outputs(::TireSlipOutput) = 1
evaluate!(residual, jacobian, ::TireSlipOutput, view, point, mode) = nothing

@inline function component_outputs!(y, output::TireSlipOutput, view, point, mode)
    slip_rad_s = across(point, view, 1) - across(point, view, 2)
    if output.relative
        hub_m_s = across(point, view, 3)
        y[view.outputs[1]] = output.radius_m * slip_rad_s / sqrt(hub_m_s^2 + output.velocity_tolerance_m_s^2)
    else
        y[view.outputs[1]] = slip_rad_s
    end
    return nothing
end

"""
    TireFrictionParameterized(; radius_m=0.3, static_coefficient=0.9, kinetic_coefficient=0.7,
                              minimum_normal_force_N=10, velocity_tolerance_m_s=1e-3, slip_output=:relative,
                              inertia=false, inertia_kg_m2=1, belt_inertia_kg_m2=0.3, initial_velocity_rad_s=0)

Simscape Driveline Tire (Friction Parameterized), 고정 마찰 계수. 포트 (A, H), 입력 N [N], 출력 S다.
A와 바퀴 축 W 사이에 마찰 클러치 (`LoadedContactRotationalFriction`, 용량 (N − N_min)⁺ r)를 두고,
W와 H는 V_H = r ω_W로 굴린다 (`WheelAxle`). 관성을 켜면 A에 J + J_belt를 단다 (Simscape 기록, PC 2026-12-24:
관성을 켜면 바퀴 관성과 벨트 관성이 함께 A에 붙는다, docs/problems/174). 표 마찰, 유연부, 구름 저항은
아직 없다.
"""
struct TireFrictionParameterized <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function TireFrictionParameterized(; radius_m=0.3, static_coefficient=0.9, kinetic_coefficient=0.7,
                                       minimum_normal_force_N=10, velocity_tolerance_m_s=1e-3,
                                       slip_output=:relative, inertia=false, inertia_kg_m2=1,
                                       belt_inertia_kg_m2=0.3, initial_velocity_rad_s=0)
        wheel = WheelAxle(; radius_m)
        clutch = LoadedContactRotationalFriction(; effective_radius_m=wheel.radius_m, static_coefficient,
            kinetic_coefficient, threshold_force_N=minimum_normal_force_N)
        output = TireSlipOutput(; radius_m=wheel.radius_m, velocity_tolerance_m_s, slip_output)
        parts = Tuple{String, Component, Tuple}[]
        if inertia
            total_inertia = checked_positive_parameter(inertia_kg_m2, :inertia_kg_m2) +
                checked_nonnegative_parameter(belt_inertia_kg_m2, :belt_inertia_kg_m2)
            push!(parts, ("inertia", Inertia(; inertia_kg_m2=total_inertia, initial_velocity_rad_s), (1,)))
        end
        push!(parts, ("friction", clutch, (1, "wheel")))
        push!(parts, ("wheel_axle", wheel, ("wheel", 2)))
        push!(parts, ("slip", output, (1, "wheel", 2)))
        return new(parts)
    end
end

composite_parts(tire::TireFrictionParameterized) = tire.parts
composite_port_domains(::TireFrictionParameterized) = (MechanicalRotational, MechanicalTranslational)
