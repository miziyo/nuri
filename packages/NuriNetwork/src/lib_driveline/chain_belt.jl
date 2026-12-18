# Driveline Chain Drive, Belt Drive (이상 벨트), Rod. 식과 기본값은 `.ssc` (PC 원본, 저장소에 올리지 않음)를 따른다.

# 축의 점성 손실 q = b ω를 포트 하나에 더한다 (기준에 대한 회전 속도).
@inline function add_shaft_viscous!(residual, jacobian, view, point, port, damping)
    add_flow!(residual, view, port, damping * across(point, view, port))
    node = port_node(view, port)
    add_jacobian!(jacobian, node, node, damping)
    return nothing
end

"""
    GroundViscous(damping)

포트 하나와 기준 사이의 점성 감쇠 q = b e다 (D는 회전 또는 병진 분야, b ≥ 0).
"""
struct GroundViscous{D<:Domain} <: Component
    damping::Float64

    GroundViscous{D}(damping) where {D} = new{D}(checked_nonnegative_parameter(damping, :damping))
end

port_domains(::GroundViscous{D}) where {D} = (D,)

@inline function evaluate!(residual, jacobian, component::GroundViscous, view, point, mode)
    return add_shaft_viscous!(residual, jacobian, view, point, 1, component.damping)
end

"""
    IdealWrapLink(; radius_a_m, radius_b_m, direction=1, damping_a_N_m_s_rad=0, damping_b_N_m_s_rad=0)

포트 (A, B)를 미끄럼 없는 체인·벨트로 잇는 부품이다. 장력 F [N]가 내부 미지수이고

    r_A ω_A − s r_B ω_B = 0,  q_A = −F r_A + b_A ω_A,  q_B = s F r_B + b_B ω_B

이다 (s = +1 같은 방향, −1 엇갈린 벨트). 장력이 하는 일은 0이고 점성만 일을 잃는다.
"""
struct IdealWrapLink <: Component
    radius_a_m::Float64
    radius_b_m::Float64
    direction::Float64
    damping_a_N_m_s_rad::Float64
    damping_b_N_m_s_rad::Float64

    function IdealWrapLink(; radius_a_m, radius_b_m, direction=1, damping_a_N_m_s_rad=0, damping_b_N_m_s_rad=0)
        if direction != 1 && direction != -1
            throw(ArgumentError("direction must be 1 or -1"))
        end
        return new(checked_positive_parameter(radius_a_m, :radius_a_m),
            checked_positive_parameter(radius_b_m, :radius_b_m), Float64(direction),
            checked_nonnegative_parameter(damping_a_N_m_s_rad, :damping_a_N_m_s_rad),
            checked_nonnegative_parameter(damping_b_N_m_s_rad, :damping_b_N_m_s_rad))
    end
end

port_domains(::IdealWrapLink) = (MechanicalRotational, MechanicalRotational)
component_internals(::IdealWrapLink) = 1

@inline function evaluate!(residual, jacobian, link::IdealWrapLink, view, point, mode)
    tension_N = internal(point, view, 1)
    row = view.internals[1]
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    signed_b_m = link.direction * link.radius_b_m
    add_flow!(residual, view, 1, -tension_N * link.radius_a_m)
    add_flow!(residual, view, 2, tension_N * signed_b_m)
    add_jacobian!(jacobian, node_a, row, -link.radius_a_m)
    add_jacobian!(jacobian, node_b, row, signed_b_m)
    add_shaft_viscous!(residual, jacobian, view, point, 1, link.damping_a_N_m_s_rad)
    add_shaft_viscous!(residual, jacobian, view, point, 2, link.damping_b_N_m_s_rad)
    add_equation!(residual, view, 1, link.radius_a_m * across(point, view, 1) - signed_b_m * across(point, view, 2))
    add_jacobian!(jacobian, row, node_a, link.radius_a_m)
    add_jacobian!(jacobian, row, node_b, -signed_b_m)
    return nothing
end

"""
    FlexibleChain(; radius_a_m=0.08, radius_b_m=0.04, damping_a_N_m_s_rad=0.001, damping_b_N_m_s_rad=0.001,
                  slack_m=0.05, stiffness_N_m=1e5, damping_N_s_m=5, initial_extension_m=0)

유연 체인이다. 상태는 체인 늘음 x (dx/dt = v = r_A ω_A − r_B ω_B)이고 처짐 s의 반을 넘으면 스프링이 걸린다:

    F = −k (x − s/2) − c v  (x > s/2),  F = −c v  (|x| ≤ s/2),  F = −k (x + s/2) − c v  (x < −s/2)
    q_A = −F r_A + b_A ω_A,  q_B = F r_B + b_B ω_B

처짐 구간에서도 감쇠가 걸린다 (`.ssc`와 같다). 처짐 경계 |x| = s/2는 모드 사건으로 잡는다.
"""
struct FlexibleChain <: Component
    radius_a_m::Float64
    radius_b_m::Float64
    damping_a_N_m_s_rad::Float64
    damping_b_N_m_s_rad::Float64
    half_slack_m::Float64
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    initial_extension_m::Float64

    function FlexibleChain(; radius_a_m=0.08, radius_b_m=0.04, damping_a_N_m_s_rad=0.001,
                           damping_b_N_m_s_rad=0.001, slack_m=0.05, stiffness_N_m=1e5, damping_N_s_m=5,
                           initial_extension_m=0)
        return new(checked_positive_parameter(radius_a_m, :radius_a_m),
            checked_positive_parameter(radius_b_m, :radius_b_m),
            checked_nonnegative_parameter(damping_a_N_m_s_rad, :damping_a_N_m_s_rad),
            checked_nonnegative_parameter(damping_b_N_m_s_rad, :damping_b_N_m_s_rad),
            checked_nonnegative_parameter(slack_m, :slack_m) / 2, checked_positive_parameter(stiffness_N_m, :stiffness_N_m),
            checked_nonnegative_parameter(damping_N_s_m, :damping_N_s_m),
            finite_mechanical_parameter(initial_extension_m, :initial_extension_m))
    end
end

port_domains(::FlexibleChain) = (MechanicalRotational, MechanicalRotational)
component_states(::FlexibleChain) = 1
initial_states(chain::FlexibleChain) = [chain.initial_extension_m]

# 모드: 0 처짐 안 (|x| ≤ s/2), 1 당김 (x > s/2), −1 반대쪽 당김 (x < −s/2). 경계를 감시 함수로 잡는다.
component_guards(::FlexibleChain) = 2
guard_directions(::FlexibleChain) = (1, 1)

function initial_mode(chain::FlexibleChain)
    if chain.initial_extension_m > chain.half_slack_m
        return 1
    elseif chain.initial_extension_m < -chain.half_slack_m
        return -1
    end
    return 0
end

function next_mode(::FlexibleChain, mode, guard)
    if mode == 0
        return guard == 1 ? 1 : -1
    end
    return 0
end

@inline function guards!(guard_values, chain::FlexibleChain, view, point, mode)
    extension_m = state(point, view, 1)
    half_slack_m = chain.half_slack_m
    if mode == 0
        guard_values[view.guards[1]] = extension_m - half_slack_m
        guard_values[view.guards[2]] = -half_slack_m - extension_m
    elseif mode == 1
        guard_values[view.guards[1]] = half_slack_m - extension_m
        guard_values[view.guards[2]] = -1.0
    else
        guard_values[view.guards[1]] = extension_m + half_slack_m
        guard_values[view.guards[2]] = -1.0
    end
    return nothing
end

"""
    chain_spring_force(chain, extension_m, mode)

모드 mode에서 처짐을 뺀 스프링 힘 −k (x ∓ s/2) [N] (처짐 안 모드 0에서는 0)을 반환한다.
"""
@inline function chain_spring_force(chain::FlexibleChain, extension_m, mode)
    if mode == 1
        return -chain.stiffness_N_m * (extension_m - chain.half_slack_m)
    elseif mode == -1
        return -chain.stiffness_N_m * (extension_m + chain.half_slack_m)
    end
    return 0.0
end

@inline function evaluate!(residual, jacobian, chain::FlexibleChain, view, point, mode)
    radius_a = chain.radius_a_m
    radius_b = chain.radius_b_m
    stretch_rate = radius_a * across(point, view, 1) - radius_b * across(point, view, 2)
    force_N = chain_spring_force(chain, state(point, view, 1), mode) - chain.damping_N_s_m * stretch_rate
    add_flow!(residual, view, 1, -force_N * radius_a)
    add_flow!(residual, view, 2, force_N * radius_b)
    # ∂F/∂ω_A = −c r_A, ∂F/∂ω_B = c r_B.
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    damping = chain.damping_N_s_m
    add_jacobian!(jacobian, node_a, node_a, damping * radius_a^2)
    add_jacobian!(jacobian, node_a, node_b, -damping * radius_a * radius_b)
    add_jacobian!(jacobian, node_b, node_a, -damping * radius_a * radius_b)
    add_jacobian!(jacobian, node_b, node_b, damping * radius_b^2)
    add_shaft_viscous!(residual, jacobian, view, point, 1, chain.damping_a_N_m_s_rad)
    add_shaft_viscous!(residual, jacobian, view, point, 2, chain.damping_b_N_m_s_rad)
    return nothing
end

@inline function state_derivatives!(dx, chain::FlexibleChain, view, point, mode)
    dx[view.states[1]] = chain.radius_a_m * across(point, view, 1) - chain.radius_b_m * across(point, view, 2)
    return nothing
end

"""
    ChainDrive(; model=:ideal, radius_a_m=0.08, radius_b_m=0.04, damping_a_N_m_s_rad=0.001,
               damping_b_N_m_s_rad=0.001, slack_m=0.05, stiffness_N_m=1e5, damping_N_s_m=5)

Simscape Driveline Chain Drive. 포트 (A, B). `:ideal`은 `IdealWrapLink` (같은 방향, r_A ω_A = r_B ω_B),
`:flexible`은 `FlexibleChain`이다. 끊어짐 선택지는 아직 없다.
"""
function ChainDrive(; model=:ideal, radius_a_m=0.08, radius_b_m=0.04, damping_a_N_m_s_rad=0.001,
                    damping_b_N_m_s_rad=0.001, slack_m=0.05, stiffness_N_m=1e5, damping_N_s_m=5)
    if model === :ideal
        return IdealWrapLink(; radius_a_m, radius_b_m, direction=1, damping_a_N_m_s_rad, damping_b_N_m_s_rad)
    elseif model === :flexible
        return FlexibleChain(; radius_a_m, radius_b_m, damping_a_N_m_s_rad, damping_b_N_m_s_rad, slack_m,
            stiffness_N_m, damping_N_s_m)
    end
    throw(ArgumentError("model must be :ideal or :flexible"))
end

"""
    BeltDrive(; drive_type=:open, radius_a_m=0.15, radius_b_m=0.3, damping_a_N_m_s_rad=0,
              damping_b_N_m_s_rad=0.001, inertia=false, inertia_a_kg_m2=0.01, inertia_b_kg_m2=0.03)

Simscape Driveline Belt Drive (이상 벨트). 포트 (A, B). `:open`은 r_A ω_A = r_B ω_B, `:crossed`는
r_A ω_A = −r_B ω_B다 (`IdealWrapLink`). 관성을 켜면 두 풀리에 J_A, J_B를 단다.
마찰 벨트 (평벨트, V벨트)와 벨트 유연성은 아직 없다.
"""
struct BeltDrive <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function BeltDrive(; drive_type=:open, radius_a_m=0.15, radius_b_m=0.3, damping_a_N_m_s_rad=0,
                       damping_b_N_m_s_rad=0.001, inertia=false, inertia_a_kg_m2=0.01, inertia_b_kg_m2=0.03)
        if drive_type === :open
            direction = 1
        elseif drive_type === :crossed
            direction = -1
        else
            throw(ArgumentError("drive_type must be :open or :crossed"))
        end
        parts = Tuple{String, Component, Tuple}[]
        push!(parts, ("belt", IdealWrapLink(; radius_a_m, radius_b_m, direction, damping_a_N_m_s_rad,
            damping_b_N_m_s_rad), (1, 2)))
        if inertia
            push!(parts, ("inertia_a", Inertia(; inertia_kg_m2=inertia_a_kg_m2), (1,)))
            push!(parts, ("inertia_b", Inertia(; inertia_kg_m2=inertia_b_kg_m2), (2,)))
        end
        return new(parts)
    end
end

composite_parts(drive::BeltDrive) = drive.parts
composite_port_domains(::BeltDrive) = (MechanicalRotational, MechanicalRotational)

"""
    Rod(; parameterization=:stiffness_mass, stiffness_N_m=5e8, mass_kg=20, length_m=1, outer_diameter_m=0.075,
        inner_diameter_m=0.05, density_kg_m3=7800, youngs_modulus_Pa=200e9, hollow=false, damping_ratio=0.01,
        segments=1, end_damping_N_s_m=[0, 0], initial_velocity_m_s=0)

Simscape Driveline Rod (축 방향 유연 막대). 포트 (B, F). 형상 매개변수화는 A = π/4 (D_o² − D_i²)
(속이 찬 막대는 D_i = 0), k = E A / L, m = ρ A L이다. 막대를 n개 마디로 나눠 질량 m / (n + 1) n + 1개를
스프링 n k와 감쇠 c = 2 ζ √(k m / 2)로 잇는다 (c는 n에 따라 바뀌지 않는다, `.ssc`와 같다).
양 끝에 기준에 대한 점성 감쇠를 단다.
"""
struct Rod <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function Rod(; parameterization=:stiffness_mass, stiffness_N_m=5e8, mass_kg=20, length_m=1,
                 outer_diameter_m=0.075, inner_diameter_m=0.05, density_kg_m3=7800, youngs_modulus_Pa=200e9,
                 hollow=false, damping_ratio=0.01, segments=1, end_damping_N_s_m=[0, 0], initial_velocity_m_s=0)
        if parameterization === :geometry
            outer_m = checked_positive_parameter(outer_diameter_m, :outer_diameter_m)
            inner_m = hollow ? checked_positive_parameter(inner_diameter_m, :inner_diameter_m) : 0.0
            if inner_m >= outer_m
                throw(ArgumentError("inner_diameter_m must be smaller than outer_diameter_m"))
            end
            area_m2 = pi / 4 * (outer_m^2 - inner_m^2)
            length_m = checked_positive_parameter(length_m, :length_m)
            stiffness_N_m = checked_positive_parameter(youngs_modulus_Pa, :youngs_modulus_Pa) * area_m2 / length_m
            mass_kg = checked_positive_parameter(density_kg_m3, :density_kg_m3) * area_m2 * length_m
        elseif parameterization === :stiffness_mass
            stiffness_N_m = checked_positive_parameter(stiffness_N_m, :stiffness_N_m)
            mass_kg = checked_positive_parameter(mass_kg, :mass_kg)
        else
            throw(ArgumentError("parameterization must be :stiffness_mass or :geometry"))
        end
        if segments isa Integer
            if segments < 1
                throw(ArgumentError("segments must be a positive integer"))
            end
        else
            throw(ArgumentError("segments must be a positive integer"))
        end
        damping_ratio = checked_nonnegative_parameter(damping_ratio, :damping_ratio)
        if length(end_damping_N_s_m) != 2
            throw(ArgumentError("end_damping_N_s_m must have two values"))
        end
        damping_N_s_m = 2 * damping_ratio * sqrt(stiffness_N_m * mass_kg / 2)
        node(i) = i == 0 ? 1 : i == segments ? 2 : "node$i"
        parts = Tuple{String, Component, Tuple}[]
        for i in 0:segments
            push!(parts, ("mass$i", Mass(; mass_kg=mass_kg / (segments + 1), initial_velocity_m_s), (node(i),)))
        end
        for i in 1:segments
            push!(parts, ("spring$i", TranslationalSpring(; stiffness_N_m=segments * stiffness_N_m),
                (node(i - 1), node(i))))
            if damping_N_s_m > 0
                push!(parts, ("damper$i", TranslationalDamper(; damping_N_s_m), (node(i - 1), node(i))))
            end
        end
        for (k, port) in enumerate((1, 2))
            damping = checked_nonnegative_parameter(end_damping_N_s_m[k], :end_damping_N_s_m)
            if damping > 0
                push!(parts, ("end_damper$k", GroundViscous{MechanicalTranslational}(damping), (port,)))
            end
        end
        return new(parts)
    end
end

composite_parts(rod::Rod) = rod.parts
composite_port_domains(::Rod) = (MechanicalTranslational, MechanicalTranslational)
