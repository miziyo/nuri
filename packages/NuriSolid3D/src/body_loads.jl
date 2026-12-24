# 몸 전체에 주는 하중: 도는 물체의 원심력과 온도 변화.

"""
    Rotation(speed_rad_s, axis, center)

축 (단위 벡터 `axis`, 축 위의 점 `center`) 둘레로 일정한 빠르기 ω로 도는 물체. 물체와 함께 도는 좌표에서 원심력이 체적력이 된다:

    b = ρ ω² r⊥,   r⊥ = (x − c) − ((x − c) · a) a.

x는 변형 전의 자리다.
"""
struct Rotation
    speed_rad_s::Float64
    axis::Point3
    center::Point3
    Rotation(speed_rad_s::Real, axis, center) = new(speed_rad_s, unit_axis(axis), point3(center))
end

function unit_axis(axis)
    direction = point3(axis)
    if norm3(direction) == 0
        throw(ArgumentError("the axis must not be zero"))
    end
    return scale3(direction, 1 / norm3(direction))
end

# 축에서 점 x까지의 수직 벡터 r⊥ (m).
function axis_arm(axis::Point3, center::Point3, x)
    arm = sub3(x, center)
    return sub3(arm, scale3(axis, dot3(arm, axis)))
end

# 점 x의 원심 가속도 ω² r⊥ (m/s²).
centrifugal_acceleration(::Nothing, x) = (0.0, 0.0, 0.0)
centrifugal_acceleration(rotation::Rotation, x) = scale3(axis_arm(rotation.axis, rotation.center, x), rotation.speed_rad_s^2)

"""
    TemperatureRise(; rise_K=0, gradient_K_m=(0, 0, 0), radial_gradient_K_m=0, axis=(0, 0, 1), center=(0, 0, 0))

응력이 없던 때보다 오른 온도의 장:

    ΔT(x) = rise + g · (x − c) + g_r |r⊥|,

r⊥는 축 (`axis`, 축 위의 점 `center` = c)에서 x까지의 수직 벡터다. `SolidProblem`의 `temperature_rise`에는 이 값이나 함수 `x -> ΔT`를 준다.
"""
struct TemperatureRise
    rise_K::Float64
    gradient_K_m::Point3
    radial_gradient_K_m::Float64
    axis::Point3
    center::Point3
end

function TemperatureRise(; rise_K::Real=0.0, gradient_K_m=(0.0, 0.0, 0.0), radial_gradient_K_m::Real=0.0,
                         axis=(0.0, 0.0, 1.0), center=(0.0, 0.0, 0.0))
    return TemperatureRise(Float64(rise_K), point3(gradient_K_m), Float64(radial_gradient_K_m), unit_axis(axis), point3(center))
end

(field::TemperatureRise)(x) =
    field.rise_K + dot3(field.gradient_K_m, sub3(x, field.center)) + field.radial_gradient_K_m * norm3(axis_arm(field.axis, field.center, x))

# 요소마다 적분점의 열 압력 p_T (Pa).
function thermal_pressures(mesh::SolidMesh, material::LinearElastic, rules::Vector{ElementQuadrature}, temperature_rise)
    return map(mesh.active_elements, rules) do element, rule
        return [thermal_pressure(material, temperature_rise(reference_to_physical(mesh, element, reference))) for reference in rule.reference_points]
    end
end

"""
    thermal_force(element_dofs, rules, pressures) -> Vector{Float64}

온도 변화의 등가 절점 힘 f_ai = ∫_Ω p_T ∂N_a/∂xᵢ dV (N).
"""
function thermal_force(node_count::Integer, element_dofs, rules::Vector{ElementQuadrature}, pressures)
    force = zeros(3 * node_count)
    for (dofs, rule, pressures_pa) in zip(element_dofs, rules, pressures)
        for (gradients, weight_m3, pressure_pa) in zip(rule.shape_gradients, rule.weights_m3, pressures_pa)
            for a in 1:Q2_NODE_COUNT, i in 1:3
                force[dofs[3 * (a - 1) + i]] += weight_m3 * pressure_pa * gradients[a, i]
            end
        end
    end
    return force
end
