# Driveline Shock Absorber: 스프링, 감쇠기, 행정 끝 멈춤을 병렬로 묶은 합성 부품이다.

"""
    ShockAbsorber(; stiffness_N_m=1e4, damping_N_s_m=500, upper_bound_m=0.1, lower_bound_m=-0.1,
                  stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, initial_deformation_m=0)

Simscape Driveline Shock Absorber. 포트는 (R, C)이고 변형 x = x_R − x_C [m]다. 세 부품이 R과 C 사이에 병렬이다.

- 스프링 F = k x, 감쇠기 F = c v
- 행정 끝 멈춤 (`TranslationalHardStop`, `:full_damped`): x가 [x_low, x_up] 밖이면 F = k_s (x − x_경계) + c_s v

처음 변형은 스프링과 멈춤에 같이 준다.
"""
struct ShockAbsorber <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function ShockAbsorber(; stiffness_N_m=1e4, damping_N_s_m=500, upper_bound_m=0.1, lower_bound_m=-0.1,
                           stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, initial_deformation_m=0)
        spring = TranslationalSpring(; stiffness_N_m=stiffness_N_m, initial_deformation_m=initial_deformation_m)
        damper = TranslationalDamper(; damping_N_s_m=damping_N_s_m)
        stop = TranslationalHardStop(; upper_bound_m=upper_bound_m, lower_bound_m=lower_bound_m, model=:full_damped,
            upper_stiffness_N_m=stop_stiffness_N_m, lower_stiffness_N_m=stop_stiffness_N_m,
            upper_damping_N_s_m=stop_damping_N_s_m, lower_damping_N_s_m=stop_damping_N_s_m,
            initial_position_m=initial_deformation_m)
        parts = Tuple{String, Component, Tuple}[("spring", spring, (1, 2)), ("damper", damper, (1, 2)),
            ("stop", stop, (1, 2))]
        return new(parts)
    end
end

composite_parts(absorber::ShockAbsorber) = absorber.parts
composite_port_domains(::ShockAbsorber) = (MechanicalTranslational, MechanicalTranslational)
