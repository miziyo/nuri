# 실행: 저장소 루트에서 julia --project=. prototypes/057-ab-pb/cam_dependent_state_probe.jl
# 작업 057e 준비: 캠 식 v_F − v_B = D(θ) ω를 가진 시험 부품으로 Nuri 종속 상태 처리를 시험한다.
# 결과 (2026-12-14): 스프링만 단 종동절은 풀리고, 종동절 질량을 직접 달면 종속 상태 오류가 난다.
using NuriNetwork, NuriSystem, NuriODE
import NuriNetwork: port_domains, component_states, component_internals, initial_states, initial_displacement_links,
    evaluate!, state_derivatives!, is_linear, Component, MechanicalRotationalAB, MechanicalTranslationalPB,
    port_node, add_flow!, add_jacobian!, add_equation!, across, state, internal

# 시험용 캠: L(θ) = 0.25 + 0.1 sin θ, D(θ) = 0.1 cos θ. 포트 Br, Fr, Bt, Ft. 토크 부호 sign_t (물리 +1, Simscape −1).
struct CamProbe <: Component
    sign_t::Float64
end
port_domains(::CamProbe) = (MechanicalRotationalAB, MechanicalRotationalAB, MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::CamProbe) = 1
component_internals(::CamProbe) = 2
is_linear(::CamProbe) = false
initial_displacement_links(::CamProbe) = ((1, 2, 0.0), (3, 4, 0.25))
initial_states(::CamProbe, d) = [d[1]]
function evaluate!(residual, jacobian, cam::CamProbe, view, point, mode)
    br = port_node(view, 1); fr = port_node(view, 2); bt = port_node(view, 3); ft = port_node(view, 4)
    rf = view.internals[1]; rq = view.internals[2]
    f = internal(point, view, 1); q = internal(point, view, 2)
    D = 0.1 * cos(state(point, view, 1))
    add_flow!(residual, view, 1, cam.sign_t * D * f + q); add_jacobian!(jacobian, br, rf, cam.sign_t * D); add_jacobian!(jacobian, br, rq, 1.0)
    add_flow!(residual, view, 2, -q); add_jacobian!(jacobian, fr, rq, -1.0)
    add_flow!(residual, view, 3, f); add_jacobian!(jacobian, bt, rf, 1.0)
    add_flow!(residual, view, 4, -f); add_jacobian!(jacobian, ft, rf, -1.0)
    add_equation!(residual, view, 1, across(point, view, 4) - across(point, view, 3) - D * across(point, view, 1))
    add_jacobian!(jacobian, rf, ft, 1.0); add_jacobian!(jacobian, rf, bt, -1.0); add_jacobian!(jacobian, rf, br, -D)
    add_equation!(residual, view, 2, across(point, view, 1) - across(point, view, 2))
    add_jacobian!(jacobian, rq, br, 1.0); add_jacobian!(jacobian, rq, fr, -1.0)
end
function state_derivatives!(dx, ::CamProbe, view, point, mode)
    dx[view.states[1]] = across(point, view, 1)
end

function run_probe(label, with_mass, sign_t)
    network = PhysicalNetwork()
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=10), "r1", "r2")
    add_component!(network, "cam", CamProbe(sign_t), "r1", "r3", "ground", "f")
    if with_mass
        add_component!(network, "mass", MassPB(; mass_kg=0.1, initial_velocity_m_s=1.0), "f")
        add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m=50, rest_length_m=0.25), "ground", "f")
    else
        add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m=50, rest_length_m=0.25), "ground", "f")
    end
    add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute), "r1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    try
        result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=2.0, n_steps=200)
        w = result.outputs["net"][1, :]
        println(label, ": ω range ", extrema(w))
    catch err
        println(label, ": ", typeof(err), " ", sprint(showerror, err)[1:min(end, 300)])
    end
end


run_probe("mass + spring, physical sign", true, 1.0)
run_probe("spring only, physical sign", false, 1.0)
run_probe("spring only, Simscape sign", false, -1.0)
