# 057c 시제품 (2026-12-14). 실행: 저장소 루트에서 julia --project=. prototypes/057-ab-pb/friction_stop_prototype.jl
# 1부: F1, F2는 030의 기존 블록 모델과 물리가 같다 (마찰 = 계수 × 법선력 (× 반경)). 기존 모델을 새 Simscape 결과와 비교한다.
# 2부: 양쪽 경계 ±0.1을 한쪽 정지면 두 개로 만든 H1, H2, H3, I1.
# 한쪽 정지면은 기존 Hard Stop의 아래 경계 0, 위 경계 1e3 (닿지 않음)으로 흉내 낸다.
# 상태 x는 간격 (gap)이고 처음 값은 0.1이다.
#   위쪽: 간격 = 0.1 − x_a → 포트 (R, C) = (ground, a)
#   아래쪽: 간격 = x_a + 0.1 → 포트 (R, C) = (a, ground)
using NuriNetwork, NuriSystem, NuriODE, Printf
const BENCHMARKS = joinpath(@__DIR__, "..", "..", "benchmarks")
const SIMSCAPE_DATA = joinpath(BENCHMARKS, "data")
include(joinpath(BENCHMARKS, "friction_stop_fixtures.jl"))
include(joinpath(BENCHMARKS, "impact_fixtures.jl"))
using .FrictionStopFixtures, .ImpactFixtures

readcsv(path) = reduce(hcat, [parse.(Float64, split(l, ','))[2:3] for l in Iterators.drop(eachline(path), 1)])
for name in ("F1", "F2")
    system = build_friction_stop_system(name)
    reference = friction_stop_reference(name)
    variants = name == "F1" ? ("F1", "F1b", "F1c") : ("F2", "F2b")
    for (solver, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        line = "$name $solver"
        for rtol in (1e-6, 1e-8, 1e-10)
            result = simulate(system, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=friction_stop_end_s(name), n_steps=100)
            outputs = friction_stop_outputs(result)
            line *= @sprintf(" %.2e", friction_stop_relative_error(outputs, reference))
            if rtol == 1e-10
                for v in variants
                    line *= @sprintf(" sim_%s=%.2e", v, friction_stop_relative_error(outputs, readcsv(joinpath(SIMSCAPE_DATA, "simscape_ab_pb_friction_stop_$v.csv"))))
                end
            end
        end
        println(line)
    end
end


function one_sided(kind, model; kwargs...)
    if kind == :translational
        return TranslationalHardStop(; model=model, lower_bound_m=0.0, upper_bound_m=1e3, initial_position_m=0.1, kwargs...)
    end
    return RotationalHardStop(; model=model, lower_bound_rad=0.0, upper_bound_rad=1e3, initial_angle_rad=0.1, kwargs...)
end

function build(name)
    network = PhysicalNetwork()
    source = nothing
    if name == "H1"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        stop = (; lower_stiffness_N_m=1e6, lower_damping_N_s_m=150.0, transition_m=1e-4)
        add_component!(network, "up", one_sided(:translational, :smooth; stop...), "ground", "a")
        add_component!(network, "lo", one_sided(:translational, :smooth; stop...), "a", "ground")
    elseif name == "H2"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
        stop = (; lower_stiffness_N_m_rad=100.0, lower_damping_N_m_s_rad=0.01, transition_rad=0.0)
        add_component!(network, "up", one_sided(:rotational, :full_undamped; stop...), "ground", "a")
        add_component!(network, "lo", one_sided(:rotational, :full_undamped; stop...), "a", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        source = SineWave(; amplitude=0.02, frequency_Hz=1.0)
    elseif name == "H3"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        stop = (; lower_stiffness_N_m=1e4, lower_damping_N_s_m=50.0, transition_m=0.0)
        add_component!(network, "up", one_sided(:translational, :full_damped; stop...), "ground", "a")
        add_component!(network, "lo", one_sided(:translational, :full_damped; stop...), "a", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=1.0), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        source = SineWave(; amplitude=15.0, frequency_Hz=0.5)
    elseif name == "I1"
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        add_component!(network, "up", one_sided(:translational, :impact), "ground", "a")
        add_component!(network, "lo", one_sided(:translational, :impact), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        source = SineWave(; amplitude=2.0, frequency_Hz=1 / 16, phase_rad=pi / 2)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if source !== nothing
        add_block!(system, "src", source)
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

simscape_new(name) = begin
    path = joinpath(SIMSCAPE_DATA, "simscape_ab_pb_friction_stop_$name.csv")
    rows = [parse.(Float64, split(line, ',')) for line in Iterators.drop(eachline(path), 1)]
    reduce(hcat, [row[2:3] for row in rows])
end

for name in ("H1", "H2", "H3", "I1")
    system = build(name)
    if name == "I1"
        reference = impact_reference("I1")
        t_end = impact_end_s("I1")
    else
        reference = friction_stop_reference(name)
        t_end = friction_stop_end_s(name)
    end
    simscape = isfile(joinpath(SIMSCAPE_DATA, "simscape_ab_pb_friction_stop_$name.csv")) ? simscape_new(name) : nothing
    for (solver, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        line = "$name $solver"
        for rtol in (1e-6, 1e-8, 1e-10)
            result = simulate(system, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=t_end, n_steps=100)
            outputs = result.outputs["net"][1:2, :]
            err = friction_stop_relative_error(outputs, reference)
            line *= @sprintf(" %.2e", err)
            if rtol == 1e-10
                line *= @sprintf(" ev=%d", length(result.events))
                if simscape !== nothing
                    line *= @sprintf(" sim=%.2e", friction_stop_relative_error(outputs, simscape))
                end
            end
        end
        println(line)
    end
end
