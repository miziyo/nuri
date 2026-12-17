# 작업 060b: 3D 관절과 1D 기계 회로망을 잇는 인터페이스 2개를 관절 없이 (속도 신호만으로) 검증한다.
# 기구와 함께 푸는 시험은 benchmarks/bench_multibody_interface.jl에 있다.

using NuriODE: BDF

function multibody_interface_system(network, velocity)
    system = BlockSystem()
    add_block!(system, "velocity", Constant(velocity))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("velocity", 1), ("net", 1))
    return system
end

function tight_interface_result(network, velocity; t_end=5e-3)
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    return simulate(multibody_interface_system(network, velocity), method; t_end, n_steps=50)
end

@testset "060b. Multibody 인터페이스" begin
    @testset "1. 포트, 상태, 입출력, 매개변수 검사" begin
        rotational = (MechanicalRotational, MechanicalRotational)
        translational = (MechanicalTranslational, MechanicalTranslational)
        for (component, domains, states) in (
                (RotationalMultibodyInterface(), rotational, Float64[]),
                (TranslationalMultibodyInterface(), translational, Float64[]),
                (RotationalMultibodyInterface(; velocity_filter_s=1e-3, initial_velocity_rad_s=1.5), rotational, [1.5]),
                (TranslationalMultibodyInterface(; velocity_filter_s=1e-3, initial_velocity_m_s=-0.4), translational, [-0.4]))
            @test port_domains(component) == domains
            @test component_internals(component) == 1
            @test component_inputs(component) == 1
            @test component_outputs(component) == 1
            @test component_states(component) == length(states)
            @test initial_states(component) == states
        end
        for block in (RotationalMultibodyInterface, TranslationalMultibodyInterface)
            @test_throws ArgumentError block(; velocity_filter_s=-1e-3)
            @test_throws ArgumentError block(; velocity_filter_s=NaN)
        end
        @test_throws ArgumentError RotationalMultibodyInterface(; initial_velocity_rad_s=Inf)
        @test_throws ArgumentError TranslationalMultibodyInterface(; initial_velocity_m_s=Inf)
    end

    @testset "2. 감쇠기의 부호와 크기" begin
        # R에 감쇠기 D₁, C에 감쇠기 D₂를 ground로 잇는다. 같은 힘이 지나므로 q = −v D₁ D₂/(D₁ + D₂)다.
        velocity = 2.0
        for (interface, damper) in (
                (RotationalMultibodyInterface(), D -> RotationalDamper(; damping_N_m_s_rad=D)),
                (TranslationalMultibodyInterface(), D -> TranslationalDamper(; damping_N_s_m=D)))
            grounded = PhysicalNetwork()
            add_component!(grounded, "joint", interface, "r", "ground")
            add_component!(grounded, "damper", damper(0.5), "r", "ground")
            result = tight_interface_result(grounded, velocity)
            @test maximum(abs, result.outputs["net"][1, :] .+ 0.5 * velocity) <= 1e-14
            two_sided = PhysicalNetwork()
            add_component!(two_sided, "joint", interface, "r", "c")
            add_component!(two_sided, "first", damper(0.5), "r", "ground")
            add_component!(two_sided, "second", damper(1.5), "c", "ground")
            result = tight_interface_result(two_sided, velocity)
            @test maximum(abs, result.outputs["net"][1, :] .+ 0.375 * velocity) <= 1e-14
        end
    end

    @testset "3. 관성과 질량의 직접 연결" begin
        # 거르지 않으면 dw/dt가 없어 풀 수 없다. 오류는 velocity_filter_s를 알려 준다.
        direct = PhysicalNetwork()
        add_component!(direct, "joint", RotationalMultibodyInterface(), "r", "ground")
        add_component!(direct, "inertia", Inertia(; inertia_kg_m2=0.8), "r")
        message = "dependent states driven by inputs are not supported (input derivatives are unknown); " *
            "set velocity_filter_s on the multibody interface (for example 1e-3 s)"
        @test_throws ArgumentError(message) tight_interface_result(direct, 1.0)

        # 일정한 v에서 v_f = v (1 − exp(−t/τ)), f = −m v exp(−t/τ)/τ다.
        filter_s = 1e-3
        storage = 0.8
        velocity = 1.5
        for (interface, element) in (
                (RotationalMultibodyInterface(; velocity_filter_s=filter_s), Inertia(; inertia_kg_m2=storage)),
                (TranslationalMultibodyInterface(; velocity_filter_s=filter_s), Mass(; mass_kg=storage)))
            network = PhysicalNetwork()
            add_component!(network, "joint", interface, "r", "ground")
            add_component!(network, "storage", element, "r")
            result = tight_interface_result(network, velocity)
            expected = [-storage * velocity * exp(-t / filter_s) / filter_s for t in result.t]
            @test maximum(abs, result.outputs["net"][1, :] .- expected) <= 1e-7 * maximum(abs, expected)
        end

        # 관성의 시작 각속도가 걸러진 각속도의 시작값과 다르면 오류다.
        mismatched = PhysicalNetwork()
        add_component!(mismatched, "joint", RotationalMultibodyInterface(; velocity_filter_s=filter_s), "r", "ground")
        add_component!(mismatched, "inertia", Inertia(; inertia_kg_m2=storage, initial_velocity_rad_s=1.0), "r")
        @test_throws ArgumentError("inconsistent dependent states at t = 0.0") tight_interface_result(mismatched, 1.0)
    end
end
