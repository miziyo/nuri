# 사건이 있는 시스템의 기본 최대 걸음 t_end/50 (작업 043, 결함 D4)을 검증한다.
# 도우미의 규칙, 040 MD3의 기준해, 032 C6의 `clutch_method` 일치를 확인한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem
using NuriSystem: event_simulation_method
using Test

# 기준해와 시험 모델 fixture는 다른 패키지 시험이 만든 모듈과 이름이 겹치지 않도록
# 이 파일 전용 모듈 안에서 불러온다.
module DefaultMaximumStepFixtures
const REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(REPO, "benchmarks", "modal_dog_clutch_fixtures.jl"))
include(joinpath(REPO, "benchmarks", "clutch_fixtures.jl"))
end

using .DefaultMaximumStepFixtures.ModalDogClutchFixtures
using .DefaultMaximumStepFixtures.ClutchFixtures

# 계단 블록 (사건 하나)이 적분기를 구동하는 시스템이다.
function default_step_event_system()
    system = BlockSystem()
    add_block!(system, "step", Step(0.5, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "x", Integrator(0.0))
    connect!(system, ("step", 1), ("x", 1))
    return system
end

# 계단 블록 뒤에 지연 τ = 0.03 s의 ConstantDelay가 있는 사건 시스템이다.
function default_step_delay_system()
    system = BlockSystem()
    add_block!(system, "step", Step(0.5, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "delay", ConstantDelay(; delay_s=0.03))
    connect!(system, ("step", 1), ("delay", 1))
    return system
end

@testset "043. 사건이 있는 시스템의 기본 최대 걸음" begin
    @testset "1. 도우미의 규칙" begin
        system = default_step_event_system()
        # 사용자 값이 없으면 t_end/50이다 (t_end 4 s이면 0.08 s).
        method = event_simulation_method(system, DormandPrince(), 4.0)
        @test method isa DormandPrince
        @test method.maximum_step_s == 4.0 / 50
        @test method.maximum_step_s ≈ 0.08 atol=1e-15 rtol=0
        method = event_simulation_method(system, BDF(), 4.0)
        @test method isa BDF
        @test method.maximum_step_s == 4.0 / 50
        method = event_simulation_method(system, NDF(), 4.0)
        @test method isa NDF
        @test method.maximum_step_s == 4.0 / 50
        # 정수 종료 시각도 같은 값이다.
        @test event_simulation_method(system, DormandPrince(), 4).maximum_step_s == 4.0 / 50
        # 사용자 값이 있으면 t_end/50을 더하지 않는다 (사용자 값이 t_end/50보다 커도 그대로다).
        method = event_simulation_method(system, BDF(; maximum_step_s=1.0), 4.0)
        @test method.maximum_step_s == 1.0
        method = event_simulation_method(system, NDF(; maximum_step_s=0.01), 4.0)
        @test method.maximum_step_s == 0.01
        # 다른 설정은 그대로다.
        base = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        method = event_simulation_method(system, base, 4.0)
        @test method.relative_tolerance == base.relative_tolerance
        @test method.absolute_tolerance == base.absolute_tolerance
        # 고정 간격 적분법은 바꾸지 않는다.
        @test event_simulation_method(system, RK4(), 4.0) isa RK4
        @test event_simulation_method(system, Euler(), 4.0) isa Euler
        @test event_simulation_method(system, Heun(), 4.0) isa Heun
    end

    @testset "2. 지연 블록의 상한과 합친다" begin
        system = default_step_delay_system()
        # 블록 상한 0.03 s와 t_end/50 중 작은 값이다.
        method = event_simulation_method(system, DormandPrince(), 10.0)
        @test method.maximum_step_s == 0.03
        method = event_simulation_method(system, DormandPrince(), 1.0)
        @test method.maximum_step_s == 1.0 / 50
        @test method.maximum_step_s ≈ 0.02 atol=1e-15 rtol=0
        # 사용자 값이 있으면 min(사용자 값, 블록 상한)이다.
        method = event_simulation_method(system, BDF(; maximum_step_s=0.5), 10.0)
        @test method.maximum_step_s == 0.03
        method = event_simulation_method(system, NDF(; maximum_step_s=0.01), 10.0)
        @test method.maximum_step_s == 0.01
    end

    @testset "3. 040 MD3는 걸음 도우미 없이 사건 6개를 모두 찾는다" begin
        # 고치기 전에는 0.75 s의 떠남을 놓쳐 끝 값이 1.18 틀렸다.
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        result = simulate(build_modal_dog_clutch_system("MD3"), method;
            t_end=modal_dog_clutch_end_s("MD3"), n_steps=MODAL_DOG_CLUTCH_STEPS)
        reference_error = modal_dog_clutch_relative_error(modal_dog_clutch_outputs(result),
            modal_dog_clutch_reference("MD3"))
        @test length(result.events) == 6
        # 040 B1 한계 (DOPRI5 rtol 1e-8 이하).
        @test reference_error <= 6e-10
    end

    @testset "4. 032 C6는 clutch_method 없이도 같은 결과다" begin
        # clutch_method는 C6에 t_end/50을 주므로 기본값과 같은 최대 걸음이다.
        base_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        t_end = clutch_end_s("C6")
        with_helper = simulate(build_clutch_system("C6"), clutch_method("C6", base_method);
            t_end, n_steps=CLUTCH_STEPS)
        by_default = simulate(build_clutch_system("C6"), base_method; t_end, n_steps=CLUTCH_STEPS)
        @test !isempty(by_default.events)
        @test by_default == with_helper
    end
end
