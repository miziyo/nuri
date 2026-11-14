# 독립 상태, Jacobi 입력 복사와 RK 중간 단계의 영차 유지를 검증한다.

struct TestCoSimulationAccumulator <: CoSimulationBlock end

mutable struct TestCoSimulationState
    x::Float64
end

NuriSystem.n_inputs(::TestCoSimulationAccumulator) = 1
NuriSystem.n_outputs(::TestCoSimulationAccumulator) = 1
NuriSystem.initial_cosimulation_state(::TestCoSimulationAccumulator) = TestCoSimulationState(1.0)

function NuriSystem.cosimulation_outputs!(y, block::TestCoSimulationAccumulator, state)
    y[1] = state.x
    return nothing
end

function NuriSystem.cosimulation_step!(state, block::TestCoSimulationAccumulator, u, t, dt)
    state.x += dt * u[1]
    return nothing
end

function build_test_cosimulation_accumulator()
    system = BlockSystem()
    add_block!(system, "field", TestCoSimulationAccumulator())
    add_block!(system, "source", Constant(2.0))
    connect!(system, ("source", 1), ("field", 1))
    return system
end

@testset "연동 해석 통신과 상태 수명" begin
    block = TestCoSimulationAccumulator()
    @test n_states(block) == 0
    @test !has_direct_feedthrough(block)
    @test initial_cosimulation_state(block) !== initial_cosimulation_state(block)
    # 상수 입력에서 x(t) = 1 + 2t이며 마지막 시각에는 추가 전진이 없다.
    system = build_test_cosimulation_accumulator()
    for method in (Euler(), Heun(), RK4())
        result = simulate(system, method; t_end=1.0, n_steps=10)
        @test maximum(abs.(signal(result, "field") - (1 .+ 2 .* result.t))) < 1e-12
        @test simulate(system, method; t_end=1.0, n_steps=10) == result
    end

    # 상태 출력이 피드백의 대수 루프를 끊고 x_next = (1-H)x가 된다.
    feedback = BlockSystem()
    add_block!(feedback, "field", block)
    add_block!(feedback, "negative", Gain(-1.0))
    connect!(feedback, ("field", 1), ("negative", 1))
    connect!(feedback, ("negative", 1), ("field", 1))
    result = simulate(feedback, RK4(); t_end=1.0, n_steps=10)
    expected = [(1 - 0.1)^n for n in 0:10]
    @test maximum(abs.((signal(result, "field") - expected) ./ expected)) < 1e-12

    # 중앙 적분기는 각 매크로 단계의 시작 출력만 적분해야 한다.
    add_block!(system, "integral", Integrator(0.0))
    connect!(system, ("field", 1), ("integral", 1))
    result = simulate(system, RK4(); t_end=1.0, n_steps=10)
    expected_integral = [0.0; cumsum(0.1 .* signal(result, "field")[1:end-1])]
    @test maximum(abs.(signal(result, "integral") - expected_integral)) < 1e-12
    @test simulate(system, RK4(); t_end=1.0, n_steps=10) == result

    # 먼저 전진한 블록의 새 출력이 다른 연동 블록의 입력에 섞이면 안 된다.
    pair = BlockSystem()
    add_block!(pair, "first", block)
    add_block!(pair, "second", block)
    connect!(pair, ("first", 1), ("second", 1))
    connect!(pair, ("second", 1), ("first", 1))
    result = simulate(pair, RK4(); t_end=1.0, n_steps=10)
    @test signal(result, "first") == signal(result, "second")
    @test maximum(abs.(signal(result, "first") - [1.1^n for n in 0:10])) < 1e-12
end
