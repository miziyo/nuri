# 강결합 성분, 찢기 변수와 루프 풀이의 성공·실패 경로를 검증한다.

struct DiscontinuousLoopBlock <: Block end

function NuriSystem.n_inputs(::DiscontinuousLoopBlock)
    return 1
end

function NuriSystem.n_outputs(::DiscontinuousLoopBlock)
    return 1
end

function NuriSystem.has_direct_feedthrough(::DiscontinuousLoopBlock)
    return true
end

function NuriSystem.outputs!(y, ::DiscontinuousLoopBlock, x, u, t)
    if u[1] < 0
        y[1] = 1.0
    else
        y[1] = -1.0
    end
    return nothing
end

struct LoopInputProbe <: Block
    trials::Vector{Float64}
end

function NuriSystem.n_inputs(::LoopInputProbe)
    return 1
end

function NuriSystem.n_outputs(::LoopInputProbe)
    return 1
end

function NuriSystem.has_direct_feedthrough(::LoopInputProbe)
    return true
end

function NuriSystem.outputs!(y, block::LoopInputProbe, x, u, t)
    push!(block.trials, u[1])
    y[1] = 0.5 * u[1] + 1.0
    return nothing
end

function test_quadratic_loop_system()
    system = BlockSystem()
    add_block!(system, "c", Constant(6.0))
    add_block!(system, "x", Sum([1, -1]))
    add_block!(system, "square", Product(2))
    connect!(system, ("c", 1), ("x", 1))
    connect!(system, ("x", 1), ("square", 1))
    connect!(system, ("x", 1), ("square", 2))
    connect!(system, ("square", 1), ("x", 2))
    return system
end

@testset "직접 전달 의존 그래프의 평가 묶음" begin
    chain = BlockSystem()
    add_block!(chain, "downstream", Gain(2.0))
    add_block!(chain, "middle", Gain(3.0))
    add_block!(chain, "source", Constant(1.0))
    @test_throws ArgumentError("unconnected input downstream:1") evaluation_groups(chain)
    connect!(chain, ("middle", 1), ("downstream", 1))
    connect!(chain, ("source", 1), ("middle", 1))
    @test evaluation_groups(chain) == [[3], [2], [1]]

    # 입력 번호와 원천 블록 번호의 순서가 다를 때도 입력 번호순으로 방문한다.
    branch = BlockSystem()
    add_block!(branch, "sum", Sum([1, 1]))
    add_block!(branch, "second_source", Constant(2.0))
    add_block!(branch, "first_source", Constant(1.0))
    connect!(branch, ("second_source", 1), ("sum", 2))
    connect!(branch, ("first_source", 1), ("sum", 1))
    @test evaluation_groups(branch) == [[3], [2], [1]]

    # 하류와 나중에 등록한 루프 블록을 먼저 방문해도 묶음 안은 번호순이다.
    loop_system = BlockSystem()
    add_block!(loop_system, "downstream", Gain(2.0))
    add_block!(loop_system, "square", Product(2))
    add_block!(loop_system, "x", Sum([1, -1]))
    add_block!(loop_system, "c", Constant(6.0))
    connect!(loop_system, ("x", 1), ("downstream", 1))
    connect!(loop_system, ("c", 1), ("x", 1))
    connect!(loop_system, ("x", 1), ("square", 2))
    connect!(loop_system, ("x", 1), ("square", 1))
    connect!(loop_system, ("square", 1), ("x", 2))
    groups = evaluation_groups(loop_system)
    @test groups == [[4], [2, 3], [1]]
    @test NuriSystem.is_algebraic_loop(loop_system, groups[2])
    loop = NuriSystem.AlgebraicLoop(loop_system, groups[2])
    @test loop.tearing_inputs == [(2, 1), (2, 2), (3, 2)]

    self_loop = BlockSystem()
    add_block!(self_loop, "gain", Gain(2.0))
    connect!(self_loop, ("gain", 1), ("gain", 1))
    @test evaluation_groups(self_loop) == [[1]]
    @test NuriSystem.is_algebraic_loop(self_loop, [1])

    state_feedback = BlockSystem()
    add_block!(state_feedback, "gain", Gain(2.0))
    add_block!(state_feedback, "state", Integrator(1.0))
    connect!(state_feedback, ("state", 1), ("gain", 1))
    connect!(state_feedback, ("gain", 1), ("state", 1))
    groups = evaluation_groups(state_feedback)
    @test groups == [[2], [1]]
    @test !any(group -> NuriSystem.is_algebraic_loop(state_feedback, group), groups)
end

@testset "대수 루프의 풀이와 오류 전달" begin
    singular = BlockSystem()
    add_block!(singular, "sum", Sum([1]))
    add_block!(singular, "gain", Gain(1.0))
    connect!(singular, ("sum", 1), ("gain", 1))
    connect!(singular, ("gain", 1), ("sum", 1))
    singular_error = ArgumentError("algebraic loop sum, gain: singular matrix at pivot column 2")
    @test_throws singular_error simulate(singular, RK4(); t_end=1.0, n_steps=1)

    discontinuous = BlockSystem()
    add_block!(discontinuous, "switch", DiscontinuousLoopBlock())
    connect!(discontinuous, ("switch", 1), ("switch", 1))
    # 0에서 왼쪽으로 이동하는 모든 시험점에서 출력의 부호가 바뀌어 잔차가 줄지 않는다.
    convergence_error = ConvergenceError("algebraic loop switch: Newton line search failed after 40 halvings")
    @test_throws convergence_error simulate(discontinuous, RK4(); t_end=1.0, n_steps=1)

    nonfinite = BlockSystem()
    add_block!(nonfinite, "gain", Gain(Inf))
    connect!(nonfinite, ("gain", 1), ("gain", 1))
    nonfinite_error = ArgumentError("algebraic loop gain: initial residual is not finite")
    @test_throws nonfinite_error simulate(nonfinite, RK4(); t_end=1.0, n_steps=1)

    probe = LoopInputProbe(Float64[])
    self_loop = BlockSystem()
    add_block!(self_loop, "probe", probe)
    connect!(self_loop, ("probe", 1), ("probe", 1))
    result = simulate(self_loop, Euler(); t_end=1.0, n_steps=1)
    # 두 기록 시각과 Euler 기울기 계산에서 각각 0으로 시작해 z = 0.5z + 1을 푼다.
    @test count(iszero, probe.trials) == 3
    @test probe.trials[end] == 2.0
    @test signal(result, "probe") == [2.0, 2.0]

    system = test_quadratic_loop_system()
    first = simulate(system, RK4(); t_end=1.0, n_steps=1)
    second = simulate(system, RK4(); t_end=1.0, n_steps=1)
    @test first == second
end

@testset "곱 블록과 대수 루프 케이스" begin
    check_signal_equation(Product(3), Float64[], [-2.0, 3.0, 4.0], 0.0, -24.0, true)
    check_signal_equation(Product(1), Float64[], [-2.0], 0.0, -2.0, true)
    @test_throws ArgumentError Product(0)
    @test_throws ArgumentError Product(-2)
    @test_throws ArgumentError Product(2.5)
    @test_throws ArgumentError Product(2.0)
    @test_throws ArgumentError Product(true)

    root = normpath(joinpath(@__DIR__, "../../.."))
    case = load_case(joinpath(root, "examples", "system", "algebraic_loop.toml"))
    api_result = simulate(test_quadratic_loop_system(), RK4(); t_end=1.0, n_steps=1)
    @test run_case(case) == api_result
    params = deepcopy(case.params)
    delete!(params["block"][3], "inputs")
    missing_inputs = Case("missing_inputs", "system", params)
    @test_throws ArgumentError("block square missing key inputs") run_case(missing_inputs)
end
