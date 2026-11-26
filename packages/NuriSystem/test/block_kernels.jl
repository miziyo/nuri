# 타입별 묶음, 평가 순서, 상태 공유와 할당을 검증한다.

function load_block_kernel_case(name)
    path = joinpath(@__DIR__, "..", "..", "..", "examples", "system", "$name.toml")
    return NuriSystem.system_from_case(load_case(path))
end

function kernel_at_step(rhs, step)
    group_number, position = step
    return rhs.kernel_groups[group_number][position]
end

function block_kernel_feedback_system()
    # 미리 컴파일 작업과 같은 dx/dt = 2 - x 시스템을 만든다.
    system = BlockSystem()
    add_block!(system, "source", Constant(1.0))
    add_block!(system, "gain", Gain(2.0))
    add_block!(system, "state", Integrator(0.0))
    add_block!(system, "sum", Sum([1, -1]))
    connect!(system, ("source", 1), ("gain", 1))
    connect!(system, ("gain", 1), ("sum", 1))
    connect!(system, ("state", 1), ("sum", 2))
    connect!(system, ("sum", 1), ("state", 1))
    return system
end

function block_kernel_allocations(rhs, x)
    dx = similar(x)
    # 함수 안에서 각 경로를 한 번 실행한 뒤 두 번째 호출을 잰다.
    rhs(dx, x, 0.0)
    rhs_bytes = @allocated rhs(dx, x, 0.0)
    NuriSystem.evaluate_all_outputs!(rhs, x, 0.0)
    output_bytes = @allocated NuriSystem.evaluate_all_outputs!(rhs, x, 0.0)
    return rhs_bytes, output_bytes
end

@testset "블록 커널의 종류와 평가 순서" begin
    rhs, _ = NuriSystem.prepare_simulation(load_block_kernel_case("bouncing_ball_contact"))
    @test length(rhs.kernel_groups) == 9
    @test sum(length, rhs.kernel_groups) == 20
    @test all(group -> isconcretetype(eltype(group)), rhs.kernel_groups)

    # 출력은 연결의 평가 순서, 미분은 상태 구간이 있는 블록의 번호 순서와 비교한다.
    @test [kernel_at_step(rhs, step).index for step in rhs.all_steps] == rhs.groups
    @test [kernel_at_step(rhs, step).index for step in rhs.rhs_steps] == rhs.rhs_groups
    state_blocks = findall(range -> !isempty(range), rhs.ranges)
    @test [kernel_at_step(rhs, step).index for step in rhs.derivative_steps] == state_blocks
end

@testset "대수 루프 커널" begin
    rhs, _ = NuriSystem.prepare_simulation(load_block_kernel_case("algebraic_loop"))
    # 전체 출력 순서가 참조하는 루프 묶음에서 루프마다 원소 하나를 확인한다.
    loop_group = only(filter(group -> eltype(group) === NuriSystem.LoopKernel, rhs.kernel_groups))
    loops = filter(group -> group isa NuriSystem.AlgebraicLoop, rhs.groups)
    @test length(loop_group) == length(loops)
    output_kernels = [kernel_at_step(rhs, step) for step in rhs.all_steps]
    loop_kernels = filter(kernel -> kernel isa NuriSystem.LoopKernel, output_kernels)
    @test [kernel.loop for kernel in loop_kernels] == loops
end

@testset "블록 커널의 상태와 작업 공간 공유" begin
    contact = load_block_kernel_case("bouncing_ball_contact")
    cosimulation = build_test_cosimulation_accumulator()
    for system in (contact, cosimulation)
        rhs, _ = NuriSystem.prepare_simulation(system)
        # 이벤트와 연동 해석이 갱신하는 객체를 커널도 그대로 읽어야 한다.
        for group in rhs.kernel_groups
            for kernel in group
                i = kernel.index
                @test kernel.internal_state === rhs.internal_states[i]
                @test kernel.workspace === rhs.workspaces[i]
            end
        end
    end
end

@testset "블록 커널의 우변과 출력 할당" begin
    systems = (
        ("되먹임 적분기", block_kernel_feedback_system()),
        ("순간 충돌", load_block_kernel_case("bouncing_ball")),
        ("연속 접촉", load_block_kernel_case("bouncing_ball_contact")),
        ("온도 조절기", load_block_kernel_case("thermostat")),
        ("건물 10방", speed_test_building(10)),
    )
    for (name, system) in systems
        @testset "$name" begin
            rhs, x = NuriSystem.prepare_simulation(system)
            rhs_bytes, output_bytes = block_kernel_allocations(rhs, x)
            @test rhs_bytes == 0
            @test output_bytes == 0
        end
    end
end

@testset "Sum 블록의 덧셈 순서" begin
    for n in 1:15
        # 크기와 부호가 다른 항을 사용해 이전 합과 비트 단위로 비교한다.
        u = [(-1)^i * 10.0^(i - 8) + 0.1 * i for i in 1:n]
        signs = [i % 3 == 0 ? -1 : 1 for i in 1:n]
        y = zeros(1)
        outputs!(y, Sum(signs), Float64[], u, 0.0)
        @test y[1] === sum(signs .* u)
    end

    # 긴 입력은 왼쪽부터 한 항씩 누적한 참조값과 비교한다.
    n = 20
    u = [(-1)^i * 10.0^(i - 8) + 0.1 * i for i in 1:n]
    signs = [i % 3 == 0 ? -1 : 1 for i in 1:n]
    expected = 0.0
    for i in eachindex(signs)
        expected += signs[i] * u[i]
    end
    y = zeros(1)
    outputs!(y, Sum(signs), Float64[], u, 0.0)
    @test y[1] === expected
end

@testset "범위를 벗어난 커널 묶음 번호" begin
    rhs, x = NuriSystem.prepare_simulation(block_kernel_feedback_system())
    invalid_group_number = length(rhs.kernel_groups) + 1
    @test_throws ArgumentError("kernel group number out of range") NuriSystem.run_in_group!(
        NuriSystem.kernel_output!, rhs.kernel_groups, invalid_group_number, 1, rhs, x, 0.0, nothing)
end
