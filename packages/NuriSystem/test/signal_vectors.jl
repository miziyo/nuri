# 열 우선 포트 순서, 상태 공간의 호환성과 V1의 API·CLI 결과를 확인한다.

include(joinpath(PHYSICAL_SIGNAL_REPO, "benchmarks", "vector_fixtures.jl"))
using .VectorFixtures

function check_vector_output(block, u, expected)
    y = zeros(n_outputs(block))
    x = Float64[]
    outputs!(y, block, x, u, 0.0)
    @test y == expected
    @test (@allocated outputs!(y, block, x, u, 0.0)) == 0
    return nothing
end

@testset "028. 벡터 신호" begin
    @testset "1. 포트, 직통, 출력 의존성" begin
        metadata = (
            (Concatenate(; first_size=(2, 1), second_size=(2, 1), columns=true), 4, 4, [[1], [2], [3], [4]]),
            (Concatenate(; first_size=(1, 2), second_size=(1, 2)), 4, 4, [[1], [3], [2], [4]]),
            (DotProduct(; width=3), 6, 1, [[1, 2, 3, 4, 5, 6]]),
            (SumOfElements(; size=(2, 2)), 4, 2, [[1, 2], [3, 4]]),
            (SumOfElements(; size=(2, 2), all=true), 4, 1, [[1, 2, 3, 4]]),
            (Selector(; width=3, indices=[3, 1]), 3, 2, [[3], [1]]),
            (ThreeElementDemux(), 3, 3, [[1], [2], [3]]),
            (VectorNorm(; width=3), 3, 1, [[1, 2, 3]]),
        )
        for (block, input_count, output_count, input_rows) in metadata
            @test n_inputs(block) == input_count
            @test n_outputs(block) == output_count
            @test n_states(block) == 0
            @test n_events(block) == 0
            @test has_direct_feedthrough(block)
            @test output_dependencies(block) == ([Int[] for i in 1:output_count], input_rows)
        end
    end

    @testset "2. 매개변수 오류" begin
        @test_throws ArgumentError Concatenate(; first_size=(2, 1), second_size=(1, 2))
        @test_throws ArgumentError Concatenate(; first_size=(2, 1), second_size=(1, 1), columns=true)
        @test_throws ArgumentError Concatenate(; first_size=(1.0, 1))
        @test_throws ArgumentError Selector(; width=3, indices=[4])
        @test_throws ArgumentError Selector(; width=3, indices=Int[])
        @test_throws ArgumentError Selector(; width=3, indices=[1.5])
        @test_throws ArgumentError DotProduct(; width=0)
        @test_throws ArgumentError VectorNorm(; width=2.0)
        @test_throws ArgumentError SumOfElements(; size=(0, 2))
        @test_throws ArgumentError StateSpace([0.0 1; -4 -0.8], [0.0 0; 1 0.5], [1.0 0], [0.0 0 0])
        @test_throws ArgumentError StateSpace([0.0 1; -4 -0.8], [0.0 0; 1 0.5], [1.0 0], [0.0, 0.0])
    end

    @testset "3. 정적 출력식과 할당" begin
        u = [1.0, 2.0, 3.0, 4.0]
        check_vector_output(Concatenate(; first_size=(2, 1), second_size=(2, 1)), u, u)
        check_vector_output(Concatenate(; first_size=(2, 1), second_size=(2, 1), columns=true), u, u)
        check_vector_output(Concatenate(; first_size=(1, 2), second_size=(1, 2)), u, [1.0, 3.0, 2.0, 4.0])
        check_vector_output(SumOfElements(; size=(2, 2)), u, [3.0, 7.0])
        check_vector_output(SumOfElements(; size=(2, 2), all=true), u, [10.0])
        check_vector_output(SumOfElements(; size=(1, 3)), [1.0, 2.0, 3.0], [6.0])
        check_vector_output(Selector(; width=3, indices=[3, 1, 3]), [1.0, 2.0, 3.0], [3.0, 1.0, 3.0])
        check_vector_output(ThreeElementDemux(), [1.0, 2.0, 3.0], [1.0, 2.0, 3.0])
        check_vector_output(DotProduct(), collect(1.0:6.0), [32.0])
        check_vector_output(VectorNorm(; width=2), [3.0, 4.0], [5.0])
    end

    @testset "4. 상태 공간의 단일 입출력 호환성과 행렬 연산" begin
        fixture = signal_fixture("P2")
        matrix_system = fixture.build()
        state_space_index = findfirst(==("o4"), matrix_system.names)
        matrix_system.blocks[state_space_index] = StateSpace(
            [0.0 1.0; -4.0 -0.8], reshape([0.0, 1.0], 2, 1), [1.0 0.0], fill(0.5, 1, 1);
            E=[1.0 0.0; 0.0 2.0], x0=[0.1, -0.2])
        method = physical_signal_method()
        expected = simulate(fixture.build(), method; t_end=fixture.stop_s, n_steps=100)
        actual = simulate(matrix_system, method; t_end=fixture.stop_s, n_steps=100)
        @test actual == expected

        # E의 대각 원소로 두 미분식을 나누고, D의 두 열을 모두 출력에 더한다.
        block = StateSpace([4 2; 6 8], [2 4; 8 12], [1 2; -1 3], [0 2; 3 4]; E=[2 0; 0 4])
        @test n_inputs(block) == 2
        @test n_outputs(block) == 2
        @test has_direct_feedthrough(block)
        x = [1.0, 2.0]
        u = [3.0, 4.0]
        y = zeros(2)
        dx = zeros(2)
        outputs!(y, block, x, u, 0.0)
        derivatives!(dx, block, x, u, 0.0)
        @test y == [13.0, 30.0]
        @test dx == [15.0, 23.5]
    end

    @testset "5. V1 기준해" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(build_v1(), method; t_end=V1_STOP_S, n_steps=V1_STEPS)
        @test vector_relative_error(v1_outputs(result), vector_reference().outputs) <= 4e-9
    end

    @testset "6. CLI와 API 결과 비교" begin
        path = joinpath(PHYSICAL_SIGNAL_REPO, "examples", "system", "ps_vector_signals.toml")
        case = load_case(path)
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        expected = simulate(build_v1(), method; t_end=V1_STOP_S, n_steps=V1_STEPS)
        @test run_case(case) == expected
        cli = joinpath(PHYSICAL_SIGNAL_REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$PHYSICAL_SIGNAL_REPO $cli run $path`
        @test read(command, String) == "Case: ps_vector_signals (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            path = joinpath(directory, "vector_signal.toml")
            cases = (
                ("concatenate", ("first_size"=>[2, 1], "second_size"=>[2, 1], "catColumns"=>true),
                    Concatenate(; first_size=(2, 1), second_size=(2, 1), columns=true), (1, 2, 3, 4)),
                ("dot_product", ("width"=>2,), DotProduct(; width=2), (1, 2, 3, 4)),
                ("sum_of_elements", ("size"=>[2, 2], "sumAll"=>true),
                    SumOfElements(; size=(2, 2), all=true), (1, 2, 3, 4)),
                ("selector", ("width"=>3, "ix"=>[3, 1, 3]),
                    Selector(; width=3, indices=[3, 1, 3]), (1, 2, 3)),
                ("three_element_demux", (), ThreeElementDemux(), (1, 2, 3)),
                ("vector_norm", ("width"=>2,), VectorNorm(; width=2), (3, 4)),
                ("state_space", ("A"=>[[0, 1], [-4, -0.8]], "B"=>[[0, 0], [1, 0.5]],
                        "C"=>[[1, 0], [0, 1], [1, 1]], "D"=>[[0, 0], [0, 0], [0.2, 0]],
                        "E"=>[[1, 0], [0, 2]], "x0"=>[0.1, -0.2]),
                    StateSpace([0 1; -4 -0.8], [0 0; 1 0.5], [1 0; 0 1; 1 1], [0 0; 0 0; 0.2 0];
                        E=[1 0; 0 2], x0=[0.1, -0.2]), (1.0, 2.0)),
                ("state_space", ("A"=>[[-1]], "B"=>2, "C"=>3, "D"=>0.25),
                    StateSpace(fill(-1, 1, 1), [2], [3], 0.25), (1.0,)),
            )
            for (kind, parameters, block, inputs) in cases
                @testset "$kind" begin
                    check_physical_signal_case(path, kind, parameters, block, inputs)
                end
            end
        end
    end
end
