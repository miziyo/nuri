# RC 격자의 닫힌 해 정확도, BLT 종류, 의존 구조, 준비 시간을 검사한다.
module SparseNetworkBenchmark

using NuriCore: BandedLUFactorization
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include("sparse_network_fixtures.jl")
using .SparseNetworkFixtures
include("system_speed_models.jl")

const GRID_SIZES = (10, 30, 50, 100)
const TOLERANCES = (1e-4, 1e-6, 1e-8)

function grid_solution(system, tolerance)
    method = BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
    return simulate(system, method; t_end=0.1, n_steps=1)
end

function check_grid_accuracy()
    for n in GRID_SIZES
        circuit = rc_grid_system(n)
        heat = heat_grid_system(n)
        for tolerance in TOLERANCES
            circuit_scd = rc_grid_scd(grid_solution(circuit, tolerance), n)
            heat_scd = heat_grid_scd(grid_solution(heat, tolerance), n)
            # 022 B1의 기준은 013 열 격자의 닫힌 해 점수다. 두 점수 차이 한계는 0.02다.
            difference = abs(circuit_scd - heat_scd)
            @printf("SPARSE_NETWORK B1 n=%d r=0 rtol=%.0e scd=%.4f heat_scd=%.4f difference=%.4g\n",
                n, tolerance, circuit_scd, heat_scd, difference)
            @test difference <= 0.02
        end
    end
end

function check_large_block()
    n = 10
    series_resistance_Ohm = 1e-3
    circuit = rc_grid_system(n; series_resistance_Ohm)
    rhs, x = NuriSystem.prepare_simulation(circuit)
    rhs(similar(x), x, 0.0)
    work = only(rhs.internal_states)
    factorization = work.factorization
    largest = argmax(length(block.columns) for block in factorization.coupled_blocks)
    @test length(factorization.coupled_blocks[largest].columns) == maximum(length, factorization.blocks)
    @test factorization.coupled_blocks[largest].factorization isa BandedLUFactorization

    # 022 B2 한계는 부록의 RC 닫힌 해 시제품 점수에서 0.1을 뺀 값이다.
    for (tolerance, minimum_scd) in zip(TOLERANCES, (4.98, 4.60, 6.29))
        scd = rc_grid_scd(grid_solution(circuit, tolerance), n; series_resistance_Ohm)
        @printf("SPARSE_NETWORK B2 n=%d r=%.0e rtol=%.0e scd=%.4f largest=%d\n",
            n, series_resistance_Ohm, tolerance, scd, maximum(length, factorization.blocks))
        @test scd >= minimum_scd
    end
end

function prepare_large_grid()
    system = rc_grid_system(100)
    return NuriSystem.prepare_simulation(system)
end

function alternating_grid_times(circuit, heat, tolerance)
    grid_solution(circuit, tolerance)
    grid_solution(heat, tolerance)
    circuit_samples_s = zeros(7)
    heat_samples_s = zeros(7)
    for i in eachindex(circuit_samples_s)
        if isodd(i)
            circuit_samples_s[i] = @elapsed grid_solution(circuit, tolerance)
            heat_samples_s[i] = @elapsed grid_solution(heat, tolerance)
        else
            heat_samples_s[i] = @elapsed grid_solution(heat, tolerance)
            circuit_samples_s[i] = @elapsed grid_solution(circuit, tolerance)
        end
    end
    # 처음 두 번을 버리고 각 모델의 남은 다섯 번에서 중앙값을 구한다.
    circuit_s = sort!(circuit_samples_s[3:end])[3]
    heat_s = sort!(heat_samples_s[3:end])[3]
    return circuit_s, heat_s
end

function measure_grid_timing()
    for n in GRID_SIZES
        circuit = rc_grid_system(n)
        heat = heat_grid_system(n)
        for tolerance in TOLERANCES
            circuit_s, heat_s = alternating_grid_times(circuit, heat, tolerance)
            @printf("SPARSE_NETWORK T1 n=%d r=0 rtol=%.0e rc_s=%.7f heat_s=%.7f ratio=%.4f\n",
                n, tolerance, circuit_s, heat_s, circuit_s / heat_s)
            flush(stdout)
        end
    end
end

function check_sparse_network_benchmarks()
    @testset "022 희소 회로망 B1~B4" begin
        @testset "B1" begin
            check_grid_accuracy()
        end
        @testset "B2" begin
            check_large_block()
        end
        @testset "B3" begin
            block = only(rc_grid_system(5).blocks)
            state_rows, _ = NuriSystem.derivative_dependencies(block)
            entries = sum(length, state_rows)
            # 013과 022에서 5×5의 5점 차분 구조는 대각 25개와 이웃 방향 80개를 갖는다.
            @printf("SPARSE_NETWORK B3 n=5 r=0 rtol=- entries=%d\n", entries)
            @test entries == 105
        end
        @testset "B4" begin
            prepare_large_grid()
            elapsed_s = @elapsed prepare_large_grid()
            # 022 B4는 10,000절점의 두 번째 준비 시간에 상한 1 s를 둔다.
            @printf("SPARSE_NETWORK B4 n=100 r=0 rtol=- build_s=%.6f\n", elapsed_s)
            @test elapsed_s <= 1.0
        end
    end
end

if abspath(PROGRAM_FILE) == (@__FILE__) && ARGS == ["--timing"]
    measure_grid_timing()
else
    check_sparse_network_benchmarks()
end

end
