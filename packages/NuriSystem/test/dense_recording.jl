# 기록 수와 우변 호출 수의 관계 및 사건 전후의 출력 모드를 검증한다.

struct CountingDecayBlock <: Block
    rhs_calls::Base.RefValue{Int}
end

function NuriSystem.n_inputs(::CountingDecayBlock)
    return 0
end

function NuriSystem.n_outputs(::CountingDecayBlock)
    return 1
end

function NuriSystem.n_states(::CountingDecayBlock)
    return 1
end

function NuriSystem.initial_state(::CountingDecayBlock)
    return [1.0]
end

function NuriSystem.has_direct_feedthrough(::CountingDecayBlock)
    return false
end

function NuriSystem.outputs!(y, ::CountingDecayBlock, x, u, t)
    y[1] = x[1]
    return nothing
end

function NuriSystem.derivatives!(dx, block::CountingDecayBlock, x, u, t)
    # dx/dt = −x를 계산할 때마다 이 실행의 호출 수를 센다.
    block.rhs_calls[] += 1
    dx[1] = -x[1]
    return nothing
end

function simulate_counting_decay(method, n_steps)
    rhs_calls = Ref(0)
    system = BlockSystem()
    add_block!(system, "decay", CountingDecayBlock(rhs_calls))
    result = simulate(system, method; t_end=10.0, n_steps)
    return result, rhs_calls[]
end

@testset "밀집 기록 수와 우변 호출 수" begin
    dopri5 = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    bdf = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    # DOPRI5 5차 기록 보간이 기록이 있는 걸음마다 우변을 2번 더 부른다 (050b, 사용자 결정 2026-12-11).
    # 걸음 수가 기록 수와 무관함은 NuriODE의 record_state! 테스트가 확인한다.
    for (method, limit) in ((dopri5, 1.4), (bdf, 1.2))
        sparse_result, sparse_calls = simulate_counting_decay(method, 10)
        dense_result, dense_calls = simulate_counting_decay(method, 10_000)
        @test dense_calls <= limit * sparse_calls
        # x(0) = 1인 감쇠 해 exp(−t)와 모든 기록값을 비교한다.
        for result in (sparse_result, dense_result)
            @test maximum(abs, signal(result, "decay") - exp.(-result.t)) < 1e-6
        end
        println(typeof(method), " 우변 호출 수 (기록 간격 10 → 10000) ", sparse_calls, " → ", dense_calls)
    end
end

@testset "밀집 기록의 Switch 사건 전후 모드" begin
    dopri5 = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    bdf = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    ndf = NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    for method in (dopri5, bdf, ndf)
        for n_steps in (100, 7)
            result = simulate(event_switch_system(), method; t_end=1.0, n_steps)
            @test length(result.events) == 1
            event_s = only(event_times(result, "switch"))
            @test abs(event_s - 0.5) < 1e-12
            println(typeof(method), " 기록 간격 ", n_steps, " 사건 시각 [s] ", event_s)

            # Illinois 법이 반환하는 사건 시각을 기준으로 모드를 고른다.
            values = signal(result, "switch")
            @test all(==(-1.0), values[result.t .< event_s])
            @test all(==(1.0), values[result.t .>= event_s])
            @test abs(last(signal(result, "integral"))) < 1e-10
        end
    end
end

@testset "끝 기록 시각과 같은 Switch 사건" begin
    system = BlockSystem()
    add_block!(system, "upper", Constant(1.0))
    add_block!(system, "lower", Constant(-1.0))
    add_block!(system, "control", Step(1.0, 0.0, 0.5))
    add_block!(system, "switch", Switch(0.5))
    connect!(system, ("upper", 1), ("switch", 1))
    connect!(system, ("control", 1), ("switch", 2))
    connect!(system, ("lower", 1), ("switch", 3))
    # 제어 입력이 끝 시각에서 정확히 임계값에 닿게 한다.
    result = simulate(system, DormandPrince(); t_end=1.0, n_steps=7)
    @test event_times(result, "switch") == [last(result.t)]
    @test signal(result, "switch") == [fill(-1.0, 7); 1.0]
    @test event_signal(result, "switch", "switch") == [-1.0]
end
