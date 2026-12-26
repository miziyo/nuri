# 야코비안을 차분하는 동안 대수식을 기준점에서 선형으로 바꾸어 푸는 경로를 검증한다.

@testset "압력 차가 아주 작은 두 체적의 야코비안" begin
    # 두 체적의 압력 차 1e-4 Pa는 차분의 간격 (약 1.5e-3 Pa)보다 작다. 비선형 식을 다시 풀면 흐름의 방향이 뒤집힌다.
    function two_chambers(solver)
        network = PhysicalNetwork()
        for name in ("a", "b")
            add_component!(network, "chamber_$name", ConstantVolumeChamberG(port_count=1), name, "wall_$name")
            add_component!(network, "wall_$name", PerfectInsulator(), "wall_$name")
        end
        add_component!(network, "valve", LocalRestrictionG(restriction_type=:fixed), "a", "b")
        return NetworkBlock(network; linear_solver=solver)
    end
    for solver in (:dense, :sparse)
        block = two_chambers(solver)
        N = NuriSystem.n_states(block)
        x = NuriSystem.initial_state(block)
        pressure = argmax(x)
        x[pressure] += 1e-4
        work = NuriSystem.simulation_internal_state(block)
        evaluate(state) = (dx = zeros(N); NuriSystem.simulation_derivatives!(dx, block, state, Float64[], 0.0, work, nothing); dx)
        base = evaluate(x)
        z = copy(work.z)
        shifted(step) = [i == pressure ? x[i] + step : x[i] for i in 1:N]
        # 방향이 뒤집히지 않는 아주 작은 간격의 차분이 기준이다.
        step = 2e-5
        slope = (evaluate(shifted(step)) .- evaluate(shifted(-step))) ./ (2 * step)
        evaluate(x)
        NuriSystem.start_block_linearization!(work, block)
        @test work.linearization.active
        @test evaluate(x) ≈ base rtol = 1e-9
        wide = 1.5e-3
        linearized = (evaluate(shifted(wide)) .- base) ./ wide
        @test linearized ≈ slope rtol = 1e-3
        NuriSystem.finish_block_linearization!(work)
        @test !work.linearization.active
        @test work.z ≈ z rtol = 1e-9
        @test evaluate(x) ≈ base rtol = 1e-9

        # 보정량이 부품의 한도 (온도 25 K)를 넘으면 변화를 줄여 구하고 되돌린다. 기울기는 줄인 만큼 옮긴 점과 같다.
        # 물·습공기 열교환기의 멈춘 시작에서는 온도가 4,452 K 움직여 물성을 계산하지 못했다.
        heated(change) = [i == pressure + 1 ? x[i] + change : x[i] for i in 1:N]
        evaluate(x)
        NuriSystem.start_block_linearization!(work, block)
        far_change = evaluate(heated(60.0)) .- base
        ratio = work.linearization.ratio
        @test 0.0 < ratio < 1.0
        near_change = evaluate(heated(60.0 * ratio * (1.0 - 1e-12))) .- base
        @test work.linearization.ratio == 1.0
        @test far_change .* ratio ≈ near_change rtol = 1e-9
        NuriSystem.finish_block_linearization!(work)
        @test work.linearization.ratio == 1.0
        @test evaluate(x) ≈ base rtol = 1e-9
    end
end
