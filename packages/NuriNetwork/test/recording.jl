# 기록 개수의 영향, 회로망 캐시 복원, 엄격한 허용치에서의 정확도를 검사한다.

@testset "SY1 기록 개수와 최종 출력" begin
    for (linear_solver, method_type) in ((:dense, BDF), (:dense, NDF), (:dense, DormandPrince), (:sparse, BDF))
        @testset "$linear_solver $method_type" begin
            method = method_type(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
            few = simulate(build_synchronizer_system("SY1"; linear_solver), method; t_end=1.1, n_steps=11)
            many = simulate(build_synchronizer_system("SY1"; linear_solver), method; t_end=1.1, n_steps=1100)
            @test few.outputs["net"][:, end] == many.outputs["net"][:, end]
        end
    end
end

function recording_cache_values(work)
    return (copy(work.z), work.cached, work.cache_time_s,
        copy(work.cache_x), copy(work.cache_u), copy(work.cache_modes))
end

function set_recording_cache_values!(work, value, cached)
    fill!(work.z, value)
    work.cached = cached
    work.cache_time_s = value + 0.25
    fill!(work.cache_x, value + 0.5)
    fill!(work.cache_u, value + 0.75)
    fill!(work.cache_modes, value + 1)
    return nothing
end

function check_recording_state(work, dense=nothing)
    set_recording_cache_values!(work, 2, true)
    if dense !== nothing
        set_recording_cache_values!(dense, 3, true)
    end
    expected = recording_cache_values(work)
    expected_dense = isnothing(dense) ? nothing : recording_cache_values(dense)
    save_recording_state!(work)
    set_recording_cache_values!(work, -2, false)
    if dense !== nothing
        set_recording_cache_values!(dense, -3, false)
    end
    restore_recording_state!(work)
    @test recording_cache_values(work) == expected
    if dense !== nothing
        @test recording_cache_values(dense) == expected_dense
    end
    @test (@allocated save_recording_state!(work)) == 0
    @test (@allocated restore_recording_state!(work)) == 0
    return nothing
end

@testset "회로망 기록 상태 복원과 할당" begin
    dense_system = build_synchronizer_system("SY1"; linear_solver=:dense)
    sparse_system = build_synchronizer_system("SY1"; linear_solver=:sparse)
    dense = NuriSystem.simulation_internal_state(dense_system.blocks[1])
    sparse = NuriSystem.simulation_internal_state(sparse_system.blocks[1])
    check_recording_state(dense)
    check_recording_state(sparse)

    # 종속 상태를 조밀 경로에 맡길 때 두 작업 공간은 같은 z를 쓴다.
    dense.z = sparse.z
    sparse.dense = dense
    check_recording_state(sparse, dense)
end

@testset "SY2·DS2 BDF·NDF 반올림 회귀" begin
    for (name, method_type, limit) in (("DS2", BDF, 4e-10), ("DS2", NDF, 5e-10),
            ("SY2", BDF, 2e-9), ("SY2", NDF, 4e-9))
        @testset "$name $method_type" begin
            method = method_type(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
            result = simulate(build_synchronizer_system(name), method;
                t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
            reference = synchronizer_reference(name)
            outputs = synchronizer_outputs(result, name)
            @test synchronizer_relative_error(outputs, reference) <= limit
        end
    end
end

@testset "SY1 첫 사건 전 각속도 정확도" begin
    system = build_synchronizer_system("SY1")
    reference_method = DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16)
    reference = simulate(system, reference_method; t_end=0.03, n_steps=30).outputs["net"]
    for method_type in (BDF, NDF), rtol in (1e-10, 1e-11, 1e-12, 1e-13)
        @testset "$method_type rtol=$rtol" begin
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            outputs = simulate(system, method; t_end=0.03, n_steps=30).outputs["net"]
            for row in (1, 3)
                expected = reference[row, :]
                error = maximum(abs, outputs[row, :] - expected)
                @test error / max(maximum(abs, expected), 1.0) <= 9e-14
            end
        end
    end
end

@testset "미분 회로의 출력 (작은 직렬 저항)" begin
    # 이상 연산 증폭기의 미분 회로: v_out = −R C du/dt. R C = 1/(2π 1000)이라 출력은 −cos(2π 1000 t)다.
    # 커패시터의 직렬 저항이 1e-6 Ω이라 상태의 오차가 출력에서 1e10배로 커진다. 출력은 기록 상태가 방정식에 맞아야 맞는다.
    frequency_rad_s = 2π * 1e3
    for linear_solver in (:dense, :sparse), method_type in (BDF, NDF)
        network = PhysicalNetwork()
        add_component!(network, "source", ControlledVoltageSource(), "input", "ground")
        add_component!(network, "C", Capacitor(; capacitance_F=1 / (1e4 * frequency_rad_s), series_resistance_Ohm=1e-6), "input", "minus")
        add_component!(network, "R", Resistor(1e4), "minus", "output")
        add_component!(network, "amplifier", OpAmp(), "ground", "minus", "output")
        add_component!(network, "sensor", VoltageSensor(), "output", "ground")
        system = BlockSystem()
        add_block!(system, "input", SineWave(; amplitude=1.0, bias=0.0, frequency_Hz=1e3, phase_rad=0.0))
        add_block!(system, "net", NetworkBlock(network; linear_solver))
        connect!(system, ("input", 1), ("net", 1))
        result = simulate(system, method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-8); t_end=2e-3, n_steps=200)
        # 처음 상태는 입력의 기울기와 맞지 않는다. 첫 기록 시각은 직렬 저항의 시간 상수 (1.6e-14 s)보다 훨씬 뒤다.
        error = maximum(abs, result.outputs["net"][1, 2:end] + cos.(frequency_rad_s .* result.t[2:end]))
        @test error < 2e-6
        println("미분 회로 ", linear_solver, " ", method_type, " 출력의 최대 오차 [V] ", error)
    end
end
