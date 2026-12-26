# 013 명세의 정확도, 야코비안 구조, 제자리 우변 할당량을 검증한다.

using NuriHeat
using NuriNetwork
using NuriODE: BDF
using Random: MersenneTwister, randn
using SparseArrays: nnz

include("system_speed_models.jl")
include(joinpath(@__DIR__, "..", "packages", "NuriSystem", "test", "system_speed_fixtures.jl"))

function system_speed_reference_scores(path)
    scores = Dict{Tuple{String, Int, Int}, Float64}()
    # 출처는 MATLAB R2026a, Simscape의 daessc와 ode15s 순수 실행 기록이다.
    for line in Iterators.drop(eachline(path), 1)
        fields = split(line, ',')
        solver = fields[3]
        if solver != "daessc" && solver != "ode15s"
            continue
        end
        # 허용 오차는 10의 정수 거듭제곱이다. CSV와 계산의 반올림 차이는 지수로 피한다.
        tolerance_exponent = round(Int, log10(parse(Float64, fields[4])))
        key = (String(fields[1]), parse(Int, fields[2]), tolerance_exponent)
        score = parse(Float64, fields[8])
        # 같은 모델·크기·허용 오차에서 두 적분기 중 더 정확한 값을 쓴다.
        scores[key] = max(get(scores, key, -Inf), score)
    end
    return scores
end

function benchmark_system_speed_accuracy()
    scores = system_speed_reference_scores(joinpath(@__DIR__, "data", "simscape_013.csv"))
    all_differences = Float64[]
    for model in system_speed_models(; grid_sizes=(10, 20, 30, 50))
        system = model.build()
        differences = Float64[]
        for tolerance in SYSTEM_SPEED_TOLERANCES
            method = BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
            result = simulate(system, method; t_end=model.t_end_s, n_steps=1)
            tolerance_exponent = round(Int, log10(tolerance))
            key = (model.model, model.size, tolerance_exponent)
            push!(differences, model.scd(result) - scores[key])
        end
        append!(all_differences, differences)
        mean_difference = sum(differences) / length(differences)
        println("System speed 정확도 $(model.model) $(model.size) 평균: $mean_difference 최악: $(minimum(differences))")
    end
    mean_difference = sum(all_differences) / length(all_differences)
    worst_difference = minimum(all_differences)
    println("System speed 정확도 전체 $(length(all_differences))점 평균: $mean_difference 최악: $worst_difference")
    # 013 기준은 54점의 평균 −0.1 이상, 최악 −2.0 이상이다.
    @test length(all_differences) == 54
    @test mean_difference >= -0.1
    @test worst_difference >= -2.0
end

function system_speed_missing_columns(rhs, x, pattern, random)
    missing_count = 0
    base_rhs = similar(x)
    trial_rhs = similar(x)
    wide_rhs = similar(x)
    for sample in 1:3
        # 고정 시드로 상태를 흔들어 한 점에서만 0인 편미분도 찾는다.
        state = x .+ 0.37 .* randn(random, length(x))
        rhs(base_rhs, state, 0.0)
        scale = maximum(abs, base_rhs; init=0.0)
        for column in eachindex(state)
            original = state[column]
            state_scale = max(1.0, abs(original))
            step = sqrt(eps(Float64)) * state_scale
            state[column] += step
            rhs(trial_rhs, state, 0.0)
            # 회로망을 풀 때의 반올림 (약 1e-16)도 작은 걸음으로 나누면 문턱값 가까이 커진다.
            # 걸음을 1000배로 해도 남는 것만 진짜 편미분이다. 반올림이면 1000분의 1로 준다.
            wide_step = 1000 * step
            state[column] = original + wide_step
            rhs(wide_rhs, state, 0.0)
            state[column] = original
            # 013 기준의 상대 문턱값을 넘는 전진 차분 원소만 센다.
            threshold = 1e-8 * scale / state_scale
            for row in eachindex(state)
                derivative = (trial_rhs[row] - base_rhs[row]) / step
                wide_derivative = (wide_rhs[row] - base_rhs[row]) / wide_step
                if min(abs(derivative), abs(wide_derivative)) > threshold && iszero(pattern[row, column])
                    missing_count += 1
                end
            end
        end
    end
    return missing_count
end

function check_system_speed_pattern(name, system, random; prefix="System speed", initialize_rhs=false)
    rhs, x = NuriSystem.prepare_simulation(system)
    if initialize_rhs
        # 기구의 종속 상태 제약은 차분용 교란 전에 일관된 초기 상태에서 검사한다.
        rhs(similar(x), x, 0.0)
    end
    pattern = NuriSystem.system_jacobian_pattern(system, rhs.groups, rhs.ranges, rhs.input_sources)
    missing_count = system_speed_missing_columns(rhs, x, pattern, random)
    println("$prefix 구조 $name 저장 원소: $(nnz(pattern)) 누락: $missing_count")
    @test missing_count == 0
    return pattern
end

function benchmark_system_speed_pattern()
    random = MersenneTwister(13)
    electrical_random = MersenneTwister(13)
    pendulum_random = MersenneTwister(13)
    examples = joinpath(@__DIR__, "..", "examples", "system")
    for path in readdir(examples; join=true)
        if endswith(path, ".toml")
            case = load_case(path)
            system = NuriSystem.system_from_case(case)
            if case.name in ("rack_and_pinion", "rc_grid_sparse", "thermal_mass_convection", "variable_efficiency_gear", "gear_backlash",
                    "magnetic_coil", "solenoid_actuator", "ps_pi_control", "ps_delay_feedback", "ps_vector_signals",
                    "slider_crank", "hard_stop", "hard_stop_impact", "clutch", "brake", "cone_clutch", "disc_brake", "detent", "dog_clutch", "backlash_dog_clutch", "modal_dog_clutch", "friction_dog_clutch", "synchronizer", "planetary_gear", "worm_gear", "dc_motor", "switched_rc", "lookup_table_2d", "scattered_lookup_2d", "ab_rotational", "pb_translational", "ab_pb_friction_stop", "ab_pb_actuator", "wheel_axle_ab_pb", "cam_follower_ab_pb", "isothermal_liquid_basic", "pipe_il", "il_converters", "hydraulic")
                # 새 예제에는 별도의 난수열을 써서 기존 절점별 표본을 유지한다.
                check_system_speed_pattern(case.name, system, MersenneTwister(13);
                    prefix="ELECTRICAL", initialize_rhs=true)
            elseif any(block -> block isa NetworkBlock, system.blocks)
                # 새 예제도 검사하되 기존 예제의 난수 순서와 출력 형식을 유지한다.
                check_system_speed_pattern(case.name, system, electrical_random; prefix="ELECTRICAL")
            elseif any(block -> block isa RopePendulum, system.blocks)
                check_system_speed_pattern(case.name, system, pendulum_random)
            else
                check_system_speed_pattern(case.name, system, random)
            end
        end
    end
    check_system_speed_pattern("혼합 대수 루프", speed_mixed_thermal_system(), random)
    building_pattern = check_system_speed_pattern("건물 10방", building_system(10), random)
    grid_pattern = check_system_speed_pattern("격자 5×5", heat_grid_system(5), random)
    # 삼중 대각과 경계에서 이웃이 줄어드는 5점 격자의 구조 원소 수다.
    @test nnz(building_pattern) == 28
    @test nnz(grid_pattern) == 105
end

function measure_system_speed_rhs_allocation(system)
    rhs, x = NuriSystem.prepare_simulation(system)
    dx = similar(x)
    rhs(dx, x, 0.0)
    rhs(dx, x, 0.0)
    return @allocated rhs(dx, x, 0.0)
end

function benchmark_system_speed_allocation()
    grid_bytes = measure_system_speed_rhs_allocation(heat_grid_system(50))
    two_masses_bytes = measure_system_speed_rhs_allocation(two_masses_system())
    println("System speed 할당 격자 2500절점: $grid_bytes byte")
    println("System speed 할당 TwoMasses: $two_masses_bytes byte")
    @test grid_bytes == 0
    @test two_masses_bytes == 0
    # 작업 016: 블록 종류별 묶음으로 우변의 동적 호출을 없앤 뒤에는 블록이 많아도 할당이 0이다.
    for room_count in (10, 100)
        system = building_system(room_count)
        bytes = measure_system_speed_rhs_allocation(system)
        block_count = length(system.blocks)
        println("System speed 할당 건물 $(room_count)방: $bytes byte ($block_count 블록)")
        @test bytes == 0
    end
    # 상태 이벤트가 있는 C21 예제도 우변 할당이 0이다 (모드 블록과 Sum 포함).
    examples = joinpath(@__DIR__, "..", "examples", "system")
    for name in ("bouncing_ball", "bouncing_ball_contact")
        system = NuriSystem.system_from_case(load_case(joinpath(examples, "$name.toml")))
        bytes = measure_system_speed_rhs_allocation(system)
        println("System speed 할당 $name: $bytes byte ($(length(system.blocks)) 블록)")
        @test bytes == 0
    end
end

@testset "블록 시스템 속도와 희소 구조" begin
    benchmark_system_speed_accuracy()
    benchmark_system_speed_pattern()
    benchmark_system_speed_allocation()
end
