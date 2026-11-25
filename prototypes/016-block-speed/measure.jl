# 시제품 016: 한 모델을 한 변형으로 잰다. 새 Julia 프로세스마다 한 번 실행한다 (첫 실행 시간 때문).
# 사용: NURI_VARIANT=main|tuple|grouped julia --project=../.. measure.jl 모델이름 결과폴더
# 출력 (CSV 한 줄): variant,model,blocks,kinds,first_run_s,run_s,rhs_ns,rhs_bytes

using Printf
include(joinpath(@__DIR__, "typed_rhs.jl"))
include(joinpath(@__DIR__, "models.jl"))

model_name = ARGS[1]
output_folder = ARGS[2]
model = prototype_models()[model_name]
system = model.build()
solve() = simulate(system, model.method; t_end=model.t_end, n_steps=model.n_steps)

# 첫 실행: 컴파일을 포함한다.
first_run_s = @elapsed (result = solve())

# 예비 실행 뒤: 0.2 s 이상 묶음 5개의 최솟값 / 묶음 크기.
single_s = @elapsed solve()
repeats = max(1, ceil(Int, 0.2 / single_s))
function batch_time(f, count)
    return @elapsed begin
        for r in 1:count
            f()
        end
    end
end
batch_s = [batch_time(solve, repeats) for batch in 1:5]
run_s = minimum(batch_s) / repeats

# 우변 한 번의 시간과 할당.
rhs, x = NS.prepare_simulation(system)
dx = similar(x)
rhs(dx, x, 0.0)
rhs_bytes = @allocated rhs(dx, x, 0.0)
calls = max(1, ceil(Int, 0.05 / max(@elapsed(rhs(dx, x, 0.0)), 1e-9)))
call_rhs() = rhs(dx, x, 0.0)
rhs_s = minimum([batch_time(call_rhs, calls) for batch in 1:5]) / calls

kinds = length(unique(typeof.(system.blocks)))

# 결과 비교용: 이름 순서로 모든 출력 행렬과 사건 시각을 이진 파일에 쓴다.
open(joinpath(output_folder, "$(VARIANT)_$(model_name).bin"), "w") do file
    for name in sort(collect(keys(result.outputs)))
        write(file, result.outputs[name])
    end
    for event in result.events
        write(file, event.time_s)
    end
end

@printf("%s,%s,%d,%d,%.4f,%.6e,%.1f,%d\n", VARIANT, model_name, length(system.blocks), kinds,
    first_run_s, run_s, rhs_s * 1e9, rhs_bytes)
