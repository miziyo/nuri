# 시제품 016: 명세의 단위 테스트 수치를 패키지 안 시험 코드로 확인한다 (in_package_experiment.patch 적용 상태).
using NuriSystem
using NuriHeat
using NuriCore: load_case
using NuriODE: DormandPrince, BDF
const NS = NuriSystem
examples = joinpath(@__DIR__, "..", "..", "examples", "system")
load(name) = NS.system_from_case(load_case(joinpath(examples, "$name.toml")))
function second_alloc(system)
    rhs, x = NS.prepare_simulation(system)
    dx = similar(x)
    rhs(dx, x, 0.0); rhs(dx, x, 0.0)
    a = @allocated rhs(dx, x, 0.0)
    NS.evaluate_outputs!(rhs, rhs.groups, x, 0.0); NS.evaluate_outputs!(rhs, rhs.groups, x, 0.0)
    b = @allocated NS.evaluate_outputs!(rhs, rhs.groups, x, 0.0)
    return a, b
end
# 1, 2
rhs, x = NS.prepare_simulation(load("bouncing_ball_contact"))
groups = getfield(rhs, :groups)
println("1: groups ", length(groups), " total ", sum(length, groups), " concrete ", all(g -> isconcretetype(eltype(g)), groups))
kernel_at(step) = groups[step[1]][step[2]]
println("2: all_steps order ok ", [kernel_at(s).index for s in getfield(rhs, :all_steps)] == [g for g in rhs.groups])
println("2: rhs_steps order ok ", [kernel_at(s).index for s in getfield(rhs, :rhs_steps)] == [g for g in rhs.rhs_groups])
d = [kernel_at(s).index for s in getfield(rhs, :derivative_steps)]
println("2: derivative ", d, " sorted ", issorted(d))
# 3
rhs3, _ = NS.prepare_simulation(load("algebraic_loop"))
g3 = getfield(rhs3, :groups)
loops = count(g -> g isa NS.AlgebraicLoop, rhs3.groups)
println("3: loop groups ", [eltype(g) for g in g3 if eltype(g) == NS.LoopKernel], " loops ", loops, " lengths ", [length(g) for g in g3 if eltype(g) == NS.LoopKernel])
# 4
for name in ("bouncing_ball_contact", "rod_tank")
    r, _ = NS.prepare_simulation(load(name))
    ok = all(k -> !(k isa NS.BlockKernel) || (k.internal_state === r.internal_states[k.index] && k.workspace === r.workspaces[k.index]), [k for g in getfield(r, :groups) for k in g])
    println("4: ", name, " same objects ", ok, " blocks ", length(r.system.blocks))
end
# 5
small = BlockSystem()
add_block!(small, "source", Constant(1.0)); add_block!(small, "gain", Gain(2.0))
add_block!(small, "state", Integrator(0.0)); add_block!(small, "sum", Sum([1, -1]))
connect!(small, ("source", 1), ("gain", 1)); connect!(small, ("gain", 1), ("sum", 1))
connect!(small, ("state", 1), ("sum", 2)); connect!(small, ("sum", 1), ("state", 1))
include(joinpath(@__DIR__, "..", "..", "benchmarks", "system_speed_models.jl"))
for (name, system) in [("small", small), ("bounce", load("bouncing_ball")), ("contact", load("bouncing_ball_contact")),
        ("thermostat", load("thermostat")), ("building10", building_system(10))]
    println("5: ", name, " alloc ", second_alloc(system))
end
# 6
ok = true
for n in 1:15
    u = [(-1)^i * 10.0^(i - 8) + 0.1 * i for i in 1:n]
    signs = [i % 3 == 0 ? -1 : 1 for i in 1:n]
    y = zeros(1)
    NS.outputs!(y, Sum(signs), Float64[], u, 0.0)
    global ok = ok && (y[1] === sum(signs .* u))
end
println("6: n<16 same as old ", ok)
n = 20
u = [(-1)^i * 10.0^(i - 8) + 0.1 * i for i in 1:n]
signs = [i % 3 == 0 ? -1 : 1 for i in 1:n]
y = zeros(1); NS.outputs!(y, Sum(signs), Float64[], u, 0.0)
left = 0.0; for i in 1:n; global left += signs[i] * u[i]; end
println("6: n=20 left ", y[1] === left, " old equal? ", y[1] === sum(signs .* u))
