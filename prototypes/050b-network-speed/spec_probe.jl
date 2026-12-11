using NuriODE, Printf
const calls = Ref(0)
function osc!(dx, x, t)
    calls[] += 1
    dx[1] = x[2]
    dx[2] = -x[1]
    return nothing
end
# 1. 한 걸음 보간 오차의 차수
println("h  dense_err  quintic_err")
for h in (0.1, 0.05, 0.025, 0.0125)
    p = ODEProblem(osc!, [1.0, 0.0], (0.0, 1.0))
    m = DormandPrince(; relative_tolerance=1e-2, absolute_tolerance=1e-2, maximum_step_s=h)
    it = DormandPrinceIntegrator(p, m)
    advance_step!(it)
    hs = integrator_time(it)
    y4 = zeros(2); y5 = zeros(2)
    e4 = 0.0; e5 = 0.0
    for k in 1:99
        t = k / 100 * hs
        dense_output!(y4, it, t)
        NuriODE.record_output!(y5, it, t)
        ex = [cos(t), -sin(t)]
        e4 = max(e4, maximum(abs, y4 - ex)); e5 = max(e5, maximum(abs, y5 - ex))
    end
    endpoint = maximum(abs, it.state - [cos(hs), -sin(hs)])
    @printf("%.3f %.3f %.3e %.3e end %.3e rho %.3f\n", h, hs, e4, e5, endpoint, NuriODE.stiffness_ratio(it))
end
# 2. 호출 수: 한 걸음 안에서 기록 10번 → +2
p = ODEProblem(osc!, [1.0, 0.0], (0.0, 1.0))
it = DormandPrinceIntegrator(p, DormandPrince(; relative_tolerance=1e-2, absolute_tolerance=1e-2, maximum_step_s=0.2))
advance_step!(it)
c0 = calls[]
y = zeros(2)
pend = NuriODE.record_slopes_pending(it)
for k in 1:10
    NuriODE.record_output!(y, it, k / 11 * integrator_time(it))
end
println("pending before ", pend, " after ", NuriODE.record_slopes_pending(it), " extra calls ", calls[] - c0)
# 3. 강성 문제: x' = -1000 (x - cos t)
stiff!(dx, x, t) = (dx[1] = -1000.0 * (x[1] - cos(t)); nothing)
p = ODEProblem(stiff!, [1.0], (0.0, 1.0))
it = DormandPrinceIntegrator(p, DormandPrince(; relative_tolerance=1e-3, absolute_tolerance=1e-6))
rhos = Float64[]; equal = true
for s in 1:30
    advance_step!(it)
    push!(rhos, NuriODE.stiffness_ratio(it))
    t = it.previous_time_s + 0.5 * it.last_step_s
    a = zeros(1); b = zeros(1)
    dense_output!(a, it, t); NuriODE.record_output!(b, it, t)
    if rhos[end] > 0.5 && a != b
        equal = false
    end
end
@printf("stiff rho min %.3f median %.3f max %.3f, gated equal %s\n", minimum(rhos[10:end]), sort(rhos)[15], maximum(rhos), equal)
