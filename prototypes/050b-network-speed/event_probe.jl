using NuriODE
decay!(dx, x, t) = (dx[1] = -x[1]; nothing)
guards!(g, x, t) = (g[1] = x[1] - 0.5; nothing)
affect!(x, t, idx) = (x[1] = 1.0; nothing)
for method in (DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8))
    problem = EventProblem(ODEProblem(decay!, [1.0], (0.0, 3.0)), StateEvents(guards!, [1]; affect!))
    it = EventIntegrator(problem, method)
    a = zeros(1); b = zeros(1)
    e_interp = 0.0; e_record = 0.0; same = true; last_reset = 0.0; nevents = 0
    while integrator_time(it) < 3.0
        left = integrator_time(it)
        advance_step!(it)
        right = integrator_time(it)
        if right > left
            for k in 1:19
                t = left + k / 20 * (right - left)
                interpolate_state!(a, it, t); NuriODE.record_state!(b, it, t)
                exact = exp(-(t - last_reset))
                e_interp = max(e_interp, abs(a[1] - exact)); e_record = max(e_record, abs(b[1] - exact))
                same &= a == b
            end
        end
        if event_pending(it)
            last_reset = integrator_time(it)
            nevents += 1
        end
    end
    println(typeof(method), " events ", nevents, " interp ", e_interp, " record ", e_record, " identical ", same)
end
