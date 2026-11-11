# 일차 지연계와 질량·스프링·감쇠계의 해석 해를 비교한다.
# Euler, Heun, RK4의 시간 수렴 차수와 궤적 오차를 검증한다.

spring_exact(t, zeta, omega, omega_d) = exp(-zeta*omega*t)*(cos(omega_d*t)+(zeta*omega/omega_d)*sin(omega_d*t))

function build_first_order_lag(tau)
    system = BlockSystem()
    add_block!(system, "input", Step(0, 0, 1))
    add_block!(system, "error", Sum([1, -1]))
    add_block!(system, "inv_tau", Gain(1/tau))
    add_block!(system, "x", Integrator(0))
    # dx/dt = (input - x)/tau: 오차, 이득, 적분기 순서로 연결한다.
    connect!(system, ("input", 1), ("error", 1))
    connect!(system, ("x", 1), ("error", 2))
    connect!(system, ("error", 1), ("inv_tau", 1))
    connect!(system, ("inv_tau", 1), ("x", 1))
    return system
end

function build_mass_spring_damper(mass_kg, damping_N_s_m, k)
    system = BlockSystem()
    add_block!(system, "v", Integrator(0))
    add_block!(system, "x", Integrator(1))
    add_block!(system, "c", Gain(damping_N_s_m))
    add_block!(system, "k", Gain(k))
    add_block!(system, "inv_m", Gain(1/mass_kg))
    add_block!(system, "force", Sum([-1, -1]))
    # dx/dt = v, dv/dt = (-c v - k x)/m: 두 적분기로 상태를 만든다.
    connect!(system, ("v", 1), ("x", 1))
    connect!(system, ("v", 1), ("c", 1))
    connect!(system, ("x", 1), ("k", 1))
    connect!(system, ("c", 1), ("force", 1))
    connect!(system, ("k", 1), ("force", 2))
    connect!(system, ("force", 1), ("inv_m", 1))
    connect!(system, ("inv_m", 1), ("v", 1))
    return system
end

using NuriSystem

function check_lag_convergence(method, low, high, steps)
    errors = Float64[]
    for n in steps
        system = build_first_order_lag(0.5)
        result = simulate(system, method;t_end=1, n_steps=n)
        push!(errors, abs(signal(result,"x")[end]-(1-exp(-2))))
    end
    orders = observed_order(1. ./ steps, errors)
    println("Lag ", typeof(method)," steps: ", steps," errors: ", errors," orders: ", orders)
    @test all(low .<= orders .<= high)
end

@testset "블록 시스템 시간 수렴" begin
    # 출처: 작업 004의 일차 지연 해석 해 x(t)=1-exp(-t/tau), tau=0.5 s.
    # 지정 시간 단계 수 20,40,80,160과 차수 허용 범위를 유지한다.
    steps = [20, 40, 80, 160]
    check_lag_convergence(Euler(), 0.9, 1.1, steps)
    check_lag_convergence(Heun(), 1.9, 2.1, steps)
    check_lag_convergence(RK4(), 3.9, 4.1, steps)
    # 출처: 작업 004. m=1 kg, c=0.4 N s/m, k=4 N/m, x(0)=1 m, v(0)=0 m/s.
    # 명세의 부족 감쇠 해석 해로 최종값과 전체 궤적을 비교한다.
    # 허용 오차는 1e-8 m, RK4 차수 범위는 [3.9,4.1], 단계 수는 100,200,400,800이다.
    mass_kg = 1.
    damping_N_s_m = 0.4
    k = 4.
    omega = sqrt(k/mass_kg)
    zeta = damping_N_s_m/(2sqrt(k*mass_kg))
    omega_d = omega*sqrt(1-zeta^2)

    steps = [100, 200, 400, 800]
    errors = Float64[]
    for n in steps
        system = build_mass_spring_damper(mass_kg, damping_N_s_m, k)
        result = simulate(system, RK4();t_end=5, n_steps=n)
        push!(errors, abs(signal(result,"x")[end]-spring_exact(5, zeta, omega, omega_d)))
        if n == 800
            trajectory_error = maximum(abs.(signal(result,"x")-spring_exact.(result.t, zeta, omega, omega_d)))
            println("Spring trajectory maximum error [m]: ", trajectory_error)
            @test trajectory_error < 1e-8
        end
    end
    orders = observed_order(5. ./ steps, errors)
    println("Spring RK4 steps: ", steps," errors [m]: ", errors," orders: ", orders)
    @test all(3.9 .<= orders .<= 4.1)
    @test errors[end] < 1e-8
end
