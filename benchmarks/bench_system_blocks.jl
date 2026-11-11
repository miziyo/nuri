using NuriSystem

@testset "System block convergence" begin
    # Task 004, analytic first-order response x(t)=1-exp(-t/tau), tau=0.5 s.
    # Prescribed steps 20,40,80,160 and order bands are unchanged.
    steps = [20,40,80,160]
    for (method,low,high) in ((Euler(),0.9,1.1),(Heun(),1.9,2.1),(RK4(),3.9,4.1))
        errors = Float64[]
        for n in steps
            sys = BlockSystem()
            for (name,b) in (("input",Step(0,0,1)),("error",Sum([1,-1])),
                             ("inv_tau",Gain(2)),("x",Integrator(0)))
                add_block!(sys,name,b)
            end
            for (a,b) in ((("input",1),("error",1)),(("x",1),("error",2)),
                          (("error",1),("inv_tau",1)),(("inv_tau",1),("x",1)))
                connect!(sys,a,b)
            end
            result = simulate(sys,method;t_end=1,n_steps=n)
            push!(errors,abs(signal(result,"x")[end]-(1-exp(-2))))
        end
        orders = observed_order(1. ./ steps,errors)
        println("Lag ",typeof(method)," steps: ",steps," errors: ",errors," orders: ",orders)
        @test all(low .<= orders .<= high)
    end
    # Task 004: m=1 kg, c=0.4 N s/m, k=4 N/m, x(0)=1 m, v(0)=0 m/s.
    # Underdamped analytic solution specified in the task; final and trajectory
    # tolerances are 1e-8 m, RK4 order band [3.9,4.1], steps 100,200,400,800.
    m, c, k = 1., 0.4, 4.
    omega = sqrt(k/m)
    zeta = c/(2sqrt(k*m))
    omega_d = omega*sqrt(1-zeta^2)
    exact(t) = exp(-zeta*omega*t)*(cos(omega_d*t)+(zeta*omega/omega_d)*sin(omega_d*t))
    steps = [100,200,400,800]
    errors = Float64[]
    for n in steps
        sys = BlockSystem()
        for (name,b) in (("v",Integrator(0)),("x",Integrator(1)),("c",Gain(c)),
                         ("k",Gain(k)),("inv_m",Gain(1/m)),("force",Sum([-1,-1])))
            add_block!(sys,name,b)
        end
        for (a,b) in ((("v",1),("x",1)),(("v",1),("c",1)),(("x",1),("k",1)),
                      (("c",1),("force",1)),(("k",1),("force",2)),
                      (("force",1),("inv_m",1)),(("inv_m",1),("v",1)))
            connect!(sys,a,b)
        end
        result = simulate(sys,RK4();t_end=5,n_steps=n)
        push!(errors,abs(signal(result,"x")[end]-exact(5)))
        if n == 800
            trajectory_error = maximum(abs.(signal(result,"x")-exact.(result.t)))
            println("Spring trajectory maximum error [m]: ",trajectory_error)
            @test trajectory_error < 1e-8
        end
    end
    orders = observed_order(5. ./ steps,errors)
    println("Spring RK4 steps: ",steps," errors [m]: ",errors," orders: ",orders)
    @test all(3.9 .<= orders .<= 4.1)
    @test errors[end] < 1e-8
end
