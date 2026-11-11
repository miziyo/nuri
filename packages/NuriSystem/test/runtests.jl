using Test
using NuriSystem
using NuriCore

@testset "NuriSystem" begin
    @testset "Signal equations and interface defaults" begin
        for (b,x,u,t,expected,direct) in (
            (Constant(2),Float64[],Float64[],0.,2.,false),
            (Step(0.5,2,3),Float64[],Float64[],0.4,2.,false),
            (Step(0.5,2,3),Float64[],Float64[],0.5,3.,false),
            (Gain(3),Float64[],[2.],0.,6.,true),
            (Sum([1,-1]),Float64[],[5.,2.],0.,3.,true),
            (Integrator(4),[4.],[7.],0.,4.,false))
            y = zeros(1)
            outputs!(y,b,x,u,t)
            @test y == [expected]
            @test n_inputs(b) == length(u)
            @test n_outputs(b) == 1
            @test has_direct_feedthrough(b) == direct
            @test n_states(b) == length(x)
            @test initial_state(b) == x
            dx = zeros(length(x))
            derivatives!(dx,b,x,u,t)
            @test dx == (b isa Integrator ? u : Float64[])
        end
        for signs in (Int[],[0],[2],[1,-2])
            @test_throws ArgumentError Sum(signs)
        end
    end
    function message(f)
        error = try
            f()
            nothing
        catch e
            e
        end
        @test error isa ArgumentError
        return sprint(showerror,error)
    end
    @testset "Assembly and execution ordering" begin
        sys = BlockSystem()
        add_block!(sys,"last",Gain(5))
        add_block!(sys,"middle",Gain(3))
        add_block!(sys,"source",Constant(2))
        @test occursin("source",message(() -> add_block!(sys,"source",Constant(1))))
        for (from,to,name) in (
            (("absent",1),("last",1),"absent"),
            (("source",1),("absent",1),"absent"),
            (("source",0),("last",1),"source"),
            (("source",2),("last",1),"source"),
            (("source",1),("last",0),"last"),
            (("source",1),("last",2),"last"))
            @test occursin(name,message(() -> connect!(sys,from,to)))
        end
        connect!(sys,("source",1),("middle",1))
        connect!(sys,("middle",1),("last",1))
        @test occursin("last",message(() -> connect!(sys,("source",1),("last",1))))
        result = simulate(sys,RK4();t_end=1.,n_steps=2)
        @test signal(result,"last") == fill(30.,3)
        @test result.t == [0.,0.5,1.]
        @test_throws ArgumentError signal(result,"absent")
        @test_throws ArgumentError signal(result,"last",2)
        # Fan-out is allowed.
        add_block!(sys,"branch",Gain(7))
        connect!(sys,("source",1),("branch",1))
        @test signal(simulate(sys,Euler();t_end=1,n_steps=1),"branch") == [14.,14.]
        for (t,n) in ((0.,1),(-1.,1),(1.,0),(1.,-1))
            @test_throws ArgumentError simulate(sys,Euler();t_end=t,n_steps=n)
        end
        missing = BlockSystem()
        add_block!(missing,"unwired",Gain(1))
        msg = message(() -> simulate(missing,Euler();t_end=1,n_steps=1))
        @test occursin("unwired",msg) && occursin("1",msg)
        loop = BlockSystem()
        add_block!(loop,"sum_loop",Sum([1]))
        add_block!(loop,"gain_loop",Gain(2))
        connect!(loop,("sum_loop",1),("gain_loop",1))
        connect!(loop,("gain_loop",1),("sum_loop",1))
        msg = message(() -> simulate(loop,RK4();t_end=1,n_steps=2))
        @test occursin("sum_loop",msg) && occursin("gain_loop",msg)
    end
    @testset "Step timing and feedback" begin
        sys = BlockSystem()
        add_block!(sys,"step",Step(0.5,0,1))
        add_block!(sys,"x",Integrator(0))
        connect!(sys,("step",1),("x",1))
        result = simulate(sys,Euler();t_end=1,n_steps=10)
        @test signal(result,"x")[end] ≈ 0.5 atol=1e-12
        @test signal(result,"step") == [zeros(5);ones(6)]
        @test signal(result,"x")[1] == 0
    end
    @testset "Case registration and CLI" begin
        root = normpath(joinpath(@__DIR__,"../../.."))
        path = joinpath(root,"examples/system/first_order_lag.toml")
        case = load_case(path)
        result = run_case(case)
        @test signal(result,"x")[end] ≈ 1-exp(-2) atol=1e-8
        summary = result_summary(case,result)
        @test occursin("Blocks: 4",summary)
        @test occursin("Final time [s]: 1.0",summary)
        for name in ("input","error","inv_tau","x")
            @test occursin("$name:1",summary)
        end
        for method in ("euler","heun","rk4")
            params = deepcopy(case.params)
            params["simulation"]["method"] = method
            @test run_case(Case("method","system",params)) isa SimulationResult
        end
        params = deepcopy(case.params)
        params["simulation"]["method"] = "invalid"
        msg = message(() -> run_case(Case("bad","system",params)))
        @test all(n -> occursin(n,msg),("euler","heun","rk4"))
        params = deepcopy(case.params)
        params["block"][1]["type"] = "invalid"
        msg = message(() -> run_case(Case("bad","system",params)))
        @test all(n -> occursin(n,msg),("constant","step","gain","sum","integrator"))
        for (kind,key) in (("constant","value"),("step","t_step"),("step","before"),
                           ("step","after"),("gain","k"),("sum","signs"),("integrator","x0"))
            b = Dict{String,Any}("name"=>"missing_key","type"=>kind,
                "value"=>1,"t_step"=>0,"before"=>0,"after"=>1,"k"=>1,"signs"=>[1],"x0"=>0)
            delete!(b,key)
            params = Dict{String,Any}("block"=>[b],"simulation"=>case.params["simulation"])
            msg = message(() -> run_case(Case("bad","system",params)))
            @test occursin("missing_key",msg) && occursin(key,msg)
        end
        register_block_type!("custom_constant",p -> Constant(p["value"]))
        params = Dict{String,Any}("block"=>[Dict("name"=>"custom","type"=>"custom_constant","value"=>7)],
                                  "simulation"=>case.params["simulation"])
        @test signal(run_case(Case("custom","system",params)),"custom")[end] == 7
        output = IOBuffer()
        cli = joinpath(root,"bin/nuri.jl")
        process = run(pipeline(ignorestatus(`$(Base.julia_cmd()) --startup-file=no $cli run $path`),stdout=output,stderr=output))
        @test process.exitcode == 0
        @test occursin("x:1",String(take!(output)))
    end
end
