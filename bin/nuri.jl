using NuriCore
using NuriHeat

function main(args)
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        foreach(println, available_solvers())
    elseif length(args) == 2 && args[1] == "run"
        case = load_case(args[2])
        println("Case: ", case.name, " (", case.solver, ")")
        result = run_case(case)
        if case.solver == "heat1d_steady"
            println("Cells: ", length(result))
            println("Minimum temperature [K]: ", minimum(result))
            print("Maximum temperature [K]: ", maximum(result))
        else
            show(stdout, MIME"text/plain"(), result)
        end
        println()
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml>")
        return 1
    end
    return 0
end

exit(try
    main(ARGS)
catch exception
    showerror(stderr, exception)
    println(stderr)
    1
end)
