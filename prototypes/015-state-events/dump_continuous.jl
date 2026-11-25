include("reference.jl")
fmt(x) = Base.MPFR.string_mpfr(x, "%.30Re")
setprecision(BigFloat, 256) do
    events = continuous_contact_events(standard_ball(), decimal("10"))
    open("continuous_reference.csv", "w") do io
        println(io, "kind,time_s,value")
        for e in events
            if e[1] == :apex || e[1] == :deepest
                println(io, e[1], ",", fmt(e[2]), ",", fmt(e[3]))
            else
                println(io, e[1], ",", fmt(e[2]), ",0")
            end
        end
    end
    println(count(e -> e[1] == :contact, events), " contacts, ", count(e -> e[1] == :flight, events), " flights")
end
