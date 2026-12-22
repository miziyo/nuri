"""
    solve_wallcht3d(path,input)

유체의 ρ cp u ∂T/∂s = k Δ⊥T와 유한 두께 벽의 kₛ Δ⊥T = 0을
같은 계면 절점에서 푼다. 축 전도와 접촉 저항을 생략한다.
"""
function solve_wallcht3d(path,input)
    allowed(input,("model","units","cad","fluid","thermal","wall","external"))
    if get(input,"model","")!="wallcht_stl" || get(input,"units","")!="SI"
        invalid("model=wallcht_stl과 units=SI가 필요합니다")
    end
    return solve_section3d(path,input,wall_settings(input))
end

function wall_system(sol,g,f,h,offset,layers)
    strip = wall_strip(sol.mesh,g,offset,layers)
    fluid,mass,inner,rate = graetz_matrices(sol,g,f,h)
    solid,outer,film = wall_matrices(strip,offset,h.body)
    n = length(outer)
    i,j,vals = findnz(fluid)
    joint = sparse(i,j,vals,n,n)+solid
    source = outer.*(h.body.flux+h.body.film*(h.body.ambient-h.tin))
    capacity = vcat(mass,zeros(n-length(mass)))
    return (;strip,fluid,joint,solid,film,source,inner,outer,rate,capacity)
end

# 일정 외벽 열유속의 완전 열발달 해. 고체의 온도도 같은 축 기울기로 증가한다.
function wall_developed(sys,g,h)
    power = sum(sys.source)
    slope = power/sys.rate
    rhs = sys.source.-slope.*sys.capacity
    mask = falses(length(rhs))
    mask[argmax(sys.capacity)] = true
    theta,_,_,_ = duct_linear(sys.joint,rhs,mask,1.,1e-10,500)
    theta .-= dot(sys.capacity,theta)/sum(sys.capacity)
    rel = norm(sys.joint*theta-rhs)/norm(rhs)
    if rel>1e-8
        invalid("완전 열발달 문제의 잔차 초과")
    end
    inside = dot(sys.inner,view(theta,1:sys.strip.nf))/g.perimeter
    outside = dot(sys.outer,theta)/sum(sys.outer)
    nu = power*g.diameter/(g.perimeter*h.k*inside)
    return (;nu,theta,inside,outside,rel,resistance=(outside-inside)/power)
end

# 출구의 독립적인 단면 기울기 진단. 조립한 열수지와 구분한다.
function wall_traces(sol,sys,temp,h)
    trace = Dict{Tuple{Int,Int},Float64}()
    edges = Set(sol.mesh.wall)
    function collect_edges(cells,conductivity,inside)
        for t in cells
            _,basis = profile_gradient(sys.strip.points,t)
            grad = ntuple(k->sum(temp[t[i]]*basis[i][k] for i in 1:3),2)
            for (a,b) in profile_edges(t)
                i,j = inside ? (a,b) : (b,a)
                if (i,j) in edges
                    dx,dy = sys.strip.points[j].-sys.strip.points[i]
                    trace[(a,b)] = conductivity*dot(grad,(dy,-dx))/hypot(dx,dy)
                end
            end
        end
    end
    collect_edges(sol.mesh.cells,h.k,true)
    collect_edges(sys.strip.wallcells,h.body.conductivity,false)
    fromfluid = [trace[e] for e in sol.mesh.wall]
    fromsolid = [trace[reverse(e)] for e in sol.mesh.wall]
    return (;fromfluid,fromsolid)
end

function wall_temperature(sol,g,f,h,offset,layers,steps)
    pe = sol.row["Re"]*f.mu*h.cp/h.k
    if !(100<=pe<=1e5)
        invalid("축 전도를 생략한 열 모델의 허용 범위는 100 ≤ Pe ≤ 100000입니다")
    end
    sys = wall_system(sol,g,f,h,offset,layers)
    (;strip,capacity,rate,inner,outer,fluid,solid,source,film) = sys
    developed = h.body.film==0 ? wall_developed(sys,g,h) : nothing
    ds = g.L/steps
    term = capacity./ds
    matrix = sys.joint+film+spdiagm(0=>term)
    pre = Heat.incomplete_cholesky(matrix)
    temp = zeros(length(term))
    history = NTuple{10,Float64}[]
    contact = strip.ring
    worst_balance = worst_linear = worst_contact = 0.
    iterations = 0
    total = tofluid = fromsolid = 0.
    qf = qs = Float64[]
    for m in 1:steps
        prev = temp
        load = source.+term.*prev
        temp,stats = Heat.solve_spd(matrix,load;preconditioner=pre,x0=prev,tolerance=1e-11,max_iterations=500)
        iterations += stats.iterations
        worst_linear = max(worst_linear,norm(matrix*temp-load)/norm(load))
        # 양의 방향은 외부→고체→유체. 양쪽 하위 문제에서 독립적으로 계면 반력을 구한다.
        ext = source-film*temp
        ext_rate = sum(ext)
        tf = view(temp,1:strip.nf)
        adv = term.*(temp.-prev)
        qf = (fluid*tf+view(adv,1:strip.nf))[contact]
        qs = (ext-solid*temp)[contact]
        received = sum(qf)
        supplied = sum(qs)
        total += ext_rate*ds
        tofluid += received*ds
        fromsolid += supplied*ds
        gain = dot(capacity,temp)
        bulk = gain/rate
        ti = dot(inner,tf)/g.perimeter
        te = dot(outer,temp)/offset.perimeter
        local_nu = received*g.diameter/(g.perimeter*h.k*(ti-bulk))
        if !(isfinite(local_nu) && local_nu>0 && minimum(temp)+h.tin>0 && abs(bulk)<=1000 && total!=0)
            invalid("열유속, 온도 또는 Nu 범위 오류. 외기와 유입 온도차를 확인하세요")
        end
        worst_contact = max(worst_contact,norm(qf-qs)/norm(qf))
        balance = maximum(abs.((gain-total,total-fromsolid,fromsolid-tofluid,tofluid-gain)))/abs(total)
        worst_balance = max(worst_balance,balance)
        push!(history,(m*ds,bulk+h.tin,ti+h.tin,te+h.tin,local_nu,ext_rate,total,fromsolid,tofluid,gain))
    end
    if !(worst_balance<=1e-8 && worst_linear<=1e-10 && worst_contact<=1e-8)
        invalid("열수지 $worst_balance, 선형계 $worst_linear, 계면 $worst_contact 중 잔차 한도 초과")
    end
    _,bulk,ti,te,nu,ext_rate,_,_,_,gain = last(history)
    trace = wall_traces(sol,sys,temp,h)
    # 온도장만 이용한다. 계면 반력과 외벽 열량률은 투영식에 들어가지 않는다.
    fluid_fit = wall_projected_gradient(strip.points,sol.mesh.cells,temp,sol.mesh.wall,h.k)
    solid_fit = wall_projected_gradient(strip.points,strip.wallcells,temp,sol.mesh.wall,h.body.conductivity)
    projection = (fromfluid=fluid_fit.flux,fromsolid=solid_fit.flux)
    row = Dict{String,Any}("steps"=>steps,"layers"=>layers,"solid_elements"=>length(strip.wallcells),
        "thermal_nodes"=>length(temp),"fluid_nodes"=>strip.nf,"Pe"=>pe,"inlet_K"=>h.tin,
        "outer_perimeter_m"=>offset.perimeter,"solid_area_m2"=>offset.area,"iterations"=>iterations,
        "bulk_out_K"=>bulk,"interface_mean_out_K"=>ti,"outer_mean_out_K"=>te,"Nu_out"=>nu,
        "wall_drop_out_K"=>te-ti,"heat_input_W"=>total,"solid_to_interface_W"=>fromsolid,
        "interface_to_fluid_W"=>tofluid,"enthalpy_change_W"=>gain,"max_balance_relative"=>worst_balance,
        "max_linear_relative"=>worst_linear,"max_contact_relative"=>worst_contact,
        "outlet_interface_W_m"=>sum(qf),"outlet_external_W_m"=>ext_rate,
        "projected_fluid_W_m"=>dot(projection.fromfluid,sol.lengths),
        "projected_solid_W_m"=>dot(projection.fromsolid,sol.lengths),
        "projection_relative"=>max(fluid_fit.residual,solid_fit.residual),
        "gradient_fluid_W_m"=>dot(trace.fromfluid,sol.lengths),
        "gradient_solid_W_m"=>dot(trace.fromsolid,sol.lengths))
    if layers>=2 && iseven(layers)
        row["midwall_W_m"] = wall_midline_power(strip,temp,h.body.conductivity)
    end
    if !isnothing(developed)
        row["Nu_developed"] = developed.nu
        row["wall_resistance_mK_W"] = developed.resistance
        row["developed_relative"] = developed.rel
    end
    return (;sys,row,history,developed,qf,qs,trace,temperature=temp.+h.tin,projection)
end

function wall_stable(levels)
    keys = ["Nu_out","heat_input_W","wall_drop_out_K"]
    if haskey(last(levels)["thermal"],"Nu_developed")
        append!(keys,["Nu_developed","wall_resistance_mK_W"])
    end
    for key in keys
        vals = [r["thermal"][key] for r in levels]
        ratio = abs.(diff(vals))./abs(last(vals))
        if !(ratio[2]<=.02 && ratio[2]<=max(ratio[1],1e-9))
            return false
        end
    end
    return true
end
