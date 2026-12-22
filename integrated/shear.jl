function shear_report(sol)
    io = IOBuffer()
    r = sol.final.row
    g = sol.g
    println(io,"Nuri · 직선 관로의 벽 전단과 동력 수지")
    println(io,sol.ok ? "적분량 격자 기준 통과" : "격자 기준 미달 · 정량 사용 보류")
    println(io,"전도도 ",sol.checks["conductance_stable"],"   직접 벽력 ",sol.checks["direct_stable"],
        "   열전달 ",isnothing(sol.thermal) ? "미요청" : string(sol.checks["thermal_stable"]))
    println(io,"길이 ",num(g.L)," m   단면적 ",num(g.area)," m²   수력직경 ",num(g.diameter)," m")
    println(io,"흐름축 ",vecfmt(sol.checks["geometry"]["flow_direction"]),"   Re ",num(r["Re"]))
    println(io,"기준축 유량 ",num(r["flow_m3_s"])," m³/s   압력차 ",num(r["pressure_drop_Pa"])," Pa")
    println(io,"요소 수 / 이차 절점 / 직접 전단 적분 [N] / 직접 오차 [%] / 반력 상대 잔차")
    for row in sol.checks["levels"]
        @printf(io,"%6d  %6d   % .9e   %.6g   %.3g\n",row["cells"],row["nodes"],row["direct_N"],100row["direct_relative"],row["reaction_relative"])
    end
    println(io,"압력 힘 ",num(r["pressure_force_N"])," N   벽 반력 ",num(r["reaction_N"])," N")
    println(io,"압력 일률 ",num(r["power_W"])," W   점성 소산 ",num(r["dissipation_W"])," W")
    println(io,"직접 전단은 벽에서의 속도 미분만 적분합니다. 반력은 구속 절점의 잔차입니다.")
    if !isempty(sol.checks["geometry"]["reflex_nodes"])
        println(io,"재진입점 첫 변 길이 ",num(1e6r["first_edge_m"])," µm   첫 변 평균 최대 ",num(r["corner_first_abs_Pa"])," Pa")
        println(io,"모서리로 갈수록 전단이 증가할 수 있습니다. 이 값을 재료의 설계 최대치로 쓰지 마세요.")
    end
    if !isnothing(sol.thermal)
        h = sol.thermal.row
        println(io,"\n균일 벽 열유속 · 유입 온도 균일 · 열 입구 발달")
        println(io,"Pe ",num(h["Pe"]),"   혼합 온도 ",num(h["inlet_K"])," → ",num(h["bulk_out_K"])," K")
        println(io,"출구 둘레 평균 벽 온도 ",num(h["wall_mean_out_K"])," K   출구 Nu ",num(h["Nu_out"]))
        println(io,"별도 완전 열발달 Nu ",num(h["Nu_developed"]),"   열량률 ",num(h["heat_input_W"])," W")
        println(io,"엔탈피 변화율 ",num(h["enthalpy_change_W"])," W   최대 열수지 상대 잔차 ",num(h["max_balance_relative"]))
        println(io,"축 전도·부력·점성 발열·고체 벽·열팽창은 제외합니다.")
    end
    println(io,"정상 완전발달 층류, 일정 물성, 정지 무미끄럼 벽. 국소 최대 전단과 곡면 근사 오차는 미인증입니다.")
    return String(take!(io))
end

function shear_tables(dir,sol)
    (;final,thermal,g) = sol
    (;sys,mesh,u) = final
    open(joinpath(dir,"nodes.csv"),"w") do io
        println(io,"id,x_m,y_m,u_m_s,wall,reaction_N")
        for (i,(x,y)) in pairs(sys.points)
            println(io,join((i,x,y,u[i],sys.fixed[i],sys.fixed[i] ? final.reactions[i] : 0.),","))
        end
    end
    open(joinpath(dir,"elements.csv"),"w") do io
        println(io,"i,j,k,ij,jk,ki")
        for nodes in sys.elements
            println(io,join(nodes,","))
        end
    end
    open(joinpath(dir,"wall.csv"),"w") do io
        println(io,"i,j,length_m,direct_Pa,direct_N")
        for (m,(i,j)) in pairs(mesh.wall)
            width = final.lengths[m]
            tau = final.shear[m]
            println(io,join((i,j,width,tau,width*tau*g.L),","))
        end
    end
    if isnothing(thermal)
        return
    end
    open(joinpath(dir,"stations.csv"),"w") do io
        println(io,"s_from_inlet_m,bulk_K,perimeter_mean_K,Nu,input_W,enthalpy_W")
        for row in thermal.history
            println(io,join(row,","))
        end
    end
    open(joinpath(dir,"temperature.csv"),"w") do io
        println(io,"id,outlet_K,developed_minus_bulk_K,capacity_rate_W_K,wall_length_m")
        for i in eachindex(thermal.outlet)
            println(io,join((i,thermal.outlet[i],thermal.shape[i],thermal.mass[i],thermal.wall[i]),","))
        end
    end
end

# 단면 채움색은 출구 온도 또는 축속력, 외곽 색은 직접 전단 절댓값이다.
function shear_figure(dir,sol)
    (;mesh,shear) = sol.final
    x,y = first.(mesh.points),last.(mesh.points)
    scale = min(495/(maximum(x)-minimum(x)),440/(maximum(y)-minimum(y)))
    sx = round.(292 .+ (x.-(maximum(x)+minimum(x))/2).*scale;digits=3)
    sy = round.(315 .- (y.-(maximum(y)+minimum(y))/2).*scale;digits=3)
    hasheat = !isnothing(sol.thermal)
    field = hasheat ? sol.thermal.outlet : abs.(sol.final.u[1:length(x)])
    lo,hi = extrema(field)
    peak = maximum(abs,shear)
    function color(value,hot)
        t = clamp(value,0.,1.)
        a,b = hot ? ((250,192,63),(157,15,55)) : ((228,245,247),(16,77,133))
        rgb = ntuple(i->round(Int,a[i]+t*(b[i]-a[i])),3)
        return @sprintf("#%02x%02x%02x",rgb...)
    end
    open(joinpath(dir,"section.svg"),"w") do io
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="620" viewBox="0 0 1000 620">
        <rect width="1000" height="620" fill="#f4f8fa"/>
        <g font-family="Malgun Gothic,sans-serif" fill="#14334c" font-size="17">""")
        label(x,y,t,size=17) = println(io,"<text x=\"$x\" y=\"$y\" font-size=\"$size\">$t</text>")
        label(38,43,"직관 단면  |  직접 벽 전단과 "*(hasheat ? "출구 온도" : "축속력"),25)
        label(38,72,"실제 다각형 · 국소 좌표  +x 오른쪽, +y 위쪽")
        for tri in mesh.cells
            mean = sum(field[i] for i in tri)/3
            fill = color((mean-lo)/max(hi-lo,eps()),false)
            pts = join((string(sx[i],",",sy[i]) for i in tri)," ")
            println(io,"<polygon points=\"$pts\" fill=\"$fill\" stroke=\"$fill\" stroke-width=\"0.6\"/>")
        end
        for (m,(i,j)) in pairs(mesh.wall)
            stroke = color(abs(shear[m])/peak,true)
            println(io,"<path d=\"M$(sx[i]) $(sy[i]) L$(sx[j]) $(sy[j])\" stroke=\"$stroke\" stroke-width=\"6\" stroke-linecap=\"round\"/>")
        end
        for k in sol.checks["geometry"]["reflex_nodes"]
            println(io,"<circle cx=\"$(sx[k])\" cy=\"$(sy[k])\" r=\"11\" stroke=\"#162736\" stroke-width=\"2\" fill=\"none\"/>")
        end
        label(603,126,hasheat ? "단면  ·  출구 온도 [K]" : "단면  ·  축속력 [m/s]",19)
        label(603,246,"벽  ·  직접 전단 크기 [Pa]",19)
        for (y,hot) in ((146,false),(266,true)), i in 0:99
            fill = color(i/99,hot)
            println(io,"<rect x=\"$(604+3i)\" y=\"$y\" width=\"3.2\" height=\"19\" fill=\"$fill\"/>")
        end
        label(603,191,num(lo))
        label(835,191,num(hi))
        label(603,311,"0")
        label(817,311,num(peak))
        label(603,376,"직접 벽력 오차  [%]",19)
        for (i,r) in pairs(sol.checks["levels"])
            label(603,382+i*35,string(r["cells"])*" 요소")
            label(772,382+i*35,num(r["direct_relative"]*100))
        end
        label(38,589,"외곽은 변별 평균입니다. 원 표시가 있는 재진입점의 최대 전단은 미인증입니다.")
        println(io,"</g></svg>")
    end
end

function run_shear(path,table,destination)
    sol = F.solve_shear3d(path,table)
    mkpath(destination)
    dir = mktempdir(destination;prefix="nuri-",cleanup=false)
    save_table(joinpath(dir,"checks.toml"),sol.checks)
    shear_tables(dir,sol)
    shear_figure(dir,sol)
    text = shear_report(sol)
    write(joinpath(dir,"report.txt"),text)
    println(text,"결과 폴더 ",dir)
    return sol.ok ? 0 : 2
end
