function wallcht_report(sol)
    t = sol.thermal.row
    info = sol.checks
    io = IOBuffer()
    println(io,"Nuri · 비원형 직관의 유체와 유한 두께 고체벽")
    println(io,sol.ok ? "적분량과 평균 온도차의 격자 기준 통과" : "격자 기준 미달 · 정량 사용 보류")
    println(io,"전도도 ",info["conductance_stable"],"   직접 벽력 ",info["direct_stable"],"   열전달 ",info["thermal_stable"])
    println(io,"길이 ",num(sol.g.L)," m   흐름축 ",vecfmt(info["geometry"]["flow_direction"]),"   두께 ",num(1000info["input"]["wall"]["thickness_m"])," mm")
    println(io,"유량 ",num(sol.final.row["flow_m3_s"])," m³/s   압력차 ",num(sol.final.row["pressure_drop_Pa"])," Pa   Re ",num(sol.final.row["Re"]),"   Pe ",num(t["Pe"]))
    println(io,"유체 요소 / 고체 요소 / 두께 층 / 축 구간 / 열량률 [W] / 벽 온도차 [K] / 출구 Nu")
    for row in info["levels"]
        h = row["thermal"]
        @printf(io,"%6d  %6d  %3d  %3d  %.8g  %.8g  %.8g\n",row["cells"],h["solid_elements"],h["layers"],h["steps"],h["heat_input_W"],h["wall_drop_out_K"],h["Nu_out"])
    end
    println(io,"실제 유입 온도 ",num(t["inlet_K"])," K   혼합 출구 ",num(t["bulk_out_K"])," K")
    println(io,"출구 계면 평균 ",num(t["interface_mean_out_K"])," K   외벽 평균 ",num(t["outer_mean_out_K"])," K")
    println(io,"외부 → 고체 ",num(t["heat_input_W"])," W   고체 → 계면 ",num(t["solid_to_interface_W"])," W")
    println(io,"계면 → 유체 ",num(t["interface_to_fluid_W"])," W   엔탈피 증가율 ",num(t["enthalpy_change_W"])," W")
    println(io,"최대 상대 잔차  열수지 ",num(t["max_balance_relative"]),"   계면 ",num(t["max_contact_relative"]))
    if haskey(t,"Nu_developed")
        println(io,"별도 완전 열발달 Nu ",num(t["Nu_developed"]),"   벽 평균 열저항 ",num(t["wall_resistance_mK_W"])," m·K/W")
    end
    println(io,"출구 계면의 단위 길이당 열량률 [W/m]  약형 ",num(t["outlet_interface_W_m"]),"   유체 미분 ",num(t["gradient_fluid_W_m"]),"   고체 미분 ",num(t["gradient_solid_W_m"]))
    println(io,"출구 계면 L² 투영 [W/m]  유체 ",num(t["projected_fluid_W_m"]),"   고체 ",num(t["projected_solid_W_m"]))
    midwall = [row["thermal"]["midwall_W_m"] for row in info["levels"]]
    changes = diff(midwall)
    contracting = sign(changes[1])==sign(changes[2]) && abs(changes[2])<abs(changes[1])
    note = contracting ? "" : "  주의 · 변화폭의 단조 감소 미확인"
    println(io,"출구 벽 중심선 적분 [W/m]  거친 격자부터 ",join(num.(midwall)," → "),note)
    println(io,"중심선 값은 열원과 축 전도가 없는 벽의 둘레 적분에만 해당합니다.")
    estimates = info["gradient_extrapolation"]
    for (side,label) in (("fluid","유체"),("solid","고체"))
        item = estimates[side]
        warning = item["monotone_contracting"] ? "" : "  주의 · 단조 수렴 미확인"
        println(io,"출구 ",label," 기울기 적분의 단면·축 1차 외삽 추정 [W/m] ",
                num(item["estimate_W_m"]),warning)
    end
    println(io,"외삽은 격자 간격이 0일 때의 참고값입니다. 최종 격자 열수지 판정에는 쓰지 않습니다.")
    println(io,"투영은 물질별 온도 기울기에서 독립적으로 구합니다. 국소 최대 열유속은 미인증입니다.")
    println(io,"정상 완전발달 속도, 열 입구 발달, 완전 열접촉, 일정 물성. 양쪽 축 전도·접촉저항·구조 제외.")
    println(io,"주의  계면 수지는 조립 잔차입니다. 직접 미분 열유속과 모서리의 국소 최대 온도·전단은 미인증입니다.")
    return String(take!(io))
end

function wallcht_tables(dir,sol)
    # 속도와 전단은 직전 배포의 표 형식을 유지한다.
    shear_tables(dir,(;final=sol.final,thermal=nothing,g=sol.g))
    t = sol.thermal
    sys = t.sys
    mesh = sys.strip
    open(joinpath(dir,"thermal_nodes.csv"),"w") do io
        println(io,"id,x_m,y_m,out_K,capacity_W_K,inner_m,outer_m,developed_minus_bulk_K")
        for (i,(x,y)) in pairs(mesh.points)
            h = isnothing(t.developed) ? "" : t.developed.theta[i]
            inner = i<=mesh.nf ? sys.inner[i] : 0.
            println(io,join((i,x,y,t.temperature[i],sys.capacity[i],inner,sys.outer[i],h),","))
        end
    end
    open(joinpath(dir,"solid.csv"),"w") do io
        println(io,"i,j,k")
        for tri in mesh.wallcells
            println(io,join(tri,","))
        end
    end
    open(joinpath(dir,"interface.csv"),"w") do io
        println(io,"id,solid_out_W_m,fluid_in_W_m")
        for (k,id) in pairs(mesh.ring)
            println(io,join((id,t.qs[k],t.qf[k]),","))
        end
    end
    open(joinpath(dir,"gradients.csv"),"w") do io
        println(io,"i,j,length_m,fluid_W_m2,solid_W_m2")
        for (k,(i,j)) in pairs(sol.final.mesh.wall)
            println(io,join((i,j,sol.final.lengths[k],t.trace.fromfluid[k],t.trace.fromsolid[k]),","))
        end
    end
    open(joinpath(dir,"projected_gradients.csv"),"w") do io
        println(io,"i,j,length_m,fluid_W_m2,solid_W_m2")
        for (edge,(i,j)) in pairs(sol.final.mesh.wall)
            println(io,join((i,j,sol.final.lengths[edge],t.projection.fromfluid[edge],t.projection.fromsolid[edge]),","))
        end
    end
    open(joinpath(dir,"outer.csv"),"w") do io
        println(io,"i,j")
        for (i,j) in mesh.exterior
            println(io,i,",",j)
        end
    end
    open(joinpath(dir,"stations.csv"),"w") do io
        println(io,"s_m,bulk_K,interface_K,outer_K,Nu,external_W_m,external_W,solid_out_W,fluid_in_W,enthalpy_W")
        for line in t.history
            println(io,join(line,","))
        end
    end
end

function wallcht_plot(dir,sol)
    t = sol.thermal
    strip = t.sys.strip
    x,y = first.(strip.points),last.(strip.points)
    scale = min(496/(maximum(x)-minimum(x)),418/(maximum(y)-minimum(y)))
    sx = round.(290 .+ (x.-(maximum(x)+minimum(x))/2).*scale;digits=2)
    sy = round.(313 .- (y.-(maximum(y)+minimum(y))/2).*scale;digits=2)
    lo,hi = extrema(t.temperature)
    function color(z)
        d = clamp(z,0.,1.)
        a,b = d<.5 ? ((22,80,136),(66,186,175)) : ((66,186,175),(252,175,56))
        w = d<.5 ? 2d : 2d-1
        rgb = ntuple(i->round(Int,a[i]+w*(b[i]-a[i])),3)
        return @sprintf("#%02x%02x%02x",rgb...)
    end
    open(joinpath(dir,"section.svg"),"w") do io
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" width="1150" height="650" viewBox="0 0 1150 650">
        <rect width="1150" height="650" fill="#f5f8fa"/>
        <g font-family="Malgun Gothic,sans-serif" fill="#10324d" font-size="17">""")
        label(x,y,v,size=17) = println(io,"<text x=\"$x\" y=\"$y\" font-size=\"$size\">$v</text>")
        line(p,c,w) = println(io,"<path d=\"$p\" fill=\"none\" stroke=\"$c\" stroke-width=\"$w\"/>")
        label(35,47,"출구 단면  |  유체와 고체벽 온도 [K]",24)
        label(35,77,"흰 선은 유체와 고체의 접촉면입니다.")
        for cells in (sol.final.mesh.cells,strip.wallcells), tri in cells
            tm = sum(t.temperature[i] for i in tri)/3
            fill = color((tm-lo)/max(hi-lo,eps()))
            pts = join((string(sx[i],",",sy[i]) for i in tri)," ")
            println(io,"<polygon points=\"$pts\" fill=\"$fill\" stroke=\"$fill\" stroke-width=\".55\"/>")
        end
        for (edges,c,w) in ((strip.exterior,"#15314b",2),(sol.final.mesh.wall,"#ffffff",2)), (i,j) in edges
            line("M$(sx[i]) $(sy[i]) L$(sx[j]) $(sy[j])",c,w)
        end
        for i in 0:99
            fill = color(i/99)
            println(io,"<rect x=\"$(80+4i)\" y=\"556\" width=\"4.2\" height=\"16\" fill=\"$fill\"/>")
        end
        label(80,597,num(lo))
        label(410,597,num(hi))
        label(612,47,"입구부터의 평균 온도 [K]",24)
        low = min(t.row["inlet_K"],minimum(min(r[2],r[3],r[4]) for r in t.history))
        high = max(t.row["inlet_K"],maximum(max(r[2],r[3],r[4]) for r in t.history))
        for i in 0:4
            y0 = 441-75i
            label(589,y0+6,@sprintf("%.3f",low+(high-low)*i/4),14)
            line("M655 $y0 H1090","#c7d6dd",1)
        end
        label(647,469,"0",15)
        label(960,469,"거리 "*num(sol.g.L)*" m",15)
        for (id,c,title) in ((2,"#1e5c9a","유체 혼합"),(3,"#047e72","계면"),(4,"#b05a09","외벽"))
            data = [(r[1],r[id]) for r in t.history]
            if id==2
                pushfirst!(data,(0.,t.row["inlet_K"]))
            end
            pts = join((string(round(655+435s/sol.g.L;digits=2)," ",round(441-300*(v-low)/(high-low);digits=2)) for (s,v) in data)," L")
            line("M"*pts,c,3)
            y0 = 507+32*(id-2)
            line("M664 $y0 H700",c,4)
            label(717,y0+6,title*"   "*num(last(data)[2])*" K")
        end
        label(35,632,"단면은 요소 평균입니다. 국소 최대 온도와 열유속은 미인증입니다.",15)
        println(io,"</g></svg>")
    end
end

function run_wallcht(path,table,destination)
    sol = F.solve_wallcht3d(path,table)
    mkpath(destination)
    dir = mktempdir(destination;prefix="nuri-",cleanup=false)
    save_table(joinpath(dir,"checks.toml"),sol.checks)
    wallcht_tables(dir,sol)
    wallcht_plot(dir,sol)
    text = wallcht_report(sol)
    write(joinpath(dir,"report.txt"),text)
    println(text,"결과 폴더 ",dir)
    return sol.ok ? 0 : 2
end
