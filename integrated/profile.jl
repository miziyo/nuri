function profile_report(sol)
    g,r = sol.g,sol.final.row
    info = sol.checks["geometry"]
    io = IOBuffer()
    println(io,"Nuri · 실제 다각형 단면의 정상 완전발달 층류")
    println(io,sol.ok ? "단면 전도도 격자 기준 통과" : "단면 전도도 미수렴 · 정량 사용 보류")
    println(io,"닫힌 유체 STL  ",g.facets,"면   외곽 ",length(g.poly),"점   ",g.binary ? "이진" : "ASCII")
    println(io,"기준축 ",vecfmt(g.axis),"    실제 흐름 ",vecfmt(info["flow_direction"]))
    println(io,"입구 도심 [m] ",vecfmt(info["inlet_centroid_m"]),"    출구 도심 [m] ",vecfmt(info["outlet_centroid_m"]))
    println(io,"길이 ",num(g.L)," m    면적 ",num(g.area)," m²    젖은 둘레 ",num(g.perimeter)," m    수력직경 ",num(g.diameter)," m")
    println(io,"기준축 유량 ",num(r["flow_m3_s"])," m³/s    기점−종점 압력차 ",num(r["pressure_drop_Pa"])," Pa    Re ",num(r["Re"]))
    println(io,"평균 속도 ",num(r["mean_m_s"])," m/s    도심 ",r["has_centroid"] ? num(r["centroid_m_s"])*" m/s" : "유체 밖","    최대 속력 표본 ",num(r["peak_abs_m_s"])," m/s")
    println(io,"축 압력 힘 ",num(r["pressure_force_N"])," N    벽 반력 ",num(r["wall_force_N"])," N    평균 벽 전단 ",num(r["wall_mean_Pa"])," Pa")
    println(io,"압력 일률 ",num(r["power_W"])," W    점성 소산 ",num(r["dissipation_W"])," W")
    println(io,"힘 상대 잔차 ",num(r["force_relative"]),"    동력 상대 잔차 ",num(r["work_relative"]))
    println(io,"요소 수 / 유량 [m³/s] / 압력차 [Pa] / 벽 기울기 적분 오차 [%]")
    for row in sol.checks["levels"]
        @printf(io,"%6d   %.9g   %.9g   %.4f\n",row["cells"],row["flow_m3_s"],row["pressure_drop_Pa"],100row["gradient_relative"])
    end
    println(io,"전도도 변화율 ",vecfmt(sol.checks["relative_changes"]),"   관측 차수 ",num(sol.checks["observed_order"]))
    println(io,"경고  벽 반력은 약형 수지입니다. 직접 기울기의 벽 전단과 국소 최대값은 미인증입니다.")
    println(io,"단면 모양은 STL 그대로입니다. 원래 CAD 곡선과의 차이는 격자 판정에 포함되지 않습니다.")
    println(io,"정지 무미끄럼 벽 · 일정 물성 · 비압축성 뉴턴 유체. 입구 발달·난류·국부 손실·열·구조 제외.")
    return String(take!(io))
end

function profile_tables(dir,sol)
    (;g,final) = sol
    (;u,mesh,weights,fixed,reaction) = final
    open(joinpath(dir,"nodes.csv"),"w") do io
        println(io,"id,x_m,y_m,wall,dual_area_m2,u_m_s,flux_m3_s,wall_reaction_N_m")
        for (i,(x,y)) in pairs(mesh.points)
            println(io,join((i,x,y,fixed[i],weights[i],u[i],weights[i]*u[i],fixed[i] ? reaction[i] : 0.),","))
        end
    end
    open(joinpath(dir,"triangles.csv"),"w") do io
        println(io,"id,i,j,k,area_m2,mean_m_s,flow_m3_s")
        for (m,t) in pairs(mesh.cells)
            area,_ = F.profile_gradient(mesh.points,t)
            mean = sum(u[i] for i in t)/3
            println(io,join((m,t...,area,mean,area*mean),","))
        end
    end
    open(joinpath(dir,"wall.csv"),"w") do io
        println(io,"i,j,length_m,gradient_shear_Pa,gradient_force_N")
        for (m,(i,j)) in pairs(mesh.wall)
            length_m = norm(mesh.points[j].-mesh.points[i])
            shear = final.shear[m]
            println(io,join((i,j,length_m,shear,shear*length_m*g.L),","))
        end
    end
    open(joinpath(dir,"stations.csv"),"w") do io
        println(io,"s_m,cx_m,cy_m,cz_m,pressure_gauge_Pa,mean_m_s,ux_m_s,uy_m_s,uz_m_s,flow_m3_s")
        r = final.row
        for i in 0:10
            s = g.L*(i/10)
            dp = r["pressure_drop_Pa"]
            pressure = max(0.,dp)-dp*(i/10)
            v = r["mean_m_s"]
            println(io,join((s,(g.origin+s*g.axis)...,pressure,v,(v*g.axis)...,r["flow_m3_s"]),","))
        end
    end
end

function profile_plot(dir,sol)
    mesh,u = sol.final.mesh,sol.final.u
    x,y = first.(mesh.points),last.(mesh.points)
    scale = min(575/(maximum(x)-minimum(x)),405/(maximum(y)-minimum(y)))
    sx = round.(320 .+ (x.-(maximum(x)+minimum(x))/2).*scale;digits=2)
    sy = round.(302 .- (y.-(maximum(y)+minimum(y))/2).*scale;digits=2)
    peak = maximum(abs,u)
    color(t) = @sprintf("#%02x%02x%02x",round(Int,22+222t),round(Int,63+131sqrt(t)),round(Int,109+115sinpi(t)-51t))
    open(joinpath(dir,"section.svg"),"w") do io
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 570" width="960" height="570">
        <rect width="960" height="570" fill="#f4f7fb"/><g fill="#173653" font-family="Malgun Gothic, sans-serif" font-size="18">
        <text x="32" y="45" font-size="25" font-weight="bold">단면 속력  |  완전발달 층류</text>
        <text x="32" y="75">요소 평균 · 가로 +x, 세로 +y · 도심 기준 국소 좌표</text>""")
        for tri in mesh.cells
            fill = color(sum(abs(u[i]) for i in tri)/(3peak))
            pts = join((string(sx[i],",",sy[i]) for i in tri)," ")
            println(io,"<polygon points=\"",pts,"\" fill=\"",fill,"\" stroke=\"",fill,"\" stroke-width=\"0.6\"/>")
        end
        for (i,j) in mesh.wall
            println(io,"<path d=\"M",sx[i]," ",sy[i]," L",sx[j]," ",sy[j],"\" stroke=\"#0e2841\" stroke-width=\"2\"/>")
        end
        for i in 0:99
            println(io,"<rect x=\"670\" y=\"",120+2i,"\" width=\"30\" height=\"2.1\" fill=\"",color(1-i/99),"\"/>")
        end
        r = sol.final.row
        for (h,label) in [(115,"속력 [m/s]"),(147,num(peak)),(320,"0 · 무미끄럼 벽"),(375,"Re  "*num(r["Re"])),(410,"길이  "*num(sol.g.L)*" m"),(445,"Δp  "*num(r["pressure_drop_Pa"])*" Pa"),(480,"Q  "*num(r["flow_m3_s"])*" m³/s")]
            println(io,"<text x=\"713\" y=\"",h,"\">",label,"</text>")
        end
        println(io,"<text x=\"32\" y=\"548\">기준축 ",vecfmt(sol.g.axis),"   ·   ",r["flow_m3_s"]>0 ? "정방향" : "역방향","   ·   국소 최대값 미인증</text></g></svg>")
    end
end

function run_profile(path,table,destination)
    sol = F.solve_profile3d(path,table)
    mkpath(destination)
    dir = mktempdir(destination;prefix="nuri-",cleanup=false)
    save_table(joinpath(dir,"checks.toml"),sol.checks)
    profile_tables(dir,sol)
    profile_plot(dir,sol)
    report = profile_report(sol)
    write(joinpath(dir,"report.txt"),report)
    println(report,"결과 폴더 ",dir)
    return sol.ok ? 0 : 2
end
