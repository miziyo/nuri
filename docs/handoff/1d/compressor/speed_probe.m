function speed_probe(folder, cases)
% 513a 정격 초기화의 열교환기 상태를 읽는다. 냉매는 공통 물 물성표를 사용한다.
if nargin < 1
    folder=fullfile(fileparts(mfilename('fullpath')),'..','data');
end
if nargin < 2
    cases=1:5;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
% 냉방 부하[W], 냉방 COP, 기계 효율, 응축·증발 압력[Pa], 과냉·과열[K]
ratings=[100 3 .95 200000 100000 5 10
         60 4 .90 200000 100000 5 10
         120 5 1 200000 100000 5 10
         150 4 .92 250000 90000 6 12
         90 3.5 .97 180000 105000 4 8];
for k=cases
    run_cycle(folder,k,ratings(k,:));
end
end

function run_cycle(folder,k,rating)
[~,tag]=fileparts(tempname);
model=['nuri513a_' tag];
new_system(model);
cleanup=onCleanup(@() close_system(model,0));
num=@(x)sprintf('%.17g',x);
table=two_phase_basic_models('P1');
ports={'n0','n1','n2','n3','f'};
domain='fluids.two_phase_fluid.thermodynamic_cycles.enum.RefrigerationCycleFluidDomain.Gas';
params={'cond_domain',domain,'evap_domain',domain,'evap_T_in_nominal','420','cond_T_in_nominal','293.15',...
    'Q_evap_nominal',num(rating(1)),'Q_evap_nominal_unit','W','COP_nominal',num(rating(2)),...
    'comp_eta_m',num(rating(3)),'p_cond_nominal',num(rating(4)),'p_cond_nominal_unit','Pa',...
    'p_evap_nominal',num(rating(5)),'p_evap_nominal_unit','Pa',...
    'delta_T_sub_nominal',num(rating(6)),'delta_T_sup_nominal',num(rating(7)),...
    'cond_mdot_nominal','0.1','evap_mdot_nominal','0.1'};
blocks={{'fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)',table.blocks{1}.params,{'f'},{'R1'},{},[]}};
add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/drive'],'constant','1');
for j=1:4
    T=293.15;
    if j>2
        T=420;
    end
    pressure=101325-mod(j-1,2)*1000;
    spec={'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_temperature',num(T),'reservoir_temperature_unit','K',...
        'reservoir_pressure',num(pressure),'reservoir_pressure_unit','Pa'};
    blocks{end+1}={'fl_lib/Gas/Elements/Reservoir (G)',spec,ports(j),{'L1'},{},[]};
end
lib='SimscapeFluids_lib/Two-Phase Fluid/Thermodynamic Cycles/System-Level Refrigeration Cycle (2P)';
selectors={'L3','L4','R5','R6','L1'};
units={'W','W','W','kg/s'};
blocks{end+1}={lib,params,ports,selectors,{'drive'},1:numel(units)};
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end

set_param(model,'StopTime','0.001','OutputTimes','linspace(0,0.001,101)','MinStepSizeMsg','error',...
 'SimscapeLogType','all','SimscapeLogName','simlog');

set_param(model,'StopTime','0','OutputOption','RefineOutputTimes','Refine','1','Solver','ode23t');
for speed=[1 0.5 1.25 0]
    set_param([model '/drive'],'constant',num(speed));
    fprintf('RUN S=%.2g\n',speed)
    try
        out=sim(model,'TimeOut',60);
        node=out.simlog.b6;
        comp=node.compressor;
        data=[speed comp.p_in.series.values('Pa') comp.p_out.series.values('Pa') ...
            comp.h_in.series.values('J/kg') comp.h_out.series.values('J/kg') ...
            comp.mdot.series.values('kg/s') comp.eta_v.series.values out.yout(1,3)];
        assert(all(isfinite(data),'all'));
        fprintf('OK %.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g\n',data);
        writematrix(data,fullfile(folder,sprintf('speed_%03d.csv',speed*100)));
    catch err
        fprintf('ERR %.3g %s\n',speed,getReport(err,'extended','hyperlinks','off'));
    end
end
end
