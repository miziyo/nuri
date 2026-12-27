function simscape_lib_fluid_systems_508b_tlg(waterFile, outputFile)
% 열액체와 기체의 시스템 수준 열교환기에서 정상 열전달률 [W]을 잰다.
% 물성표는 export_tlg_water.jl로 만든다. 출력은 새 파일이어야 한다.
if isfile(outputFile) || isfolder(outputFile)
    error('기존 경로에 덮어쓸 수 없습니다.')
end
D = readmatrix(waterFile);
assert(isequal(size(D),[132,9]) && all(isfinite(D(:))))
tlset = water_setup(D);
file = fopen(outputFile,'w','n','UTF-8');
if file < 0
    error('새 출력 파일을 열 수 없습니다.')
end
finalize = onCleanup(@() fclose(file));
original = pwd;
folder = tempname;
mkdir(folder)
cd(folder)
restore = onCleanup(@() cd(original));
load_system('fl_lib')
load_system('SimscapeFluids_lib')
load_system('nesl_utility')
% 각 행은 열액체와 기체의 유량 [kg/s] 및 입구 온도 [K]이다.
names={'nominal_counter','tl_half','g_half','both_half','tl_fast','g_fast','hotter','cooler','reverse_both','ten_percent','five_percent','one_percent'};
inputs=[0.10 -0.10 333.15 293.15
        0.05 -0.10 333.15 293.15
        0.10 -0.05 333.15 293.15
        0.05 -0.05 333.15 293.15
        0.15 -0.10 333.15 293.15
        0.10 -0.15 333.15 293.15
        0.10 -0.10 353.15 303.15
        0.10 -0.10 313.15 293.15
       -0.10  0.10 333.15 293.15
        0.01 -0.10 333.15 293.15
        0.10 -0.005 333.15 293.15
        0.001 -0.10 333.15 293.15];
fprintf(file,'tag,params,in_m1,in_m2,in_pin1_MPa,in_pin2_MPa,in_dp1_MPa,in_dp2_MPa,in_T1_K,in_T2_K,stop_event,stop_time,Q1_W,Q2_W,drift1_W,drift2_W\n');
for i=1:size(inputs,1)
    c.med={'TL','G'};
    c.p=[0.101325,0.101325];
    c.dp=[0.01,0.001];
    c.m=inputs(i,1:2);
    c.T=inputs(i,3:4);
    c.stop=300;
    if min(abs(c.m)) < 0.003
        c.stop = 6500;
    elseif min(abs(c.m)) < 0.015
        c.stop = 1800;
    end
    result = probe_case(c,tlset);
    assert(strcmp(result.stop_event,'ReachedStopTime'))
    assert(all(isfinite([result.PS3, result.PS4, ...
        result.PS3_drift_last10pct, result.PS4_drift_last10pct])))
    fprintf(file,'%s,,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%s,%.12g,%.16g,%.16g,%.12g,%.12g\n',...
           names{i},c.m,c.p,c.dp,c.T,result.stop_event,result.stop_time,result.PS3,result.PS4,...
           result.PS3_drift_last10pct,result.PS4_drift_last10pct);
    fprintf('%s Q1 = %.10g W, Q2 = %.10g W\n',names{i},result.PS3,result.PS4)
end
end

function tl = water_setup(D)
temperatures = unique(D(:,1));
pressures = unique(D(:,2));
nT = numel(temperatures);
nP = numel(pressures);
assert(nT == 11 && nP == 12)
assert(isequal(D(:,1),repmat(temperatures,nP,1)))
assert(isequal(D(:,2),repelem(pressures,nT)))
G = @(k) reshape(D(:,k), nT, nP);
ms = @(x) mat2str(x,17);
tl = {'table_dimensions','foundation.enum.table_dimensions_TL.two_dimensional', ...
    'T_TLU',ms(temperatures),'T_TLU_unit','K', ...
    'p_TLU',ms(pressures'/1e6),'p_TLU_unit','MPa', ...
    'rho_TLU',ms(G(3)),'rho_TLU_unit','kg/m^3', ...
    'beta_TLU',ms(G(4)),'beta_TLU_unit','Pa', ...
    'alpha_TLU',ms(G(5)),'alpha_TLU_unit','1/K', ...
    'u_TLU',ms(G(6)),'u_TLU_unit','J/kg', ...
    'cp_TLU',ms(G(7)),'cp_TLU_unit','J/(kg*K)', ...
    'nu_TLU',ms(G(8)),'nu_TLU_unit','m^2/s', ...
    'k_TLU',ms(G(9)),'k_TLU_unit','W/(m*K)', ...
    'pT_validity_TLU',ms(ones(nT,nP)),'T_atm','293.15','p_atm','0.101325'};
end

function R=probe_case(c,tlset)
[~,mdl]=fileparts(tempname);
mdl=['tlg_' mdl(1:min(20,end))];
if bdIsLoaded(mdl)
    error('같은 이름의 임시 모델이 이미 열려 있습니다.')
end
new_system(mdl)
finish=onCleanup(@() close_system(mdl,0));
add_block('nesl_utility/Solver Configuration', [mdl '/S']);
add_block('SimscapeFluids_lib/Heat Exchangers/Thermal Liquid - Gas/System-Level Heat Exchanger (TL-G)',[mdl '/X'])
portA = {'L1', 'R1'};
portB = {'L2', 'R2'};
for side = 1:2
    s = num2str(side);
    m = c.m(side);
    pin = c.p(side);
    pout = c.p(side) - c.dp(side);
    if m >= 0
        pa = pin;
        pb = pout;
    else
        pa = pout;
        pb = pin;
    end
    if strcmp(c.med{side}, 'TL')
        res = 'fl_lib/Thermal Liquid/Elements/Reservoir (TL)';
        frs = findlib('fl_lib/Thermal Liquid/Sources', 'Flow Rate Source');
        rp = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'area', '100'};
        fa = {'area', '100'};
    else
        res = 'fl_lib/Gas/Elements/Reservoir (G)';
        frs = 'fl_lib/Gas/Sources/Flow Rate Source (G)';
        rp = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'area_A', '100'};
        fa = {'area_A', '100','area_B','100'};
    end
    add_block(res, [mdl '/RA' s], rp{:}, 'reservoir_pressure', num2str(pa, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(res, [mdl '/RB' s], rp{:}, 'reservoir_pressure', num2str(pb, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(frs, [mdl '/F' s], 'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num2str(m, 17), 'mass_flow_unit', 'kg/s', fa{:});
    pconn(mdl, ['RA' s], 'L1', ['F' s], 'L1');
    pconn(mdl, ['F' s], 'R1', 'X', portA{side});
    pconn(mdl, 'X', portB{side}, ['RB' s], 'L1');
    if strcmp(c.med{side}, 'TL')
        add_block('fl_lib/Thermal Liquid/Utilities/Thermal Liquid Settings (TL)', [mdl '/P' s], 'air_fraction', '0');
        set_param([mdl '/P' s], tlset{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    end
end
pconn(mdl, 'RA1', 'L1', 'S', 'R1');
ph = get_param([mdl '/X'], 'PortHandles');
nps = numel(ph.LConn) - 2;
assert(nps == 2)
for k = 1:nps
    add_block('nesl_utility/PS-Simulink Converter', [mdl '/C' num2str(k)]);
    add_block('simulink/Sinks/To Workspace', [mdl '/W' num2str(k)], 'VariableName', sprintf('Y%d', k), 'SaveFormat', 'Array');
    pconn(mdl, 'X', sprintf('L%d', k + 2), ['C' num2str(k)], 'L1');
    add_line(mdl, sprintf('C%d/1', k), sprintf('W%d/1', k));
end
add_block('simulink/Sources/Clock', [mdl '/CK']);
add_block('simulink/Sinks/To Workspace', [mdl '/WT'], 'VariableName', 'TT', 'SaveFormat', 'Array');
add_line(mdl, 'CK/1', 'WT/1');
set_param(mdl, 'StopTime', num2str(c.stop), 'SimscapeLogType', 'none', 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-10');
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', 'TimeOut', 160);
R = struct();
R.stop_event = char(string(out.SimulationMetadata.ExecutionInfo.StopEvent));
t = out.TT;
R.stop_time = t(end);
assert(R.stop_time == c.stop)
i9 = find(t >= 0.9 * c.stop, 1);
for k = 1:nps
    y = out.(sprintf('Y%d', k));
    R.(sprintf('PS%d', k + 2)) = y(end);
    R.(sprintf('PS%d_drift_last10pct', k + 2)) = y(end) - y(i9);
end
end

function p = findlib(folder, key)
b = find_system(folder, 'SearchDepth', 1, 'RegExp', 'on', 'Name', key);
p = b{1};
end

function pconn(mdl, a, pa, b, pb)
% 두 블록의 물리 포트를 잇는다. pa, pb는 'L1', 'R2' 같은 포트 이름이다.
ha = port_handle([mdl '/' a], pa);
hb = port_handle([mdl '/' b], pb);
add_line(mdl, ha, hb, 'autorouting', 'off');
end

function h = port_handle(blk, p)
ph = get_param(blk, 'PortHandles');
k = str2double(p(2:end));
if p(1) == 'L'
    h = ph.LConn(k);
else
    h = ph.RConn(k);
end
end
