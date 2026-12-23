function R = simscape_lib_fluid_systems_508c_probe(c)
% simscape_lib_fluid_systems_508c_probe  508c 열교환기 정상 상태 탐침 (Plate HX TL-TL, System-Level MA-MA, TL-MA).
% 쪽마다: 입구 저장조 (p_in, T_in) -> 유량원 (m) -> 블록 A ... B -> 출구 저장조 (p_in - dp, T_in).
% m < 0 이면 두 저장조 압력을 바꿔 B가 입구가 된다. 저장조와 유량원 면적은 100 m^2.
% 유체 포트: 쪽 1 = L1 (A1), L2 (B1); 쪽 2 = R1 (A2), R2 (B2). 나머지 L 포트는 PS 출력이며 PS3, PS4, ... 로 기록한다.
% c 필드: blk, med {쪽1, 쪽2} ('TL' 또는 'MA'), params, m, T, p, dp, RH (MA 쪽 저장조 상대 습도), stop, nuri_ma (참이면 Nuri 습공기 표).
mdl = 'sl508c_m';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
load_system(mdl);
add_block('nesl_utility/Solver Configuration', [mdl '/S']);
add_block(['SimscapeFluids_lib/Heat Exchangers/' c.blk], [mdl '/X'], c.params{:});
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
        res = 'fl_lib/Moist Air/Elements/Reservoir (MA)';
        frs = findlib('fl_lib/Moist Air/Sources', 'Flow Rate Source');
        rp = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num2str(c.RH(side), 17), 'area_A', '100'};
        fa = {'area_A', '100', 'area_B', '100'};
    end
    add_block(res, [mdl '/RA' s], rp{:}, 'reservoir_pressure', num2str(pa, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(res, [mdl '/RB' s], rp{:}, 'reservoir_pressure', num2str(pb, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(frs, [mdl '/F' s], 'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num2str(m, 17), 'mass_flow_unit', 'kg/s', fa{:});
    pconn(mdl, ['RA' s], 'L1', ['F' s], 'L1');
    pconn(mdl, ['F' s], 'R1', 'X', portA{side});
    pconn(mdl, 'X', portB{side}, ['RB' s], 'L1');
    if strcmp(c.med{side}, 'TL')
        add_block('fl_lib/Thermal Liquid/Utilities/Thermal Liquid Settings (TL)', [mdl '/P' s], 'air_fraction', '0');
        tlset = evalin('base', 'HXI_TLSET');
        set_param([mdl '/P' s], tlset{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    elseif c.nuri_ma
        add_block(sprintf('fl_lib/Moist Air/Utilities/Moist Air Properties\n(MA)'), [mdl '/P' s]);
        maset = evalin('base', 'HX8C_MASET');
        set_param([mdl '/P' s], maset{:});
        pconn(mdl, ['P' s], 'R1', ['RA' s], 'L1');
    end
end
pconn(mdl, 'RA1', 'L1', 'S', 'R1');
ph = get_param([mdl '/X'], 'PortHandles');
nps = numel(ph.LConn) - 2;
for k = 1:nps
    add_block('nesl_utility/PS-Simulink Converter', [mdl '/C' num2str(k)]);
    add_block('simulink/Sinks/To Workspace', [mdl '/W' num2str(k)], 'VariableName', sprintf('Y%d', k), 'SaveFormat', 'Array');
    pconn(mdl, 'X', sprintf('L%d', k + 2), ['C' num2str(k)], 'L1');
    add_line(mdl, sprintf('C%d/1', k), sprintf('W%d/1', k));
end
add_block('simulink/Sources/Clock', [mdl '/CK']);
add_block('simulink/Sinks/To Workspace', [mdl '/WT'], 'VariableName', 'TT', 'SaveFormat', 'Array');
add_line(mdl, 'CK/1', 'WT/1');
set_param(mdl, 'StopTime', num2str(c.stop), 'SimscapeLogType', 'all', 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-10');
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', 'TimeOut', 1500);
R = struct();
R.stop_event = char(string(out.SimulationMetadata.ExecutionInfo.StopEvent));
R.stop_time = c.stop;
t = out.TT;
i9 = find(t >= 0.9 * c.stop, 1);
for k = 1:nps
    y = out.(sprintf('Y%d', k));
    R.(sprintf('PS%d', k + 2)) = y(end);
    R.(sprintf('PS%d_drift_last10pct', k + 2)) = y(end) - y(i9);
end
R = leaves(out.simlog.X, '', R);
close_system(mdl, 0);
end

function R = leaves(nd, prefix, R)
ids = nd.childIds;
for i = 1:numel(ids)
    c = nd.(ids{i});
    name = [prefix ids{i}];
    if isempty(c.childIds)
        v = c.series.values;
        R.(matlab.lang.makeValidName([strrep(name, '.', '__') '_' c.series.unit])) = v(end);
    else
        R = leaves(c, [name '.'], R);
    end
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
