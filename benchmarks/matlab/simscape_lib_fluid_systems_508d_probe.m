function R = simscape_lib_fluid_systems_508d_probe(c)
% simscape_lib_fluid_systems_508d_probe  508d 열교환기 정상 상태 탐침 (Heat Exchanger (TL-MA), Cooling Tower (TL-MA)).
% 508c 탐침에 두 가지를 더했다.
% 1. c.med{2} = 'SIG': 쪽 2가 유체 포트 없이 PS 입력만 받는다 (냉각탑 InputSignals 방식).
%    c.sig = {값, 단위; ...}를 R1, R2, ... 에 차례로 넣는다. 남는 R 포트는 PS 출력으로 기록한다 (RPS1, RPS2, ...).
% 2. c.out_source(side) = true: 출구 B 쪽에도 같은 유량의 유량원을 둔다 (냉각탑 수조처럼 출구 압력을 정하지 않는 블록).
% 쪽마다: 입구 저장조 (p_in, T_in) -> 유량원 (m) -> 블록 A ... B -> 출구 저장조 (p_in - dp, T_in).
% m < 0 이면 두 저장조 압력을 바꿔 B가 입구가 된다. 저장조와 유량원 면적은 100 m^2.
% 유체 포트: 쪽 1 = L1 (A1), L2 (B1); 쪽 2 = R1 (A2), R2 (B2). 나머지 L 포트는 PS 출력이며 PS3, PS4, ... 로 기록한다.
% c 필드: blk, med {쪽1, 쪽2} ('TL' 또는 'MA'), params, m, T, p, dp, RH (MA 쪽 저장조 상대 습도), stop, nuri_ma (참이면 Nuri 습공기 표).
mdl = 'sl508d_m';
if ~isfield(c, 'out_source')
    c.out_source = [false false];
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
load_system(mdl);
add_block('nesl_utility/Solver Configuration', [mdl '/S']);
add_block(['SimscapeFluids_lib/Heat Exchangers/' c.blk], [mdl '/X'], c.params{:});
portA = {'L1', 'R1'};
portB = {'L2', 'R2'};
for side = 1:2
    s = num2str(side);
    if strcmp(c.med{side}, 'SIG')
        continue
    end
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
        % 선택: c.Tw(side)가 NaN이 아니면 저장조 습도를 습구 온도 [K]로 준다. c.x_g가 있으면 미량 기체 질량 분율을 준다.
        if isfield(c, 'Tw') && ~isnan(c.Tw(side))
            rp = [rp, {'humidity_spec', 'foundation.enum.HumiditySpec.WetBulbTemperature', 'reservoir_Tw', num2str(c.Tw(side), 17), 'reservoir_Tw_unit', 'K'}];
        end
        if isfield(c, 'x_g')
            rp = [rp, {'reservoir_x_g', num2str(c.x_g, 17)}];
        end
    end
    add_block(res, [mdl '/RA' s], rp{:}, 'reservoir_pressure', num2str(pa, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(res, [mdl '/RB' s], rp{:}, 'reservoir_pressure', num2str(pb, 17), 'reservoir_pressure_unit', 'MPa', 'reservoir_temperature', num2str(c.T(side), 17), 'reservoir_temperature_unit', 'K');
    add_block(frs, [mdl '/F' s], 'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num2str(m, 17), 'mass_flow_unit', 'kg/s', fa{:});
    pconn(mdl, ['RA' s], 'L1', ['F' s], 'L1');
    pconn(mdl, ['F' s], 'R1', 'X', portA{side});
    if c.out_source(side)
        add_block(frs, [mdl '/G' s], 'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num2str(m, 17), 'mass_flow_unit', 'kg/s', fa{:});
        pconn(mdl, 'X', portB{side}, ['G' s], 'L1');
        pconn(mdl, ['G' s], 'R1', ['RB' s], 'L1');
    else
        pconn(mdl, 'X', portB{side}, ['RB' s], 'L1');
    end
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
nsig = 0;
nrout = 0;
if strcmp(c.med{2}, 'SIG')
    nsig = size(c.sig, 1);
    for k = 1:nsig
        add_block('simulink/Sources/Constant', [mdl '/K' num2str(k)], 'Value', num2str(c.sig{k, 1}, 17));
        add_block('nesl_utility/Simulink-PS Converter', [mdl '/U' num2str(k)], 'Unit', c.sig{k, 2});
        add_line(mdl, sprintf('K%d/1', k), sprintf('U%d/1', k));
        pconn(mdl, ['U' num2str(k)], 'R1', 'X', sprintf('R%d', k));
    end
    nrout = numel(ph.RConn) - nsig;
    for k = 1:nrout
        add_block('nesl_utility/PS-Simulink Converter', [mdl '/D' num2str(k)]);
        add_block('simulink/Sinks/To Workspace', [mdl '/V' num2str(k)], 'VariableName', sprintf('Z%d', k), 'SaveFormat', 'Array');
        pconn(mdl, 'X', sprintf('R%d', nsig + k), ['D' num2str(k)], 'L1');
        add_line(mdl, sprintf('D%d/1', k), sprintf('V%d/1', k));
    end
end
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
for k = 1:nrout
    y = out.(sprintf('Z%d', k));
    R.(sprintf('RPS%d', nsig + k)) = y(end);
    R.(sprintf('RPS%d_drift_last10pct', nsig + k)) = y(end) - y(i9);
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
