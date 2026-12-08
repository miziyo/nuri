function model = simscape_planetary(output_folder, build_name, only)
% 작업 050: Simscape Driveline 유성 기어의 시험 모델 8개를 풀어 CSV로 쓴다.
% 사용: simscape_planetary()              -> benchmarks/data/simscape_planetary_<이름>.csv
%       simscape_planetary(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_planetary([], 'PG1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
%       simscape_planetary(output_folder, [], {'ST1'}) -> 고른 모델만 푼다
% 모델 (prototypes/050-planetary-gears/models.jl과 같은 블록, 같은 매개변수):
%   바깥 포트마다 관성 J (처음 속도 0), 기준으로 가는 점성 감쇠 b, 토크 bias + amp sin(w t)를 둔다 (아래 표 ext).
%   PG1 Planetary Gear 마찰 없음 + 관성 옵션, PG2 일정 효율 (pwr_thr 기본값 0.001 W), PG3 온도 의존 효율,
%   CP1 Compound Planetary Gear, DP1 Double-Pinion Planetary Gear, RV1 Ravigneaux Gear 일정 효율 + 관성 옵션,
%   RV2 Ravigneaux 온도 의존 효율, ST1 Sun-Planet + Planet-Planet + Ring-Planet 부품 조립 (온도 의존, 열 포트 공유).
%   온도 의존 모델은 열 포트 H를 열저항 2 K/W로 295 K 온도 원천에 잇는다.
%   출력: 바깥 포트의 각속도 (ext 순서), 온도 의존 모델은 끝에 H의 온도 [K].
% 포트 배치 (LConn, RConn): Planetary와 Compound (C, H; R, S), Double-Pinion (C, S, H; R),
%   Ravigneaux (SL, C, SS, H; R), Sun-Planet (C, H; P, S), Ring-Planet (C, P, H; R), Planet-Planet (C, H; Po, Pi).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 4 s, 기록 시각 201개.

model = '';
names = {'PG1', 'PG2', 'PG3', 'CP1', 'DP1', 'RV1', 'RV2', 'ST1'};
if nargin >= 3
    names = only;
elseif nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    name = names{k};
    [model, header] = build_case(name);
    set_param(model, 'StopTime', '4', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 4, 201)', 'SaveFormat', 'Array');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_planetary_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', header);
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, header] = build_case(name)
model = ['planetary_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
fm = enumeration('sdl.enum.gear_friction');
none = ['sdl.enum.gear_friction.' char(fm(1))];
constant = ['sdl.enum.gear_friction.' char(fm(2))];
thermal = ['sdl.enum.gear_friction.' char(fm(3))];
tlu = '[280 300 320 340]';
% ext 행: 포트 이름, J [kg m^2], b [N m s/rad], bias [N m], amp [N m], w [rad/s]
switch name
    case 'PG1'
        gear = {'Planetary Gear', {'rs_ratio', '2.5', 'friction_model', none, 'mu_visc', '[0.01 0.005]', ...
            'model_inertia', 'true', 'sun_inertia', '0.002', 'ring_inertia', '0.01', 'carrier_inertia', '0.005', ...
            'carrier_radius', '0.03', 'planet_inertia', '1e-4', 'planet_mass', '0.2'}};
        ext = {'S', 0.01, 0, 0, 2, 3; 'C', 0.05, 0.2, 0, 0, 0; 'R', 0.02, 0.1, -0.5, 0, 0};
    case 'PG2'
        gear = {'Planetary Gear', {'rs_ratio', '2.5', 'friction_model', constant, 'efficiency', '[0.9 0.95]', ...
            'pwr_thr', '[0.001 0.001]', 'mu_visc', '[0 0]'}};
        ext = {'S', 0.01, 0, 0, 2, 3; 'C', 0.05, 0.2, 0, 0, 0; 'R', 0.02, 0.1, -0.5, 0.3, 2};
    case 'PG3'
        gear = {'Planetary Gear', {'rs_ratio', '2.5', 'friction_model', thermal, 'temperature_TLU', tlu, ...
            'efficiency_sp_TLU', '[0.95 0.9 0.85 0.8]', 'efficiency_rp_TLU', '[0.97 0.94 0.9 0.85]', ...
            'pwr_thr', '[0.5 0.5]', 'mu_visc', '[0.01 0.005]', 'thermal_mass', '2', 'T_init', '299'}};
        ext = {'S', 0.01, 0, 0, 5, 3; 'C', 0.05, 0.5, 0, 0, 0; 'R', 0.02, 0.3, -1, 0, 0};
    case 'CP1'
        gear = {'Compound Planetary', {'ps_ratio', '1.5', 'rp_ratio', '2.5', 'friction_model', constant, ...
            'efficiency', '[0.92 0.96]', 'pwr_thr', '[0.5 0.5]', 'mu_visc', '[0.01 0.02]', 'model_inertia', 'true', ...
            'sun_inertia', '0.002', 'ring_inertia', '0.01', 'carrier_inertia', '0.005', 'carrier_radius', '0.04', ...
            'planet_inertia', '2e-4', 'planet_mass', '0.3'}};
        ext = {'S', 0.01, 0, 0, 2, 2.5; 'C', 0.05, 0.2, 0, 0, 0; 'R', 0.02, 0.1, -0.5, 0.3, 4};
    case 'DP1'
        gear = {'Double-Pinion', {'rs_ratio', '3', 'popi_ratio', '1.2', 'friction_model', constant, ...
            'efficiency', '[0.95 0.93 0.97]', 'pwr_thr', '[0.5 0.5 0.5]', 'mu_visc', '[0.01 0.02 0.005]', ...
            'model_inertia', 'true', 'sun_inertia', '0.002', 'sun_radius', '0.03', 'ring_inertia', '0.01', ...
            'carrier_inertia', '0.005', 'inner_planet_inertia', '1e-4', 'inner_planet_mass', '0.1', ...
            'inner_planet_radius', '0.015', 'outer_planet_inertia', '2e-4', 'outer_planet_mass', '0.15', ...
            'outer_planet_radius', '0.02'}};
        ext = {'C', 0.05, 0.2, 0, 0, 0; 'S', 0.01, 0, 0, 2, 3; 'R', 0.02, 0.1, -0.5, 0, 0};
    case 'RV1'
        gear = {'Ravigneaux Gear', {'rsl_ratio', '2.2', 'rss_ratio', '2.8', 'friction_model', constant, ...
            'efficiency', '[0.95 0.96 0.93 0.97]', 'pwr_thr', '[0.5 0.5 0.5 0.5]', ...
            'mu_visc', '[0.01 0.005 0.008 0.003]', 'model_inertia', 'true', 'small_sun_inertia', '0.002', ...
            'large_sun_inertia', '0.003', 'ring_inertia', '0.01', 'carrier_inertia', '0.005', ...
            'inner_carrier_radius', '0.03', 'outer_carrier_radius', '0.045', 'inner_planet_inertia', '1e-4', ...
            'inner_planet_mass', '0.1', 'outer_planet_inertia', '2e-4', 'outer_planet_mass', '0.15'}};
        ext = {'SL', 0.01, 0, 0, 2, 3; 'C', 0.05, 0.2, 0, 0, 0; 'SS', 0.01, 0, 0.5, 1, 2; 'R', 0.02, 0.1, -0.5, 0, 0};
    case 'RV2'
        gear = {'Ravigneaux Gear', {'rsl_ratio', '2.2', 'rss_ratio', '2.8', 'friction_model', thermal, ...
            'temperature_TLU', tlu, 'efficiency_lsp_TLU', '[0.95 0.9 0.85 0.8]', ...
            'efficiency_ssp_TLU', '[0.96 0.92 0.88 0.84]', 'efficiency_rp_TLU', '[0.97 0.94 0.9 0.85]', ...
            'efficiency_pp_TLU', '[0.98 0.95 0.92 0.9]', 'pwr_thr', '[0.5 0.5 0.5 0.5]', ...
            'mu_visc', '[0.01 0.005 0.008 0.003]', 'thermal_mass', '4', 'T_init', '299'}};
        ext = {'SL', 0.01, 0, 0, 5, 3; 'C', 0.05, 0.5, 0, 0, 0; 'SS', 0.01, 0, 1, 2.5, 2; 'R', 0.02, 0.3, -1, 0, 0};
    case 'ST1'
        gear = {};
        ext = {'S', 0.01, 0, 0, 4, 3; 'C', 0.05, 0.5, 0, 0, 0; 'R', 0.02, 0.3, -1, 0, 0};
end
header = 't_s';
for n = 1:size(ext, 1)
    header = [header ',w_' lower(ext{n, 1})]; %#ok<AGROW>
end
if strcmp(name, 'ST1')
    % 부품 조립: 해 S = SP.S, 운반대 C = SP.C = PP.C = RP.C, 안쪽 유성 Pi = SP.P = PP.Pi,
    % 바깥 유성 Po = PP.Po = RP.P, 링 R = RP.R. 열 포트 셋을 한 마디로 잇는다.
    common = {'friction_model', thermal, 'temperature_TLU', tlu, 'pwr_thr', '0.5', 'temperature_specify', 'on', ...
        'temperature_priority', 'High', 'temperature', '299'};
    add_block(find_block('Sun-Planet'), [model '/SP'], 'ratio', '0.6', 'efficiency_TLU', '[0.95 0.9 0.85 0.8]', ...
        'mu_visc', '0.01', 'thermal_mass', '1', common{:});
    add_block(find_block('Planet-Planet'), [model '/PP'], 'ratio', '1.3', 'efficiency_TLU', '[0.98 0.95 0.92 0.9]', ...
        'mu_visc', '0.02', 'thermal_mass', '1.5', common{:});
    add_block(find_block('Ring-Planet'), [model '/RP'], 'ratio', '4', 'efficiency_TLU', '[0.97 0.94 0.9 0.85]', ...
        'mu_visc', '0.005', 'thermal_mass', '2', common{:});
    sp = ports(model, 'SP');
    pp = ports(model, 'PP');
    rp = ports(model, 'RP');
    link(model, sp.LConn(1), pp.LConn(1));
    link(model, sp.LConn(1), rp.LConn(1));
    link(model, sp.RConn(1), pp.RConn(2));
    link(model, pp.RConn(1), rp.LConn(2));
    link(model, sp.LConn(2), pp.LConn(2));
    link(model, sp.LConn(2), rp.LConn(3));
    add_inertia(model, 'JPi', sp.RConn(1), 1e-4);
    add_inertia(model, 'JPo', pp.RConn(1), 2e-4);
    port = struct('S', sp.RConn(2), 'C', sp.LConn(1), 'R', rp.RConn(1));
    heat_port = sp.LConn(2);
else
    add_block(find_block(gear{1}), [model '/G'], gear{2}{:});
    g = ports(model, 'G');
    switch gear{1}
        case {'Planetary Gear', 'Compound Planetary'}
            port = struct('C', g.LConn(1), 'R', g.RConn(1), 'S', g.RConn(2));
        case 'Double-Pinion'
            port = struct('C', g.LConn(1), 'S', g.LConn(2), 'R', g.RConn(1));
        case 'Ravigneaux Gear'
            port = struct('SL', g.LConn(1), 'C', g.LConn(2), 'SS', g.LConn(3), 'R', g.RConn(1));
    end
    heat_port = [];
    if numel(g.LConn) > numel(fieldnames(port)) - numel(g.RConn)
        heat_port = g.LConn(end);
    end
end
for n = 1:size(ext, 1)
    [label, J, b, bias, amp, w] = ext{n, :};
    node = port.(label);
    add_inertia(model, ['J' label], node, J);
    if b > 0
        add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', [model '/B' label], 'D', num2str(b, 17));
        link(model, ports(model, ['B' label]).LConn(1), node);
        link(model, ports(model, ['B' label]).RConn(1), ref);
    end
    if bias ~= 0 || amp ~= 0
        add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/Tau' label], 'amplitude', num2str(amp, 17), ...
            'amplitude_unit', 'N*m', 'bias', num2str(bias, 17), 'bias_unit', 'N*m', 'frequency_SI', num2str(w/(2*pi), 17), 'phase', '0');
        add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src' label]);
        link(model, ports(model, ['Tau' label]).RConn(1), ports(model, ['Src' label]).RConn(1));
        link(model, ports(model, ['Src' label]).LConn(1), node);
        link(model, ports(model, ['Src' label]).RConn(2), ref);
    end
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/W' label]);
    link(model, ports(model, ['W' label]).LConn(1), node);
    link(model, ports(model, ['W' label]).RConn(1), ref);
    add_output(model, ports(model, ['W' label]).RConn(2), n);
end
if ~isempty(heat_port)
    % 열 포트 H -> 열저항 2 K/W -> 온도 원천 295 K. 온도 센서로 H의 온도를 기록한다.
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Resistance', [model '/Rth'], 'resistance', '2');
    add_block('fl_lib/Thermal/Thermal Sources/Ideal Temperature Source', [model '/Tamb']);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Tval'], 'constant', '295', 'constant_unit', 'K');
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', [model '/Tref']);
    add_block('fl_lib/Thermal/Thermal Sensors/Ideal Temperature Sensor', [model '/Tsens']);
    link(model, heat_port, ports(model, 'Rth').LConn(1));
    link(model, ports(model, 'Rth').RConn(1), ports(model, 'Tamb').LConn(1));
    link(model, ports(model, 'Tval').RConn(1), ports(model, 'Tamb').RConn(1));
    link(model, ports(model, 'Tamb').RConn(2), ports(model, 'Tref').LConn(1));
    link(model, ports(model, 'Tsens').LConn(1), heat_port);
    link(model, ports(model, 'Tsens').RConn(1), ports(model, 'Tref').LConn(1));
    add_output(model, ports(model, 'Tsens').RConn(2), size(ext, 1) + 1);
    header = [header ',temperature_k'];
end
end

function b = find_block(name)
names = find_system('sdl_lib', 'LookUnderMasks', 'all', 'RegExp', 'on', 'Name', ['^' name]);
names = names(startsWith(names, 'sdl_lib/Gears/'));
b = names{1};
end

function add_inertia(model, name, node, J)
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/' name], 'inertia', num2str(J, 17));
link(model, ports(model, name).LConn(1), node);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
