function hidden_probe(changes, stop_time)
% 051b 시험 10: BL5에서 붙음 → 떨어짐 뒤 첫 충돌에 생기는 숨은 열 저장량 X [J]를 잰다.
% changes: Simple Gear 블록에 줄 {이름, 값, ...}. 다른 매개변수는 BL5 그대로다.
% 잔차 = C ΔT − ∫(heat_flow + 맞물림 손실) dt − Σ[A_i (1 − e^{−(t − t_i)/τ}) + G_i] (notes.md 6절의 식).
% 충돌마다 다음 3 ms 동안 잔차 변화를 −X (1 − e^{−Δt/τ})로 맞춘다.
if nargin < 1, changes = {}; end
if nargin < 2, stop_time = 1.3; end
bdclose('all');
model = simscape_gears_backlash([], 'BL5');
if ~isempty(changes)
    set_param([model '/G'], changes{:});
end
tau = str2double(get_param([model '/G'], 'tau'));
C = str2double(get_param([model '/G'], 'thermal_mass'));
r = str2double(get_param([model '/G'], 'r_base'));
g = str2double(get_param([model '/G'], 'ratio'));
s = -1;
if contains(get_param([model '/G'], 'rotation_direction'), 'same'), s = 1; end
JB = str2double(get_param([model '/JB'], 'inertia'));
JF = str2double(get_param([model '/JF'], 'inertia'));
set_param(model, 'StopTime', num2str(stop_time), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', 'MaxStep', '1e-4', ...
    'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
warning_state = warning('off', 'all');
out = sim(model);
warning(warning_state);
L = out.simlog;
G = L.G;
t = G.heat_flow.series.time;
Q = G.heat_flow.series.values('W');
T = G.temperature.series.values('K');
tB = G.tB.series.values('N*m');
tF = G.tF.series.values('N*m');
f = G.f_hardstop.series.values('N');
wB = interp1(L.JB.w.series.time, L.JB.w.series.values('rad/s'), t);
wF = interp1(L.JF.w.series.time, L.JF.w.series.values('rad/s'), t);
mesh = -(tB .* wB + tF .* wF);
dt = diff(t);
inc = dt .* ((Q(1:end-1) + Q(2:end)) / 2 + (mesh(1:end-1) + mesh(2:end)) / 2);
H = C * (T - T(1)) - [0; cumsum(inc)];
jumps = find(dt < 1e-9 & abs(diff(wB)) > 1e-4);
pred = zeros(size(t));
idx = (1:numel(t))';
for k = jumps'
    P = -JB * (wB(k + 1) - wB(k)) / r;
    vm = r * (wB(k) - s * g * wF(k));
    vp = r * (wB(k + 1) - s * g * wF(k + 1));
    kap = (wF(k + 1) - wF(k)) * JF / (s * g * r * P);
    m = idx > k;
    pred(m) = pred(m) + P * (vm + vp) / 2 * (1 - exp(-(t(m) - t(k)) / tau)) + P * r * s * g * (1 - kap) * wF(k);
end
res = H - pred;
for k = jumps'
    P = -JB * (wB(k + 1) - wB(k)) / r;
    vm = r * (wB(k) - s * g * wF(k));
    k2 = find(t >= t(k) + 0.003, 1);
    if isempty(k2), continue; end
    X = (res(k2) - res(k + 1)) / (1 - exp(-(t(k2) - t(k + 1)) / tau));
    if abs(P) > 0.01
        fprintf('t %.6f P %+.5f vm %+.5f wB %.4f wF %.4f T %.3f f_before %+.4f  X %+.4e\n', t(k), P, vm, wB(k), wF(k), T(k), f(max(k - 1, 1)), X);
    end
end
close_system(model, 0);
end
