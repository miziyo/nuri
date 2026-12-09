% 050 시험: Double-Pinion 관성 옵션의 운반대 관성 식 후보를 부품 조립과 비교한다.
% 사용: STOP 변수 (적분 끝 시간 [s])와 CANDIDATES (후보 번호 목록)를 정하고 실행한다.
warning('off', 'all');
if ~exist('STOP', 'var'), STOP = 2; end
if ~exist('CANDIDATES', 'var'), CANDIDATES = 1:3; end
rs = 3; popi = 1.5; gsp = (rs - 1)/(2*(1 + popi)); grp = rs/(popi*gsp);
JS = 0.01; JC = 0.02; JR = 0.03; JPi = 0.004; JPo = 0.005; mPi = 0.5; mPo = 0.7; rS = 0.05; rPi = 0.02; rPo = 0.03;
if exist('RPO', 'var'), rPo = RPO; end
dpp = {'rs_ratio', num2str(rs), 'popi_ratio', num2str(popi), 'model_inertia', 'true', 'sun_inertia', num2str(JS), ...
    'carrier_inertia', num2str(JC), 'ring_inertia', num2str(JR), 'inner_planet_inertia', num2str(JPi), ...
    'outer_planet_inertia', num2str(JPo), 'inner_planet_mass', num2str(mPi), 'outer_planet_mass', num2str(mPo), ...
    'sun_radius', num2str(rS), 'inner_planet_radius', num2str(rPi), 'outer_planet_radius', num2str(rPo)};
cand = {'ring-rPo', rs*rS - rPo; 'rS+2rPi+rPo', rS + 2*rPi + rPo; 'inner-only', 0};
for k = CANDIDATES
    JCt = JC + mPi*(rS + rPi)^2 + mPo*cand{k, 2}^2;
    a = struct('g_sp', gsp, 'r_pp', popi, 'g_rp', grp, 'sp', {{}}, 'rp', {{}}, 'pp', {{}}, 'inertia', [JS JCt JR JPi JPo]);
    a.stop_time = STOP;
    tic;
    r = dp_probe('free', dpp, a);
    fprintf('%s : time %.1f s, rows %d, dS=%.3g dC=%.3g dR=%.3g maxS=%.3g\n', cand{k, 1}, toc, size(r, 1), ...
        max(abs(r(:,2) - r(:,5))), max(abs(r(:,3) - r(:,6))), max(abs(r(:,4) - r(:,7))), max(abs(r(:,2))));
end
