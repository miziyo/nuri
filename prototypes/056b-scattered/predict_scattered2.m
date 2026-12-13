function [y_lin, y_near] = predict_scattered2(P, f, Q)
% 2D 산포 표의 가설 규칙 (탐색용).
% 안쪽: 들로네 삼각형의 선형 보간.
% 바깥 nearest: 볼록 껍질 꼭짓점 (일직선 위 점 제외) 중 가장 가까운 점의 값.
% 바깥 linear: 그 꼭짓점 v에서 f(v) + g_T·(q − v). T는 v의 안쪽 이등분선이 지나는 삼각형.
tri = delaunayTriangulation(P);
hull = convhull(P(:,1), P(:,2), 'Simplify', true);
hv = hull(1:end-1);
f = f(:);
nh = numel(hv);
grad = zeros(nh, 2);
for j = 1:nh
    v = hv(j);
    prev = hv(mod(j - 2, nh) + 1); nxt = hv(mod(j, nh) + 1);
    e1 = (P(prev,:) - P(v,:)) / norm(P(prev,:) - P(v,:));
    e2 = (P(nxt,:) - P(v,:)) / norm(P(nxt,:) - P(v,:));
    bis = (e1 + e2) / norm(e1 + e2);
    T = pointLocation(tri, P(v,:) + 1e-7 * bis);
    vtx = tri.ConnectivityList(T, :);
    c = [P(vtx,:) ones(3,1)] \ f(vtx);
    grad(j,:) = c(1:2)';
end
n = size(Q, 1);
y_lin = nan(n,1); y_near = nan(n,1);
[T, B] = pointLocation(tri, Q);
for k = 1:n
    if ~isnan(T(k))
        val = B(k,:) * f(tri.ConnectivityList(T(k),:));
        y_lin(k) = val; y_near(k) = val;
    else
        [~, j] = min(vecnorm(P(hv,:) - Q(k,:), 2, 2));
        v = hv(j);
        y_near(k) = f(v);
        y_lin(k) = f(v) + grad(j,:) * (Q(k,:) - P(v,:))';
    end
end
end
