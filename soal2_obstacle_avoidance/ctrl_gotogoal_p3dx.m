function out = ctrl_gotogoal_p3dx(u)
% Input  u   = [x; y; yaw; target_idx]
% Output out = [v; w; next_idx]

x = u(1);
y = u(2);
yaw = u(3);
idx = round(u(4));

targets = [1.5, 1.0; -1.5, 1.5; 1.5, -1.5];

if idx > size(targets, 1)
    out = [0.0; 0.0; idx];
    return;
end

gx = targets(idx, 1);
gy = targets(idx, 2);
dx = gx - x;
dy = gy - y;
dist_goal = hypot(dx, dy);

if dist_goal < 0.25
    out = [0.0; 0.0; idx + 1];
    return;
end

alpha = atan2(dy, dx) - yaw;
alpha = mod(alpha + pi, 2*pi) - pi;

v_max = 0.35;
w_max = 1.8;
k_w = 2.0;

if abs(alpha) > pi/3
    v = 0.0;
else
    v = v_max * cos(alpha);
    if dist_goal < 0.60
        v = min(v, max(0.10, 0.5 * dist_goal));
    end
end
w = k_w * alpha;

v = max(-v_max, min(v_max, v));
w = max(-w_max, min(w_max, w));

out = [v; w; idx];
end