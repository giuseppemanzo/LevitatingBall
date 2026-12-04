function [dx, y] = tube_ode(~, x, u, Kv_norm, tau_q, cv, bv, m, g, H_tube, varargin)
    v_air  = x(1);
    h      = x(2);
    v_ball = x(3);
    duty   = max(0.0, u(1));

    % 1. Dinamica ventola / colonna d'aria (primo ordine)
    dv_air = (Kv_norm * duty - v_air) / tau_q;

    % 2. Cinematica e dinamica pallina (spinta quadratica - attrito viscoso - gravità)
    dh      = v_ball;
    v_rel   = v_air - v_ball;
    F_aero  = bv * v_rel * abs(v_rel);
    dv_ball = (F_aero - cv * v_ball) / m - g;

    dx = [dv_air; dh; dv_ball];
    y  = (H_tube - h) * 1000.0;
end