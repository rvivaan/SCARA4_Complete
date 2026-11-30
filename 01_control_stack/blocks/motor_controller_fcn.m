function [theta_cmd, f_step, ok, n_resync, e_pos] = motor_controller_fcn(q_ref, qd_ref, pump_cmd, theta_meas, P)
%MOTOR_CONTROLLER_FCN  Encoder feedback loop + STEP generation, 5 TMC2209 axes [J1 Z J2 J3 Pump].
%   Runs every P.Tfb (10 kHz) on the MAX32690. For each motion axis:
%   1) Encoder: 14-bit absolute magnetic encoder, unwrapped to multi-turn
%      (theta_meas quantised to 2*pi/16384 rad).
%   2) Reference: theta_ref = N*(q_ref + qd_ref*tau), tau = time since the
%      planner's last 1 kHz update (linear interpolation with feed-forward velocity).
%   3) Velocity command (PI on the LOW-PASS-FILTERED position error, with deadband):
%          w_cmd = N*qd_ref + Kp*e_f + Ki*integral(e_f),   e = theta_ref - theta_enc
%      e_f = e through a first-order filter at P.fc_err (5 Hz). The filter keeps
%      the loop away from the stepper's own rotor resonance (about 43 Hz for J1,
%      almost undamped): an unfiltered loop limit-cycles there. Large errors
%      (> 2 full steps, e.g. after a knock) bypass the filter.
%      clamped to the STEP-rate limit (f_step_max * step angle).
%   4) Step generation: integrate w_cmd into whole microsteps (accumulator).
%   5) Load-angle limiter: the driver's field angle (step counter) may lead or
%      lag the rotor by at most P.L_max (< 1 full step = the stepper's peak-torque
%      angle). The motor therefore cannot be over-driven into losing steps:
%      it accelerates at whatever torque it can make.
%   6) Slip bookkeeping: if the rotor is still pushed more than 2 full steps from
%      the field (e.g. a collision faster than the limiter can follow), it has
%      jumped whole electrical cycles (4 full steps). The counter is corrected
%      by k*4 full steps; the electrical angle is unchanged, so no pulses are sent.
%   ok = 1 when every axis is within P.ok_tol of its reference (supervisor waits,
%   pump pauses while ok = 0). P.closed_loop = 0 gives plain open-loop stepping.
%   Pump axis: open-loop fixed STEP rate while pump_cmd = 1 and ok = 1.
%   Note: on hardware the encoder-to-field offset must be measured at power-up
%   (energise a known microstep, read the encoder).
%#codegen
persistent cnt acc ie ef nrs qprev tau pacc
if isempty(cnt)
    cnt = P.cnt0;  acc = zeros(4,1);  ie = zeros(4,1);  ef = zeros(4,1);  nrs = zeros(5,1);
    qprev = q_ref;  tau = 0;  pacc = 0;
end
sa  = P.step_ang;  fs = 2*pi/200;  per = 4*P.usteps;
eq  = 2*pi/P.enc_cpr;
th_e = round(theta_meas/eq)*eq;                 % encoder reading [rad]
md  = ceil(P.f_step_max*P.Tfb);                 % max microsteps per loop period
wmax = P.f_step_max*sa;

if any(q_ref ~= qprev)
    tau = 0;  qprev = q_ref;
else
    tau = tau + P.Tfb;
end
th_ref = P.N.*(q_ref + qd_ref*tau);
w_ff   = P.N.*qd_ref;
e_pos  = th_ref - th_e(1:4);
ok = 1;
f_step = zeros(5,1);

for a = 1:4
    d = cnt(a)*sa - th_e(a);                    % field lead over rotor
    if P.closed_loop > 0.5 && abs(d) > 2*fs     % (6) rotor slipped whole electrical cycles
        k = round(d/(4*fs));
        if k ~= 0
            cnt(a) = cnt(a) - k*per;  d = d - k*4*fs;  nrs(a) = nrs(a) + 1;
        end
    end
    if P.closed_loop > 0.5
        e = e_pos(a);
        ef(a) = ef(a) + (e - ef(a))*min(1, 2*pi*P.fc_err*P.Tfb);
        if abs(e) > 2*fs, ef(a) = e; end
        if abs(ef(a)) < P.e_db, ed = 0; else, ed = ef(a) - sign(ef(a))*P.e_db; end
        w  = w_ff(a) + P.Kp(a)*ed + P.Ki(a)*ie(a);              % (3)
        ws = min(max(w, -wmax), wmax);
        acc(a) = acc(a) + ws*P.Tfb/sa;                         % (4)
        n = fix(acc(a));  acc(a) = acc(a) - n;
        limited = false;                                       % (5)
        if d + n*sa > P.L_max
            n = floor((P.L_max - d)/sa);  acc(a) = 0;  limited = true;
        elseif d + n*sa < -P.L_max
            n = ceil((-P.L_max - d)/sa);  acc(a) = 0;  limited = true;
        end
        n = min(max(n, -md), md);
        if ~limited && abs(w) < wmax && abs(e) < 4*fs          % anti-windup
            ie(a) = min(max(ie(a) + ed*P.Tfb, -P.ie_max), P.ie_max);
        end
        if abs(e) > P.ok_tol, ok = 0; end
    else
        n = min(max(round(th_ref(a)/sa) - cnt(a), -md), md);   % open loop
    end
    cnt(a) = cnt(a) + n;
    f_step(a) = n/P.Tfb;
end

dp = 0;
if pump_cmd > 0.5 && ok > 0.5
    pacc = pacc + P.pump_steps_per_s*P.Tfb;
    dp = floor(pacc);  pacc = pacc - dp;
    cnt(5) = cnt(5) + dp;
end
f_step(5) = dp/P.Tfb;
theta_cmd = cnt*sa;                             % field angle commanded to each TMC2209
n_resync  = nrs;
end
