classdef SCARA4StepperPlant < matlab.System
%SCARA4STEPPERPLANT  MAX32690 controller + TMC2209 + stepper + MT6701 + belt/leadscrew
%   for the four arm axes [J1 Z J2 J3], used inside the Simscape Multibody model.
%
%   Inputs : q  (4x1) joint positions from Simscape  [rad, m]
%            qd (4x1) joint velocities               [rad/s, m/s]
%   Outputs: tau  (4x1) torque/force applied to each Simscape joint
%                       (transmission spring with backlash, joint friction,
%                        optional collision)
%            diag (28x1) [q_ref; q_hat(encoder); q_true; lead[FS]; step rate[Hz];
%                         current[A]; slips], updated at the control rate
%
%   Gravity, inertia and dynamic coupling come from Simscape Multibody.
%   Configuration: block parameter Cfg = SCARA4_CFG (struct with fields
%   P, traj, closed, dist). Runs in interpreted mode (no code generation).

    properties (Nontunable)
        Cfg = struct()
    end

    properties (Access = private)
        thm; wm; p; acc; thf0                        % motor / field
        cnt; rprev; off; th_enc; th_sync; p_sync     % encoder / step bookkeeping
        base; integ; west; tstill; stepAcc; kslip; slips; f; iset
        nStep; nPer; nSub; DTs; dgv
        N; NR; Pe; DSTEP; FS; LEADMAX; Kt; LSB; HALF; FULL; JR; KB; HB; CB
    end

    methods (Access = protected)
        function setupImpl(obj, ~, ~)
            obj.initConsts();
        end

        function resetImpl(obj)
            obj.initConsts();
            P = obj.Cfg.P;  tr = obj.Cfg.traj;
            rng(P.SEED);
            q0  = tr.q(1,:);
            tc0 = -P.G_SIM;                                  % holds Z against gravity
            dl0 = tc0./obj.KB + sign(tc0).*obj.HB;
            obj.thm = obj.N.*(q0 + dl0);
            obj.wm  = zeros(1,4);
            Tamp = obj.Kt.*sqrt(2).*P.I_HOLD;
            obj.thf0 = obj.thm + asin(max(min(tc0./obj.N./Tamp, 1), -1))/obj.NR;
            obj.p = zeros(1,4);  obj.acc = zeros(1,4);
            raw = floor(mod(obj.thm, 2*pi)/obj.LSB);
            obj.cnt = raw;  obj.rprev = raw;
            obj.off = round((obj.thm - raw*obj.LSB)/(2*pi))*2*pi;   % homing
            obj.th_enc = obj.off + obj.cnt*obj.LSB;
            obj.th_sync = obj.th_enc;  obj.p_sync = obj.p;
            obj.base = obj.th_enc - obj.N.*q0;
            obj.integ = zeros(1,4);  obj.west = zeros(1,4);
            obj.tstill = 1e3*ones(1,4);  obj.stepAcc = false(1,4);
            obj.kslip = zeros(1,4);  obj.slips = zeros(1,4);
            obj.f = zeros(1,4);  obj.iset = P.I_HOLD;
            obj.nStep = 0;
            obj.dgv = [q0, q0, q0, zeros(1,4), zeros(1,4), obj.iset, zeros(1,4)];
        end

        function [tau, dg] = stepImpl(obj, qin, qdin)
            P = obj.Cfg.P;
            q = reshape(qin, 1, 4);  qd = reshape(qdin, 1, 4);
            t = obj.nStep*P.DT_BLOCK;
            if mod(obj.nStep, obj.nPer) == 0
                obj.controlTick(q, t);
            end

            % ---- step generator ISR + rotor dynamics (q, qd held over the block step)
            DT = obj.DTs;
            for j = 1:obj.nSub
                obj.acc = obj.acc + obj.f*DT;
                st = double(obj.acc >= 1) - double(obj.acc <= -1);
                obj.acc = obj.acc - st;  obj.p = obj.p + st;
                obj.stepAcc = obj.stepAcc | (st ~= 0);
                thf = obj.thf0 + obj.p*obj.DSTEP;  wf = obj.f*obj.DSTEP;

                aw = abs(obj.wm);  E = obj.Kt.*aw;  we = obj.NR*aw;
                Aq = P.R_PH.^2 + (we.*P.L_PH).^2;  Bq = 2*P.R_PH.*E;  Cq = E.^2 - P.V_SUPPLY^2;
                Imax = max((-Bq + sqrt(max(Bq.^2 - 4*Aq.*Cq, 0)))./(2*Aq), 0);
                Tamp = obj.Kt.*min(sqrt(2)*obj.iset, Imax);
                tm = -Tamp.*sin(obj.NR*(obj.thm - thf)) - P.D_MOT.*(obj.wm - wf) ...
                     - P.T_DETENT.*sin(4*obj.NR*obj.thm) - P.TC_MOT.*tanh(obj.wm/0.5);

                tc  = obj.transTorque(q, qd);
                fac = P.ETA.^(-tanh(tc.*qd/0.01));          % 1/eta driving, eta back-driven
                wmd = (tm - tc./obj.N.*fac)./obj.JR;
                obj.wm  = obj.wm + wmd*DT;
                obj.thm = obj.thm + obj.wm*DT;
            end

            % ---- torque/force applied to the Simscape joints
            tc = obj.transTorque(q, qd);
            tau = tc - P.TC_J.*tanh(qd./P.V_SMOOTH) - P.B_J.*qd;
            D = obj.Cfg.dist;
            if D.on && t >= D.t0 && t < D.t0 + D.dur
                tau(D.axis) = tau(D.axis) + D.mag;
            end
            tau = tau(:);  dg = obj.dgv(:);
            obj.nStep = obj.nStep + 1;
        end

        % ---- Simulink propagation (needed for interpreted execution)
        function n = getNumInputsImpl(~),  n = 2; end
        function n = getNumOutputsImpl(~), n = 2; end
        function [a, b] = getInputNamesImpl(~),  a = 'q';   b = 'qd';   end
        function [a, b] = getOutputNamesImpl(~), a = 'tau'; b = 'diag'; end
        function [s1, s2] = getOutputSizeImpl(~), s1 = [4 1]; s2 = [28 1]; end
        function [d1, d2] = getOutputDataTypeImpl(~), d1 = 'double'; d2 = 'double'; end
        function [c1, c2] = isOutputComplexImpl(~), c1 = false; c2 = false; end
        function [f1, f2] = isOutputFixedSizeImpl(~), f1 = true; f2 = true; end
        function st = getSampleTimeImpl(obj)
            dt = 50e-6;
            if isfield(obj.Cfg, 'P'), dt = obj.Cfg.P.DT_BLOCK; end
            st = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', dt);
        end
    end

    methods (Access = private)
        function initConsts(obj)
            P = obj.Cfg.P;
            obj.N = P.N;  obj.NR = P.ROTOR_TEETH;  obj.Pe = 2*pi/obj.NR;
            obj.DSTEP = 2*pi/(P.FULLSTEPS*P.USTEP);  obj.FS = (pi/2)/obj.NR;
            obj.LEADMAX = P.LEAD_MAX_FS*obj.FS;
            obj.Kt = P.T_HOLD./(sqrt(2)*P.I_RATED);
            obj.LSB = 2*pi/2^P.ENC_BITS;  obj.HALF = 2^(P.ENC_BITS-1);  obj.FULL = 2^P.ENC_BITS;
            obj.JR = P.J_ROTOR;  obj.KB = P.K_TRANS;  obj.HB = P.BACKLASH/2;
            Jeq = P.J_LOAD.*obj.JR.*obj.N.^2 ./ (P.J_LOAD + obj.JR.*obj.N.^2);
            obj.CB = 2*P.ZETA_TRANS*sqrt(obj.KB.*Jeq);
            obj.nPer = max(1, round(1/P.F_CTRL/P.DT_BLOCK));
            obj.nSub = max(1, round(P.DT_BLOCK/P.DT_ROTOR));
            obj.DTs  = P.DT_BLOCK/obj.nSub;
        end

        function tc = transTorque(obj, q, qd)
            dl = obj.thm./obj.N - q;  hb = obj.HB;
            dz = (dl - hb).*(dl > hb) + (dl + hb).*(dl < -hb);
            tc = obj.KB.*dz + obj.CB.*(obj.wm./obj.N - qd).*(dz ~= 0);
        end

        function controlTick(obj, q, t)
            % ===== this block maps 1:1 to the MAX32690 1 kHz control ISR =====
            P = obj.Cfg.P;  tr = obj.Cfg.traj;  Tc = 1/P.F_CTRL;
            nT = size(tr.q, 1);
            k = min(floor(t/Tc + 1e-6) + 1, nT);

            % MT6701 SSI read + multi-turn unwrap
            r = floor(mod(obj.thm + P.ENC_NOISE_LSB*obj.LSB*randn(1,4), 2*pi)/obj.LSB);
            dd = r - obj.rprev;  dd = mod(dd + obj.HALF, obj.FULL) - obj.HALF;
            obj.cnt = obj.cnt + dd;  obj.rprev = r;
            th_old = obj.th_enc;  obj.th_enc = obj.off + obj.cnt*obj.LSB;
            obj.west = (1 - P.VEL_FILT)*obj.west + P.VEL_FILT*(obj.th_enc - th_old)/Tc;

            % field angle from steps issued, lead, slip detection
            thf_est = obj.th_sync + (obj.p - obj.p_sync)*obj.DSTEP;
            lead_now = thf_est - obj.th_enc;
            big = abs(lead_now/obj.Pe - obj.kslip) > 0.75;
            kn = round(lead_now/obj.Pe);
            obj.slips = obj.slips + big.*abs(kn - obj.kslip);
            obj.kslip(big) = kn(big);

            qr = tr.q(k,:);  qdr = tr.qd(k,:);
            e = obj.base + obj.N.*qr - obj.th_enc;
            if obj.Cfg.closed
                w = obj.N.*qdr + P.KP.*e + P.KI.*obj.integ;
                th_pred = obj.th_enc + obj.west*Tc;
                f_end = thf_est + w*Tc;
                le = mod(f_end - th_pred + obj.Pe/2, obj.Pe) - obj.Pe/2;
                f_end = f_end - max(le - obj.LEADMAX, 0) + max(-obj.LEADMAX - le, 0);
                fr = (f_end - thf_est)/Tc/obj.DSTEP;
                limited = abs(fr) > P.F_STEP_MAX | abs(le) > obj.LEADMAX;
                fr = min(max(fr, -P.F_STEP_MAX), P.F_STEP_MAX);
                obj.integ = obj.integ + (~limited).*e*Tc;        % anti-windup
            else
                k1 = min(k + 1, nT);                             % plain open-loop stepping
                fr = (obj.base + obj.N.*tr.q(k1,:) - thf_est)/Tc/obj.DSTEP;
                fr = min(max(fr, -P.F_STEP_MAX), P.F_STEP_MAX);
            end
            obj.f = fr;

            % TMC2209 IRUN / IHOLD (standstill detection)
            obj.tstill(obj.stepAcc) = 0;
            obj.tstill(~obj.stepAcc) = obj.tstill(~obj.stepAcc) + Tc;
            obj.stepAcc = false(1,4);
            obj.iset = P.I_RUN;
            h = obj.tstill > P.HOLD_DELAY;  obj.iset(h) = P.I_HOLD(h);

            qhat = (obj.th_enc - obj.base)./obj.N;
            leadFS = (mod(lead_now + obj.Pe/2, obj.Pe) - obj.Pe/2)/obj.FS;
            obj.dgv = [qr, qhat, q, leadFS, obj.f, obj.iset, obj.slips];
        end
    end
end
