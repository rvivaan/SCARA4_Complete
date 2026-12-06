function L = s4_ctrl_simulate(CT, qr, qdr, closed, verbose)
%S4_CTRL_SIMULATE  Firmware-equivalent stepper control of J1, Z, J2, J3 + plant.
%   Controller (1 kHz, same as firmware controller.c):
%     MT6701 14-bit read + unwrap -> e = N q_ref - theta_enc
%     w = N qd_ref + KP e + KI int(e) -> lead limiter (+/-LEAD_MAX_FS) -> STEP clamp,
%     anti-windup -> step generator -> TMC2209 IRUN/IHOLD
%   Plant: stepper torque-angle curve with current/speed limit and detent, rotor
%   inertia, belt/lead-screw stiffness with backlash, load inertia (J1 depends on
%   J2), friction, Z gravity, lead-screw efficiency.
%   closed = false runs plain open-loop stepping for comparison.
%   L.q = true JOINT angle (after backlash) - feed this to the robot model.
if nargin < 5, verbose = true; end
rng(CT.SEED);
Tc = 1/CT.F_CTRL; nsub = max(1, round(Tc/CT.DT_SIM)); DT = Tc/nsub; nT = size(qr, 1);
N = CT.N; NR = CT.ROTOR_TEETH; Pe = 2*pi/NR;
DSTEP = 2*pi/(CT.FULLSTEPS*CT.USTEP); FS = (pi/2)/NR; LEADMAX = CT.LEAD_MAX_FS*FS;
Kt = CT.T_HOLD./(sqrt(2)*CT.I_RATED);
LSB = 2*pi/2^CT.ENC_BITS; HALF = 2^(CT.ENC_BITS-1); FULL = 2^CT.ENC_BITS;
JR = CT.J_ROTOR; KB = CT.K_TRANS; HB = CT.BACKLASH/2;
gF = [0, -CT.M_Z*CT.G, 0, 0];
JL = CT.J_LOAD; JL(1) = CT.J1_INERTIA_AB(1) + CT.J1_INERTIA_AB(2)*cos(CT.Q0(3) + qr(1,3));
CB = 2*CT.ZETA_TRANS*sqrt(KB.*(JL.*JR.*N.^2./(JL + JR.*N.^2)));

q = qr(1,:); qd = zeros(1,4); wm = zeros(1,4);
thm = N.*(q + [0, HB(2) + CT.M_Z*CT.G/KB(2), 0, 0]);
thf0 = thm + asin(min([0, CT.M_Z*CT.G/N(2), 0, 0]./(Kt*sqrt(2).*CT.I_HOLD), 1))/NR;
p = zeros(1,4); acc = zeros(1,4);
raw = floor(mod(thm, 2*pi)/LSB); cnt = raw; rprev = raw;
off = round((thm - raw*LSB)/(2*pi))*2*pi;
thEnc = off + cnt*LSB; thSync = thEnc; base = thEnc - N.*qr(1,:);
integ = zeros(1,4); west = zeros(1,4); tstill = 1e3*ones(1,4);
kslip = zeros(1,4); slips = zeros(1,4);
L.q = zeros(nT,4); L.qhat = L.q; L.lead = L.q; L.f = L.q; L.I = L.q;
pct = 0;
for k = 1:nT
    % ===== controller tick (firmware controller.c) =====
    r = floor(mod(thm + CT.ENC_NOISE_LSB*LSB*randn(1,4), 2*pi)/LSB);
    dd = mod(r - rprev + HALF, FULL) - HALF; cnt = cnt + dd; rprev = r;
    thOld = thEnc; thEnc = off + cnt*LSB;
    west = (1 - CT.VEL_FILT)*west + CT.VEL_FILT*(thEnc - thOld)/Tc;
    thfEst = thSync + p*DSTEP;
    leadNow = thfEst - thEnc;
    big = abs(leadNow/Pe - kslip) > 0.75; kn = round(leadNow/Pe);
    slips = slips + big.*abs(kn - kslip); kslip(big) = kn(big);
    e = base + N.*qr(k,:) - thEnc;
    if closed
        w = N.*qdr(k,:) + CT.KP.*e + CT.KI.*integ;
        fEnd = thfEst + w*Tc;
        le = mod(fEnd - (thEnc + west*Tc) + Pe/2, Pe) - Pe/2;
        fEnd = fEnd - max(le - LEADMAX, 0) + max(-LEADMAX - le, 0);
        f = (fEnd - thfEst)/Tc/DSTEP;
        lim = abs(f) > CT.F_STEP_MAX | abs(le) > LEADMAX;
        f = min(max(f, -CT.F_STEP_MAX), CT.F_STEP_MAX);
        integ = integ + (~lim).*e*Tc;
    else
        f = (base + N.*qr(min(k+1,nT),:) - thfEst)/Tc/DSTEP;
        f = min(max(f, -CT.F_STEP_MAX), CT.F_STEP_MAX);
    end
    iset = CT.I_RUN; h = tstill > CT.HOLD_DELAY; iset(h) = CT.I_HOLD(h);
    L.q(k,:) = q; L.qhat(k,:) = (thEnc - base)./N;
    L.lead(k,:) = (mod(leadNow + Pe/2, Pe) - Pe/2)/FS; L.f(k,:) = f; L.I(k,:) = iset;
    % ===== plant (step generator ISR + mechanics) =====
    stepped = false(1,4);
    for j = 1:nsub
        acc = acc + f*DT; st = fix(acc); acc = acc - st; p = p + st;
        stepped = stepped | (st ~= 0);
        thf = thf0 + p*DSTEP; wf = f*DSTEP;
        aw = abs(wm); Eb = Kt.*aw; we = NR*aw;
        Aq = CT.R_PH.^2 + (we.*CT.L_PH).^2; Bq = 2*CT.R_PH.*Eb; Cq = Eb.^2 - CT.V_SUPPLY^2;
        Imax = max((-Bq + sqrt(max(Bq.^2 - 4*Aq.*Cq, 0)))./(2*Aq), 0);
        Tamp = Kt.*min(sqrt(2)*iset, Imax);
        tm = -Tamp.*sin(NR*(thm - thf)) - CT.D_MOT.*(wm - wf) ...
             - CT.T_DETENT.*sin(4*NR*thm) - CT.TC_MOT.*tanh(wm/0.5);
        dl = thm./N - q;
        dz = (dl - HB).*(dl > HB) + (dl + HB).*(dl < -HB);
        tc = KB.*dz + CB.*(wm./N - qd).*(dz ~= 0);
        fac = CT.ETA.^(-tanh(tc.*qd/0.01));
        JL(1) = CT.J1_INERTIA_AB(1) + CT.J1_INERTIA_AB(2)*cos(CT.Q0(3) + q(3));
        qdd = (tc - CT.TC_J.*tanh(qd./CT.V_SMOOTH) - CT.B_J.*qd + gF)./JL;
        wm = wm + (tm - tc./N.*fac)./JR*DT; qd = qd + qdd*DT;
        thm = thm + wm*DT; q = q + qd*DT;
    end
    tstill(stepped) = 0; tstill(~stepped) = tstill(~stepped) + Tc;
    if verbose && floor(10*k/nT) > pct
        pct = floor(10*k/nT); fprintf('  control sim %3d%%\n', 10*pct);
    end
end
L.slips = slips; L.t = (0:nT-1)'*Tc; L.closed = closed;
end
