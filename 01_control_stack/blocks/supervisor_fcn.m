function [xyz_tgt, pump_cmd, vial_idx, state, n_err] = supervisor_fcn(t, fill_in, done_in, P)
%SUPERVISOR_FCN  Task sequencer (MAX32690, 1 kHz).
%   States: 0 INIT | 1 MOVE above vial | 2 LOWER | 3 DISPENSE | 4 RAISE | 5 HOME | 6 DONE
%   fill_in : 9x1 latched FULL flags (previous scan)
%   done_in : move finished AND all axes in position (from the feedback loop)
%   xyz_tgt : nozzle target [x; y (assembly frame, m); z (platform offset from CAD pose, m)]
%#codegen
persistent st k t_ent tgt nerr
if isempty(st)
    st = 0; k = 1; t_ent = 0; tgt = P.xyz_home; nerr = 0;
end
pump_cmd = 0;
guard = 2*P.Ts - 1e-9;          % ignore the stale 'done' flag right after a new target
switch st
    case 0
        tgt = P.xyz_home;
        if t >= P.t_start, st = 1; k = 1; t_ent = t; end
    case 1                       % move above vial k; skip vials already full
        if fill_in(k) > 0.5
            k = k + 1; t_ent = t;
            if k > 9, k = 9; st = 5; end
        else
            tgt = [P.vial_x(k); P.vial_y(k); P.z_up];
            if (t - t_ent) >= guard && done_in > 0.5, st = 2; t_ent = t; end
        end
    case 2                       % lower nozzle
        tgt = [P.vial_x(k); P.vial_y(k); P.z_dn];
        if (t - t_ent) >= guard && done_in > 0.5, st = 3; t_ent = t; end
    case 3                       % dispense until FULL or timeout
        pump_cmd = 1;
        if fill_in(k) > 0.5
            pump_cmd = 0; st = 4; t_ent = t;
        elseif (t - t_ent) > P.T_disp_max
            pump_cmd = 0; nerr = nerr + 1; st = 4; t_ent = t;
        end
    case 4                       % raise, then next vial
        tgt = [P.vial_x(k); P.vial_y(k); P.z_up];
        if (t - t_ent) >= guard && done_in > 0.5
            t_ent = t;
            if k >= 9, st = 5; else, k = k + 1; st = 1; end
        end
    case 5
        tgt = P.xyz_home;
        if (t - t_ent) >= guard && done_in > 0.5, st = 6; end
    otherwise
        tgt = P.xyz_home;
end
xyz_tgt = tgt;  vial_idx = k;  state = st;  n_err = nerr;
end
