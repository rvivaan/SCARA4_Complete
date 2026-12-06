function rig_joint(blk, isPrism, tag)
%RIG_JOINT  Wire a Simscape joint for inverse dynamics (input motion, computed & sensed torque/force).
par = get_param(blk, 'Parent'); p0 = conn(blk);
set_dyn(blk, {'^MotionActuationMode$', 'MotionActuationMode$'}, 'InputMotion');
if isPrism, set_computed(blk, 'Force'); else, set_computed(blk, 'Torque'); end
p1 = conn(blk); qPort = setdiff(p1, p0);
if numel(qPort) ~= 1, ph = get_param(blk,'PortHandles'); qPort = ph.LConn(end); end
if isPrism, set_sense(blk, 'Force'); else, set_sense(blk, 'Torque'); end
p2 = conn(blk); fPort = setdiff(p2, p1);
if numel(fPort) ~= 1, ph = get_param(blk,'PortHandles'); fPort = ph.RConn(end); end
if isPrism, uIn = 'm'; uOut = 'N'; else, uIn = 'rad'; uOut = 'N*m'; end
pos = get_param(blk, 'Position'); x = pos(1); y = pos(2);
fw = add_block('simulink/Sources/From Workspace', [par '/traj_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['traj_' tag], 'Interpolate','on', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [x-330 y-60 x-250 y-40]);
sp = add_block('nesl_utility/Simulink-PS Converter', [par '/S2PS_' tag], 'MakeNameUnique','on', ...
    'Position', [x-200 y-60 x-170 y-40]);
set_param(sp, 'Unit', uIn);
try
    set_param(sp, 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
        'InputFilterTimeConstant', '0.004');
catch
    warning('Set 2nd-order input filtering on %s manually.', getfullname(sp));
end
ps = add_block('nesl_utility/PS-Simulink Converter', [par '/PS2S_' tag], 'MakeNameUnique','on', ...
    'Position', [x+180 y+60 x+210 y+80]);
set_param(ps, 'Unit', uOut);
tw = add_block('simulink/Sinks/To Workspace', [par '/tau_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['tau_' tag], 'SaveFormat', 'Timeseries', 'Position', [x+250 y+60 x+330 y+80]);
hf = get_param(fw,'PortHandles'); hs = get_param(sp,'PortHandles');
hp = get_param(ps,'PortHandles'); ht = get_param(tw,'PortHandles');
add_line(par, hf.Outport(1), hs.Inport(1));
add_line(par, hs.RConn(1), qPort, 'autorouting','on');
add_line(par, fPort, hp.LConn(1), 'autorouting','on');
add_line(par, hp.Outport(1), ht.Inport(1));
end
