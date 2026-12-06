function h = conn(blk)
%CONN  Collect all physical LConn and RConn port handles of a Simscape block.
ph = get_param(blk, 'PortHandles');
h  = [ph.LConn(:); ph.RConn(:)];
end
