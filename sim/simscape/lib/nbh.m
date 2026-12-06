function nb = nbh(hb)
%NBH  Return unique connected block handles for a block handle hb.
pc = get_param(hb, 'PortConnectivity'); nb = [];
for p = 1:numel(pc), nb = [nb; pc(p).SrcBlock(:); pc(p).DstBlock(:)]; end %#ok<AGROW>
nb = unique(nb(nb > 0));
end
