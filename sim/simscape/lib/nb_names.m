function nm = nb_names(b)
%NB_NAMES  Return connected neighbour block names for block path b.
nm = {};
for x = nbh(get_param(b, 'Handle'))'
    nm{end+1} = regexprep(get_param(x, 'Name'), 'SCARA_Robot.*$', ''); %#ok<AGROW>
end
end
