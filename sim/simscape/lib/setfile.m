function setfile(r, full)
%SETFILE  Write a geometry file parameter back, preserving single quotes if present.
if r.quoted, set_param(r.blk, r.prm, ['''' full '''']);
else,        set_param(r.blk, r.prm, full); end
end
