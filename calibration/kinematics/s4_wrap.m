function x = s4_wrap(x)
%S4_WRAP  Wrap angle(s) to [-pi, pi).
x = mod(x + pi, 2*pi) - pi;
end
