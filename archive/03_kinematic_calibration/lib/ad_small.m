function O = ad_small(xi)
%AD_SMALL  6x6 matrix Omega = [w^ 0; v^ w^] (paper, below Eq. 11).
%   (Named ad_small, not ad_se3: Windows cannot hold Ad_se3.m and ad_se3.m together.)
O = [hat3(xi(1:3)), zeros(3); hat3(xi(4:6)), hat3(xi(1:3))];
end
