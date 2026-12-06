function XI = s4_project_twists(XI, types)
%S4_PROJECT_TWISTS  Keep identified twists physically meaningful after an update.
%   Revolute: pitch removed (v perpendicular to w); |w| is kept free so a belt
%             ratio error (joint scale) can be identified.
%   Prismatic: w = 0; |v| is kept free so a lead-screw lead error can be identified.
for i = 1:size(XI, 2)
    if types(i) == 'P'
        XI(1:3, i) = 0;
    else
        u = XI(1:3, i)/norm(XI(1:3, i));
        XI(4:6, i) = XI(4:6, i) - (u'*XI(4:6, i))*u;
    end
end
end
