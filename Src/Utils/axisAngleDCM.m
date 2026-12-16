function C = axisAngleDCM(axis, angle)
%AXISANGLED?M Create a direction cosine matrix from an axis and angle.
%   axis  : 3-element rotation-axis vector
%   angle : rotation angle in radians
%   C     : 3-by-3 active, right-handed rotation matrix
%
%   For column vectors, the rotated vector is v_rotated = C * v.

    validateattributes(axis,  {'numeric'}, {'real', 'vector', 'numel', 3});
    validateattributes(angle, {'numeric'}, {'real', 'scalar'});

    axis = axis(:);
    axisNorm = norm(axis);

    if axisNorm == 0
        error('The rotation axis must be nonzero.');
    end

    u = axis / axisNorm;

    U = [     0, -u(3),  u(2);
           u(3),     0, -u(1);
          -u(2),  u(1),     0];

    C = eye(3) + sin(angle) * U + (1 - cos(angle)) * (U * U);
end