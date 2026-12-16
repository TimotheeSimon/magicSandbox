function [moments, products] = inertiaMatrixToVectors(I)
%INERTIAMATRIXTOVECTORS Extract moments and products of inertia.
%
% Uses the convention:
%   I = [ Ixx  -Ixy  -Ixz
%        -Ixy   Iyy  -Iyz
%        -Ixz  -Iyz   Izz ]
%
% Outputs:
%   moments = [Ixx; Iyy; Izz]
%   products = [Ixy; Iyz; Izx]

    if ~isequal(size(I), [3, 3])
        error('Input inertia matrix must be 3-by-3.');
    end

    if norm(I - I.', 'fro') > 1e-10 * max(1, norm(I, 'fro'))
        error('Input inertia matrix must be symmetric.');
    end

    moments = diag(I);
    products = [-I(1,2); -I(2,3); -I(3,1)];
end