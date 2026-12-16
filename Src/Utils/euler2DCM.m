function C = euler2DCM(sequence, angles)
%EULERDCM Build a DCM from an Euler-axis sequence and three angles.
%   sequence : three axis numbers, e.g. [3 2 1] or 321
%   angles   : three angles in radians, corresponding to sequence order
%   C        : active DCM; for column vectors, vRotated = C * v
%
%   Rotations are applied in the order specified by sequence.

    if isnumeric(sequence) && isscalar(sequence)
        sequence = num2str(sequence);
        sequence = sequence(sequence ~= ' ');
        axes = arrayfun(@(c) str2double(c), sequence);
    else
        axes = sequence(:).';
    end

    validateattributes(axes, {'numeric'}, ...
        {'real', 'vector', 'numel', 3, 'integer', '>=', 1, '<=', 3});
    validateattributes(angles, {'numeric'}, ...
        {'real', 'vector', 'numel', 3});

    angles = angles(:).';
    C = eye(3);

    for k = 1:3
        a = angles(k);
        c = cos(a);
        s = sin(a);

        switch axes(k)
            case 1
                R = [1  0  0;
                     0  c -s;
                     0  s  c];
            case 2
                R = [ c  0  s;
                      0  1  0;
                     -s  0  c];
            case 3
                R = [c -s  0;
                     s  c  0;
                     0  0  1];
        end

        C = R * C;
    end
end