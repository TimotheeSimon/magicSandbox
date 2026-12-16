function IA = shiftInertia(IG, GA, m)
%SHIFTINERTIA Shift a body's inertia tensor from G to A using Huygens' theorem.
%   IG : 3-by-3 inertia tensor about point G
%   GA : 3-by-1 vector from G to A
%   m  : body mass
%   IA : 3-by-3 inertia tensor about point A
%
%   Parallel-axis theorem:
%       IA = IG + m * ((r.' * r) * eye(3) - r * r.')
%   where r = GA.

    validateattributes(IG, {'numeric'}, {'real', 'size', [3, 3]});
    validateattributes(GA, {'numeric'}, {'real', 'vector', 'numel', 3});
    validateattributes(m,  {'numeric'}, {'real', 'scalar', 'nonnegative'});

    r = GA(:);
    IA = IG + m * ((r.' * r) * eye(3) - r * r.');
end