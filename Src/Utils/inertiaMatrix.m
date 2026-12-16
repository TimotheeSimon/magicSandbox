function I = inertiaMatrix(Ivec, Pvec)
%INERTIAMATRIX Construct a 3-by-3 inertia tensor.
%   Ivec = [Ixx; Iyy; Izz]
%   Pvec = [Ixy; Iyz; Izx]
%

    validateattributes(Ivec, {'numeric'}, {'real', 'vector', 'numel', 3});
    validateattributes(Pvec, {'numeric'}, {'real', 'vector', 'numel', 3});

    Ivec = Ivec(:);
    Pvec = Pvec(:);

    I = [ Ivec(1),  Pvec(1),  Pvec(3);
          Pvec(1),  Ivec(2),  Pvec(2);
          Pvec(3), Pvec(2),  Ivec(3)];
end
