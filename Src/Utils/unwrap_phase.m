function y = unwrap_phase(u)
%#codegen
persistent uPrev offset

if isempty(uPrev)
    uPrev = u;
    offset = 0;
end

du = u - uPrev;

if du > pi
    offset = offset - 2*pi;
elseif du < -pi
    offset = offset + 2*pi;
end

y = u + offset;
uPrev = u;
end
