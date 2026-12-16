function isInertiaMatrix = checkInertiaProperties(J)

% Inputs
% J [kg.m²] inertia matrix to be tested
%
% Outputs
% isInertiaMatrix (1 if OK, 0 if NOK)

% Check properties (P1) to (P4)
isInertiaMatrix = 1;
propP1 = 'OK';
propP2 = 'OK';
propP3 = 'OK';
propP4 = 'OK';

% Check symmetry (P1), with relative tolerance of 0.1% here
if max(svd(J-J')) > 1e-3*min(svd(J))
    propP1 = 'NOK!!!';
    isInertiaMatrix = 0;
end
% Check definite positive (P2)
diagJ = eig(J);
if ~isreal(J) || min(diagJ)<0
    propP2 = 'NOK!!!';
    isInertiaMatrix = 0;
end
% Check diagonal terms (P3)
if J(1,1)>J(2,2)+J(3,3) || J(2,2)>J(1,1)+J(3,3) || J(3,3)>J(1,1)+J(2,2)
   propP3 = 'NOK!!!';
   isInertiaMatrix = 0;
end
% Check non-diagonal terms (P4)
if abs(J(1,2))>J(3,3)/2 || abs(J(1,3))>J(2,2)/2 || abs(J(2,3))>J(1,1)/2
   propP4 = 'NOK';
   isInertiaMatrix = 0;
end

if ~isInertiaMatrix
    error('Inertia matrix is not physical')
end
end