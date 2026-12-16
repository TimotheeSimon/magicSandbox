function sw = preprocSw1Dof(sw, dke)

%% local variables
m       = dke.assembly.mass; % [kg] total mass
l       = dke.assembly.COM(3); % [m] distance to CoM
g       = dke.g; % [m/s²] gravitationnal acceleration
I       = dke.assembly.I_O(1,1); % [kgm²] pendulum total inertia around O
Iw      = dke.rwB.I_G(2,2); % [kgm²] reaction wheel inertia around it rotation axis
cst1    = dke.motorA.cst1;
cst2	= dke.motorA.cst2;
sf      = dke.stability_factor;

%% ### Initial State ###
sw.initState.theta      = dke.initState.theta;
sw.initState.theta_dot  = dke.initState.theta_dot;
sw.initState.omega      = dke.initState.omega;

%% ### Torque Precompensation ###

sw.m       = dke.assembly.mass; % [kg] total mass
sw.l       = dke.assembly.COM(3); % [m] distance to CoM
sw.g       = dke.g; % [m/s²] gravitationnal acceleration
sw.I       = dke.assembly.I_O(1,1); % [kgm²] pendulum total inertia around O
sw.Iw      = dke.rwB.I_G(2,2); % [kgm²] reaction wheel inertia around it rotation axis
sw.f       = dke.motorA.f; % [Nm/(rad/s)] viscous friction coefficient
sw.R       = dke.motorA.R; % [Ohm] armature resistance
sw.k       = dke.motorA.k; % [rad/s/V or Nm/A] motor constant
%% ### Kalman Observer ###

A = [   0 1 0 0;
    	sf*m*l*g/I 0 cst1/I 0;
     	-sf*m*l*g/I 0 -cst1*(I+Iw)/(I*Iw) 0;
      	0 l 0 0];

B = [0 -cst2/I cst2*(I+Iw)/(I*Iw) 0]';

sw.kf.H = [1 0 0 1; 
            0 1 0 0; 
            0 0 1 0];

% Continuous State Space form
sw.kf.css = ss(A,B,sw.kf.H,[]);

% Discret State Space form
sw.kf.ssd = c2d(sw.kf.css,sw.Ts, 'zoh');

%% ### LQR ###

A = A(1:3,1:3);
B = B(1:3);
C = eye(3);

% Continuous State Space form
sw.lqr.css = ss(A,B,C,[]);

% Discret State Space form
sw.lqr.ssd = c2d(sw.lqr.css,sw.Ts, 'zoh');

[Klqr, ~, poles] = dlqr(sw.lqr.ssd.A, sw.lqr.ssd.B, sw.lqr.Q, sw.lqr.R);
sw.lqr.K = Klqr;

if ~all(abs(poles) < 1)
    disp('UNSTABLE - some poles are ouside unit circle!');
end

% control input filter
u_filter_continuous = tf([sw.lqr.Ks*sw.lqr.wc^2],[1 2*sw.lqr.xi*sw.lqr.wc sw.lqr.wc^2]);
sw.lqr.u_filter = c2d(u_filter_continuous,sw.Ts);


