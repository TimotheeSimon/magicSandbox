function [theta_hat_out,theta_dot_hat_out, omega_hat_out, bias_hat_out, trq_dist_hat_out, diag_P, r] ...
    = kfObserver(t, theta_meas, theta_dot_meas, omega_meas, ...
    u, P0, phi, G, S, H, R, F, B, dtUpdate, dtProp)

    persistent isInit;
    persistent x;
    persistent COV;
    persistent trq_dist_hat;
    persistent trq_dist_hat_prev;
    
    if isempty(isInit),         isInit = true; end
    if isempty(x),              x = zeros(4,1) ; end
    if isempty(COV),            COV = zeros(4,4); end
    if isempty(trq_dist_hat),   trq_dist_hat = 0; end
    if isempty(trq_dist_hat_prev),   trq_dist_hat_prev = 0; end
    
    r = zeros(3,1);
    I = eye(4);
    
    if isInit
        COV         = P0;
%         x           = [theta_meas theta_dot_meas omega_meas 0]';
    	x           = [0 0 0 0]';
        isInit    	= false;
    else
        z = [theta_meas theta_dot_meas omega_meas]';
        
        x               = phi * x + B(:,1) * u;
        
        GQG = dtProp*G*S*G' ...
            + 1/2 * (G*S*G'*F' + F*G*S*G') * dtProp^2 ...
            + 1/3 * F*G*S*G'*F' * dtProp^3;
        COV   = phi * COV * phi' + GQG;
        
        
        r = z - H*x;
        
        if mod(t,dtUpdate) < dtProp/2 + 1e-12
            M = H*COV*H' + R;
            if abs(r) < 3 * sqrt(diag(M))
                K = COV*H' / M;
                x = x + K * r;
                COV = (I - K*H)*COV*(I-K*H)' + K*R*K'; % Joseph form
    %             COV = (I - K*H)*COV;
            else
                disp('inconsistent');
            end
            
        end
    end
   
    theta_hat_out       = x(1);
    theta_dot_hat_out   = x(2);
    omega_hat_out       = x(3);
    bias_hat_out      	= x(4);
    trq_dist_hat_out    = trq_dist_hat;
    diag_P              = diag(COV);
end

