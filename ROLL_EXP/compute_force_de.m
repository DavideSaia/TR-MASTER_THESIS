function F_DE = compute_force_de(l_DE,C)
    %LENGHT
    L1 = 23.5*1e-3; %m
    L2 = 77.7*1e-3; %m
    L3 = 0.05*1e-3; %m
    %COMPUTE POTENTIAL ENERGY OF DE
    V_DE= 0;
    %applied the formula
    s = ( l_DE^2 ) / ( L1^2 ) + (2*L1 / l_DE) - 3;  
    for j = 1:3
            V_DE = V_DE + 2 * L1 * L2 * L3 * C(j,1) * (s ^ j);     
    end
    %COMPUTE FORCE
    F_DE = jacobian(V_DE,l_DE);
end