function [p,d,c] = tensegrity_robot_kinematics_CAD_2DOF(x1, x2)
%Function useful to calculate the kinematics variation of the system points
%among the rigid bodies reference frame
%
% VERSION 2DOF: solo traslazioni lungo x
%   - y1 = 0, y2 = 0  (nessuna traslazione verticale)
%   - alpha1 = 0, alpha2 = 0  (nessuna rotazione)
%
% INPUT:
%   x1 : posizione orizzontale del corpo anteriore [m]
%   x2 : posizione orizzontale del corpo posteriore [m]
%
% OUTPUT:
%   p  : punti del corpo anteriore nel frame mondo [2x5]
%   d  : punti del corpo posteriore nel frame mondo [2x5]
%   c  : centri dei due corpi [2x2]

%--------------FIXED PARAMETERS---------------------
x_p1  =  58.4*1e-3;
x_d1  =  52.3*1e-3;

%x coordinates
x_p23 = -43.76*1e-3;
x_p45 = -22.73*1e-3;
x_d23 = -23.16*1e-3;
x_d45 =  42.41*1e-3;

%y coordinates
y_p23 = 50.00*1e-3;
y_p45 = 37.64*1e-3;
y_d23 = 50.00*1e-3;
y_d45 = 12.37*1e-3;

%-------------ROTATION MATRIX (alpha=0 => identita')-------------------
% R1 = R2 = eye(2)  =>  R*v = v

%---------------POINTS DEFINITION-------------------------
% Corpo anteriore (centro c1 = [x1; 0])
c1 = [x1; 0];
p1 = c1 + [x_p1;  0      ];
p2 = c1 + [x_p23; -y_p23 ];
p3 = c1 + [x_p23;  y_p23 ];
p4 = c1 + [x_p45; -y_p45 ];
p5 = c1 + [x_p45;  y_p45 ];

% Corpo posteriore (centro c2 = [x2; 0])
c2 = [x2; 0];
d1 = c2 + [x_d1;  0      ];
d2 = c2 + [x_d23; -y_d23 ];
d3 = c2 + [x_d23;  y_d23 ];
d4 = c2 + [x_d45; -y_d45 ];
d5 = c2 + [x_d45;  y_d45 ];

%Output
c = [c1 c2];
p = [p1 p2 p3 p4 p5];
d = [d1 d2 d3 d4 d5];

end