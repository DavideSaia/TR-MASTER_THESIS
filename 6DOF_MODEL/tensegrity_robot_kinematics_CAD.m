function [p,d,c] = tensegrity_robot_kinematics_CAD(x1,y1,alpha1,x2,y2,alpha2)
%Function useful to calculate the kinematics variation of the system points
%among the rigid bodies refrence frame 


%--------------ORIGIN IN C1 & C2--------------------
%--------------FIXED PARAMETERS---------------------
x_p1 = 58.4*1e-3;
x_d1 = 52.3*1e-3;
%x coordinates
x_p23 = -43.76*1e-3; %m 
x_p45 = -22.73*1e-3; 
x_d23 = -23.16*1e-3; %m 
x_d45 = 42.41*1e-3; 

%TEST
% x_p23 = -45.96*1e-3; %m 
% x_p45 = -21.66*1e-3; 
% x_d23 = -20.96*1e-3; %m 
% x_d45 = 41.34*1e-3; 

%y coordinates
y_p23 = 50*1e-3; %m 
y_p45 = 37.64*1e-3; 
y_d23 = 50*1e-3; %m 
y_d45 = 12.37*1e-3; 

%TEST
% y_p23 = 50*1e-3; %m 
% y_p45 = 35.71*1e-3; 
% y_d23 = 50*1e-3; %m 
% y_d45 = 14.28*1e-3; 

%-------------ROTATION MATRIX-------------------
R1 = [cos(alpha1) -sin(alpha1); sin(alpha1) cos(alpha1)];
R2 = [cos(alpha2) -sin(alpha2); sin(alpha2) cos(alpha2)];

%---------------POINTS DEFINITION-------------------------
%Point definition front among world frame 
c1 = [x1;y1];
p1 = c1 + R1*[x_p1;0];
p2 = c1 + R1*[x_p23;-y_p23];
p3 = c1 + R1*[x_p23;y_p23];
p4 = c1 + R1*[x_p45;-y_p45];
p5 = c1 + R1*[x_p45;y_p45];
%Point definition rear among world frame 
c2 = [x2;y2];
d1 = c2 + R2*[x_d1;0];
d2 = c2 + R2*[x_d23;-y_d23];
d3 = c2 + R2*[x_d23;y_d23];
d4 = c2 + R2*[x_d45;-y_d45];
d5 = c2 + R2*[x_d45;y_d45];
%Points vector
c = [c1 c2];
p = [p1 p2 p3 p4 p5];
d = [d1 d2 d3 d4 d5];

end


