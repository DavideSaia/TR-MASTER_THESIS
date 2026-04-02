function [x] = spring_displacement(p_front,d_rear)
%function for the calculation of the springs displacement of tensegrity
%robot


% x1 = norm(p_front(1:2,1)-d_rear(1:2,1));%P2-D2
% x2 = norm((p_front(1:2,1))-(d_rear(1:2,2)));%P2-D1
% x3 = norm((p_front(1:2,3))-(d_rear(1:2,2)));%P3-D1
% x4 = norm(p_front(1:2,3)-d_rear(1:2,3));%P3-D3

%Delta cad results
% delta_px = 41.3545;
% delta_py = 46.4020;
% delta_dx = 30.7845;
% delta_dy = 37.3920;

%Compute the displacement
x1 = norm(p_front(1:2,2)-d_rear(1:2,2));%P2-D2
x2 = norm(p_front(1:2,5)-d_rear(1:2,5));%P5-D5
x3 = norm(p_front(1:2,4)-d_rear(1:2,4));%P4-D4
x4 = norm(p_front(1:2,3)-d_rear(1:2,3));%P3-D3

%Output vector
x = [x1;x2;x3;x4];
end

