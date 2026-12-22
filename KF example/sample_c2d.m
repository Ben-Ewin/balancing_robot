function [f,g,q] = sample_c2d(a,b,qdot,D)

%Get number of states and construct big matrix in a similar manner to [1]
n   = size(a,1);
% p   = size(c,1);
% r12 = zeros(n,p);
i   = eye(n);
z   = zeros(n);
C   = [-a   i   z   z   z;
	    z  -a  qdot   z   z;
	    z   z  a'   i   z;
	    z   z   z   z   i;
	    z   z   z   z   z];
   
% Take matrix exponential and extract key sub-matrices   
eC = expm(C*D);
%eC = padm(C,D,3);
f3 = eC(2*n+1:3*n,2*n+1:3*n);
g2 = eC(n+1:2*n,2*n+1:3*n);
g3 = eC(2*n+1:3*n,3*n+1:3*n+n);

f  = f3';
g  = g3'*b;
q  = f3'*g2;

% %Form part of sampled system that depends on integration time d
% h2 = eC(n+1:2*n,3*n+1:3*n+n);
% h3 = eC(2*n+1:3*n,4*n+1:5*n);
% k1 = eC(1:n,3*n+1:4*n);
% s  = (f3'*h2*c'+g3'*r12)/D;
% h  = (c*g3')/D;
% d  = (c*h3'*b)/D;
% r  = (c*(f3'*k1 + (f3'*k1)')*c' + c*h3'*r12 + r12'*h3*c')/D/D + r2/D;


end