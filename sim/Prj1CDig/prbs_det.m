function y=prbs_det(N,b,m);

% y=prbs_det(N,b,m,seed)
% generates a PRBS signal with length N and with b
% bits each value is held during m sampling times.
% For b=8 the PRBS will not be an m-sequence.

% Luis A. Aguirre - BH 18/10/95
% - revision 01/02/1999



y=zeros(1,N);
% MSB first, so that x(1) is the newest bit and x(b) the one about to be
% shifted out -- matching the bit order of the C register.
%x=logical(bitget(seed,b:-1:1));
x = logical([0 1 1 1 1 0 1 1 0 1 0 0 1 1 1 0]);

j=1; % for most cases the XOR of the last bit is with the
% one before the last. The exceptions are
if b==5
   j=2;
elseif b==7
   j=3;
elseif b==9
   j=4;
elseif b==10
   j=3;
elseif b==11
   j=2;
end;
for i=1:N/m
  y(m*(i-1)+1:m*i)=x(b)*ones(1,m);
  x=[ xor(y(m*(i-1)+1),x(b-j)) x(1:b-1)];
end;

