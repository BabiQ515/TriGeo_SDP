function error=tranerror(X1, X2,epsilon)

if nargin == 3
    error=abs(norm(X1(1:3,4)-X2(1:3,4))-epsilon);
else
    error=norm(X1(1:3,4)-X2(1:3,4));
end
end