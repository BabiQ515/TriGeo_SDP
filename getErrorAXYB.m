function xyzError = getErrorAXYB(X_f, Y_f, XActual, YActual,epsilon)
% Compute the rotational and translational errors for X, Y 

    xyzError(1) = roterror(X_f, XActual);
    xyzError(2) = roterror(Y_f, YActual);
    
    if nargin==5
        xyzError(3) = tranerror(X_f, XActual,epsilon);
        xyzError(4) = tranerror(Y_f, YActual,epsilon);
    else
        xyzError(3) = tranerror(X_f, XActual);
        xyzError(4) = tranerror(Y_f, YActual);
    end

end