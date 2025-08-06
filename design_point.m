function [optTWRValue, optWSR] = design_point(constr, maxTWR)
    % design_point: This function identifies the optimal design point for an aircraft by minimizing the 
    % thrust-to-weight ratio (TWR) from a set of maximum TWR values. It returns the optimal TWR and 
    % the corresponding wing-loading restriction (WSR).
    %
    % Inputs:
    %   constr - A structure containing aircraft constraint information, including the WSR vector
    %   maxTWR - A vector of maximum thrust-to-weight ratio values for various conditions
    %
    % Outputs:
    %   optTWRValue - The optimal (minimum) thrust-to-weight ratio
    %   optWSR - The corresponding wing loading for the optimal TWR
    
    [~, optIndex] = min(maxTWR);  % Find the index of the minimum TWR value
    optTWRValue = maxTWR(optIndex);  % Get the optimal (minimum) TWR value
    optWSR = constr.wsr(optIndex) / cons.GRAV;  % Calculate the optimal wing loading by converting WSR to g-units
end
