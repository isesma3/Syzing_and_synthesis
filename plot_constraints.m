function plot_constraints(constraintValues, optWSR, optTWRValue, wsrRestr, maxTWR, wsr)
    % plot_constraints: This function plots the aircraft performance constraints against wing loading (WSR) 
    % and thrust-to-weight ratio (TWR). It also marks the optimal design point and feasible space for the aircraft.
    %
    % Inputs:
    %   constraintValues - A structure containing the TWR constraint values for each flight phase
    %   optWSR - The optimal wing-loading restriction (WSR)
    %   optTWRValue - The optimal thrust-to-weight ratio (TWR)
    %   wsrRestr - Wing-loading restriction for feasible space
    %   maxTWR - Maximum thrust-to-weight ratio for each WSR
    %   wsr - Wing-loading values [N/m^2]

    figure(1);  % Create a new figure for the plot

    % Plot the constraint curves for different mission phases
    plot(wsr/cons.GRAV, constraintValues.takeoffConst)   % Plot takeoff constraint
    hold on  % Hold the plot for additional constraints
    plot(wsr/cons.GRAV, constraintValues.climb1Const)    % Plot first climb constraint (Climb 1)
    plot(wsr/cons.GRAV, constraintValues.acc1Const)      % Plot acceleration constraint (Acceleration 1)
    plot(wsr/cons.GRAV, constraintValues.climb2Const)    % Plot second climb constraint (Climb 2)
    plot(wsr/cons.GRAV, constraintValues.climb3Const)    % Plot third climb constraint (Climb 3)
    plot(wsr/cons.GRAV, constraintValues.cruise1Const)   % Plot cruise constraint (Cruise 1)
    plot(wsr/cons.GRAV, constraintValues.appr1Const)     % Plot first approach constraint (Approach 1)
    plot(wsr/cons.GRAV, constraintValues.missAprrConst)  % Plot missed approach constraint
    plot(wsr/cons.GRAV, constraintValues.cruise2Const)   % Plot second cruise constraint (Cruise 2)
    plot(wsr/cons.GRAV, constraintValues.loiterCont)     % Plot loiter constraint
    plot(wsr/cons.GRAV, constraintValues.appr2Const)     % Plot second approach constraint (Approach 2)

    % Mark the landing constraint with a vertical line
    xline(constraintValues.landConst, 'LineWidth', 2);   % Vertical line for landing constraint

    % Additional constraints
    yline(constraintValues.secSegConst, 'LineWidth', 2); % Horizontal line for second segment constraint
    plot(wsr/cons.GRAV, constraintValues.ceilConst)      % Plot ceiling constraint
    plot(wsr/cons.GRAV, constraintValues.extraApprConst) % Plot extra approach constraint
    plot(wsr/cons.GRAV, constraintValues.bankConst)      % Plot banked turn constraint

    % Plot the optimum point on the constraint diagram
    plot(optWSR, optTWRValue, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');  % Red marker for optimum design point
    
    % Plot the feasible space using a shaded area
    fill([wsrRestr, fliplr(wsrRestr)], [maxTWR, fliplr(1.2 * ones(size(wsrRestr)))], 'cyan', 'FaceAlpha', 0.2, ...
        'HandleVisibility', 'off');  % Feasible design space

    % Add grid, labels, legend, and title
    grid on
    xlabel('$W_{TO}/S$ [kg/m$^2$]', 'Interpreter', 'latex');  % X-axis label: Wing loading
    ylabel('$T_{SL}/W_{TO}$ [--]', 'Interpreter', 'latex');   % Y-axis label: Thrust-to-weight ratio (T/W)
    legend('TakeOff', 'Climb 1', 'Acceleration 1', 'Climb 2', 'Climb 3', 'Cruise 1', 'Approach 1', 'Missed approach', ...
        'Cruise 2', 'Loiter', 'Approach 2', 'Landing', 'Ceiling', 'Extra approach', 'Bank turn', ...
        'Location', 'northeast')  % Legend for the plotted constraint lines

    title('Optimum Design Point on Constraint Diagram');  % Add title to the plot
    hold off;  % Release the plot hold
end
