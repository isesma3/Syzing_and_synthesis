MATLAB Aircraft Design Sizing and Synthesis Tool

Overview
This MATLAB tool is designed to perform aircraft sizing and synthesis analysis using an energy-based approach. It allows users to calculate critical parameters such as thrust-to-weight ratio (T/W) and wing loading (W/S) for a given aircraft mission profile. The tool can evaluate mission phases such as takeoff, climb, cruise, descent, and landing, providing results that converge to an optimal design point.

Structure of the Tool

The tool is structured into multiple MATLAB scripts that each serve specific functions in the analysis workflow:

Main Files:
- main.m: The main file to run the tool. It controls the flow of the entire analysis by calling various functions for constraint and mission analysis.
- AircraftConstraints.m: Contains the equations and logic for performing constraint analysis, including takeoff, climb, and cruise constraints.
- AircraftMission.m: Handles the mission analysis portion, computing the aircraft’s fuel consumption and weight fractions for each phase of the mission.
- calculate_constraints.m: Evaluates specific performance constraints based on the user’s input parameters (e.g., thrust-to-weight ratio, wing loading).
- design_point.m: Iteratively calculates the final design point by adjusting the input parameters until convergence is reached.

Support Functions:
- ExtFunctions.m: Contains additional helper functions for aerodynamic calculations and engine performance evaluations.
- plot_constraints.m: Generates plots for visualizing the constraint analysis results, showing the feasible design space in terms of T/W and W/S.
- mission_analysis.m: Computes the weight breakdown and fuel consumption for the entire mission, providing outputs on fuel reserves and final aircraft weight.

How to Use the Tool

Step-by-Step Instructions:
1. Set Inputs:
   - Adjust engine and aerodynamic parameters in ExtFunctions.m, such as specific fuel consumption (TSFC), thrust lapse rate, and drag coefficients.
   - Open main.m and change initial potential initial inputs such as takeoff weight guess.

2. Run the Tool:
   - Run main.m in MATLAB. This script will automatically call the necessary functions to perform the constraint analysis and mission sizing.
   - The tool will iterate over the input values, adjusting weight fractions and mission parameters until the design converges to a stable solution.

3. View Outputs:
   - After running the tool, the results will be displayed, including key parameters such as the final T/W ratio and W/S ratio.
   - Use the plot_constraints.m function to visualize the constraint analysis results. This will generate a plot showing the feasible design space for T/W and W/S.

4. Refine the Design:
   - If the results need adjustment, modify the input values in the control files (cons.m, ExtFunctions.m) and rerun the tool.

Outputs
- Thrust-to-Weight Ratio (T/W): This parameter is a critical design factor and represents the thrust required for the aircraft at takeoff.
- Wing Loading (W/S): This is the amount of weight supported per unit area of the wing, a key factor in determining the aircraft’s lift performance.
- Constraint Analysis Plots: These show the feasible design space for T/W and W/S, allowing you to visualize how well your design meets performance constraints.

Key Assumptions
- Standard atmosphere is used for all calculations.
- The aircraft is treated as a point mass, meaning no consideration is given to moments or dynamic stability effects.
- Thrust lapse and specific fuel consumption are based on simplified models for engine performance across different altitudes and Mach numbers.

File List
- main.m: Main script to run the tool.
- AircraftConstraints.m: Script for constraint analysis.
- AircraftMission.m: Script for mission analysis.
- calculate_constraints.m: Calculates key performance constraints.
- design_point.m: Determines the final design point based on iterations.
- ExtFunctions.m: Helper functions for aerodynamic and propulsion calculations.
- mission_analysis.m: Performs mission phase calculations.
- plot_constraints.m: Plots the design constraint space.
- cons.m: Contains user-defined inputs for the analysis.

Requirements
- MATLAB (R2020b or later) is required to run the scripts.
- No external toolboxes are necessary.

Contact
For any questions or issues regarding the tool, please contact Ismael Rodríguez Sesma at isesma3@gatech.edu.
