% Writes a calculation trace to a text file, for checking the sizing math
% by hand. Each calculation is written as the equation, then the equation
% with its values subbed in, then the result.
%
% Usage (see traceInputs.m)
%   tracer = CalcTrace(fileName);
%   tracer.known('S', S, 'ft^2', 'planform area');
%   tracer.equation('AR', 'b^2 / S', AR, '', 'b', b, 'S', S);
%   tracer.close();
% -------------------------------------------------------------------------
% Dependencies
%   1) AeroModel.m (drag() and angle() lookups)
%   2) MotorPropAssy.m and ESC.m (propPower())
% -------------------------------------------------------------------------
% Assumptions
%   1) Equations passed to equation() are valid MATLAB expressions in the
%       variable names passed with them
% -------------------------------------------------------------------------
% Comments
%   1) equation() also evaluates the printed equation with the printed
%       variables and compares it with the value the sizing code actually
%       used. A difference is marked 'CHECK' in the file and counted
%   2) Values are printed to 6 significant figures, so redoing a line by
%       hand can differ in the last digit
%   3) Handle class, so every trace script writes to the same file
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------
classdef CalcTrace < handle

    properties (SetAccess = private)
        fileName (1,1) string
        fid = -1
        mismatches = 0
    end

    methods

        function obj = CalcTrace(fileName)
            % Full path, so close() prints where the file really is
            if isempty(regexp(fileName, "^([A-Za-z]:|[\\/])", "once"))
                fileName = fullfile(pwd, fileName);
            end
            obj.fileName = fileName;
            obj.fid = fopen(fileName, "w", "n", "UTF-8");
            if obj.fid < 0
                error("Can't open calculation trace file ""%s"" for writing", fileName);
            end
        end

        function section(obj, titleText)
            fprintf(obj.fid, "\n%s\n%s\n%s\n", repmat('=', 1, 72), titleText, repmat('=', 1, 72));
        end

        function sub(obj, titleText)
            fprintf(obj.fid, "\n--- %s ---\n", titleText);
        end

        function note(obj, fmt, varargin)
            fprintf(obj.fid, "  Note: %s\n", sprintf(fmt, varargin{:}));
        end

        function known(obj, name, value, unit, source)
            fprintf(obj.fid, "  %-22s = %-12s %-10s (%s)\n", name, CalcTrace.num(value), unit, source);
        end

        function equation(obj, name, expr, result, unit, varargin)
        % name = expr, then expr with values subbed in, then the result.
        % varargin is pairs of variable name and value used in expr
        % -----------------------------------------------------------------
            names = string(varargin(1:2:end));
            values = varargin(2:2:end);
            [tokens, parts] = regexp(char(expr), '(?<![A-Za-z0-9_.])[A-Za-z]\w*', 'match', 'split');
            subbed = parts{1};
            for k = 1:numel(tokens)
                iVar = find(names == tokens{k}, 1);
                if isempty(iVar)
                    piece = tokens{k}; % function name or constant like pi
                else
                    piece = CalcTrace.num(values{iVar});
                    if values{iVar} < 0
                        piece = ['(' piece ')'];
                    end
                end
                subbed = [subbed piece parts{k + 1}]; %#ok<AGROW>
            end
            fprintf(obj.fid, "  %s = %s\n      = %s\n      = %s %s\n", name, expr, subbed, CalcTrace.num(result), unit);
            f = str2func("@(" + strjoin(names, ",") + ") " + expr);
            obj.check(f(values{:}), result);
        end

        function lookup(obj, name, x, xTable, yTable, result, unit, source)
        % Linear interpolation (or extrapolation off the ends) in a table,
        % showing the two rows used
        % -----------------------------------------------------------------
            keep = ~isnan(xTable(:)) & ~isnan(yTable(:));
            xs = xTable(:);
            ys = yTable(:);
            [xs, order] = sort(xs(keep));
            ys = ys(keep);
            ys = ys(order);
            i = find(xs <= x, 1, "last");
            if isempty(i)
                i = 1;
            end
            i = min(i, numel(xs) - 1);
            fprintf(obj.fid, "  %s: lookup in %s, between rows (%s, %s) and (%s, %s)\n", name, source, ...
                CalcTrace.num(xs(i)), CalcTrace.num(ys(i)), CalcTrace.num(xs(i + 1)), CalcTrace.num(ys(i + 1)));
            obj.equation(name, "y1 + (x - x1) / (x2 - x1) * (y2 - y1)", result, unit, ...
                "x", x, "x1", xs(i), "x2", xs(i + 1), "y1", ys(i), "y2", ys(i + 1));
        end

        function drag(obj, aero, name, CL, result)
        % Drag coefficient at CL from the aero model
        % -----------------------------------------------------------------
            if aero.dragSource == "estimate"
                obj.equation(name, "CD0 + CL^2 / (pi * e * AR)", result, "", ...
                    "CD0", aero.CD0, "CL", CL, "e", aero.e, "AR", aero.AR);
                return;
            end
            CDi = CL^2 / (pi * aero.e * aero.AR);
            if aero.dragSource == "wingBody"
                table = aero.simCD;
                low = aero.simCDLow;
                tableName = name;
                tableResult = result;
            else
                table = aero.simCD0;
                low = aero.simCD0Low;
                tableName = name + "_0";
                tableResult = result - CDi;
            end
            CLClamped = min(CL, aero.simCL(end));
            if CLClamped < aero.simCL(1)
                obj.note("CL %s is below the sim table, using the parabola through its 3 lowest rows", CalcTrace.num(CL));
                obj.equation(tableName, "p1 * CL^2 + p2 * CL + p3", tableResult, "", ...
                    "p1", low(1), "p2", low(2), "p3", low(3), "CL", CLClamped);
            else
                obj.lookup(tableName, CLClamped, aero.simCL, table, tableResult, "", "wing-body (CL, CD)");
            end
            if aero.dragSource == "wingBodyCD0"
                obj.equation(name, "CD_0 + CL^2 / (pi * e * AR)", result, "", ...
                    "CD_0", tableResult, "CL", CL, "e", aero.e, "AR", aero.AR);
            end
        end

        function angle(obj, aero, name, CL, result)
        % Angle of attack at CL from the aero model, shown in deg
        % -----------------------------------------------------------------
            if aero.liftSource == "airfoil"
                obj.equation(name, "(CL / a + alphaL0) * 180 / pi", result * 180 / pi, "deg", ...
                    "CL", CL, "a", aero.a, "alphaL0", aero.alphaL0);
            else
                obj.lookup(name, min(CL, aero.simCL(end)), aero.simCL, aero.simAlpha * 180 / pi, ...
                    result * 180 / pi, "deg", "wing-body (CL, alpha)");
            end
        end

        function propPower(obj, titleText, state, assy, bc, v, esc, numMotors, loss)
        % The whole chain behind one powerState: thrust per motor, RPM and
        % shaft power from the prop table, motor, ESC and battery
        % -----------------------------------------------------------------
            obj.sub(titleText + " : propulsion power state");
            if ~isfield(state, "table") || isempty(state.table) || ~state.feasible
                obj.note("No feasible power state, nothing to trace");
                return;
            end
            bcData = assy.perfData.(bc);
            motor = assy.motor;
            REff = motor.R;
            IoEff = motor.I_o;
            RName = "R";
            IoName = "Io";
            etaESC = esc.eta;
            if isfield(bcData, "calibration")
                REff = bcData.calibration.REff;
                IoEff = bcData.calibration.IoEff;
                RName = "REff";
                IoName = "IoEff";
                etaESC = bcData.calibration.etaESC;
                obj.note("Calibrated powertrain: REff and IoEff cover ESC, motor and wiring together, so etaESC = 1");
            end
            T = state.TTarget;
            if isfield(state, "TReq") && abs(T - state.TReq) > 1e-9 * abs(state.TReq)
                obj.note("%s N asked for, but the prop can't give that here, so %s N is used", CalcTrace.num(state.TReq), CalcTrace.num(T));
            end
            obj.known("v", v, "m/s", "airspeed for this state");
            TPer = T / numMotors / (1 - loss);
            obj.equation("TPerMotor", "T / numMotors / (1 - loss)", TPer, "N", ...
                "T", T, "numMotors", numMotors, "loss", loss);

            tab = state.table;
            i = find(tab.T <= TPer, 1, "last");
            i = max(1, min([i, numel(tab.T) - 1]));
            for k = [i, i + 1]
                blockName = "RPM" + sprintf("%d", round(tab.RPM(k)));
                if isfield(bcData, blockName) && abs(tab.RPM(k) - round(tab.RPM(k))) < 1e-9
                    blk = bcData.(blockName);
                    obj.lookup("T_" + blockName, v, blk.v, blk.T, tab.T(k), "N", "prop table " + blockName + " (v m/s, T N)");
                    obj.lookup("P_" + blockName, v, blk.v, blk.P, tab.P(k), "W", "prop table " + blockName + " (v m/s, P W)");
                else
                    an = state.anchor;
                    obj.note("The %d RPM block makes no thrust at this speed, so a 0 N point is interpolated between it and the %d RPM block", an.RPMLo, an.RPMHi);
                    frac = (v - an.vZeroLo) / (an.vZeroHi - an.vZeroLo);
                    obj.equation("frac", "(v - v0Lo) / (v0Hi - v0Lo)", frac, "", "v", v, "v0Lo", an.vZeroLo, "v0Hi", an.vZeroHi);
                    obj.equation("RPM_0N", "RPMLo + frac * (RPMHi - RPMLo)", tab.RPM(k), "RPM", "RPMLo", an.RPMLo, "RPMHi", an.RPMHi, "frac", frac);
                    obj.equation("P_0N", "PLo + frac * (PHi - PLo)", tab.P(k), "W", "PLo", an.PZeroLo, "PHi", an.PZeroHi, "frac", frac);
                end
            end

            obj.lookup("RPM", TPer, tab.T, tab.RPM, state.RPM, "RPM", "the (T per motor, RPM) points above");
            PPer = state.PShaft / numMotors;
            obj.lookup("PShaftPerMotor", state.RPM, tab.RPM, tab.P, PPer, "W", "the (RPM, P per motor) points above");
            EMF = state.RPM / motor.kv;
            obj.equation("EMF", "RPM / kv", EMF, "V", "RPM", state.RPM, "kv", motor.kv);
            obj.equation("IMotor", "P / EMF + " + IoName, state.IMotor, "A", "P", PPer, "EMF", EMF, IoName, IoEff);
            obj.equation("VMotor", "EMF + IMotor * " + RName, state.VMotor, "V", "EMF", EMF, "IMotor", state.IMotor, RName, REff);
            obj.equation("throttle", "VMotor / VBatt * 100", state.throttle * 100, "%", "VMotor", state.VMotor, "VBatt", bcData.V);
            obj.equation("PShaft", "numMotors * P", state.PShaft, "W", "numMotors", numMotors, "P", PPer);
            obj.equation("PElecMotors", "numMotors * VMotor * IMotor", state.PElecMotors, "W", ...
                "numMotors", numMotors, "VMotor", state.VMotor, "IMotor", state.IMotor);
            obj.equation("PBattery", "PElecMotors / etaESC", state.PBattery, "W", "PElecMotors", state.PElecMotors, "etaESC", etaESC);
            obj.equation("IBattery", "PBattery / VBatt", state.IBattery, "A", "PBattery", state.PBattery, "VBatt", bcData.V);
            obj.equation("PLossMotors", "PElecMotors - PShaft", state.PLossMotors, "W", "PElecMotors", state.PElecMotors, "PShaft", state.PShaft);
            obj.equation("PLossESC", "PBattery - PElecMotors", state.PLossESC, "W", "PBattery", state.PBattery, "PElecMotors", state.PElecMotors);
        end

        function close(obj)
            if obj.fid < 0
                return;
            end
            fprintf(obj.fid, "\n%d line(s) marked CHECK\n", obj.mismatches);
            fclose(obj.fid);
            obj.fid = -1;
            fprintf("\nCalculation trace written to %s (%d line(s) marked CHECK)\n", obj.fileName, obj.mismatches);
        end
    end

    methods (Access = private)

        function check(obj, fromEquation, fromCode)
            if isnan(fromEquation) && isnan(fromCode)
                return;
            end
            if ~(abs(fromEquation - fromCode) <= 1e-6 * max(1, abs(fromCode)))
                obj.mismatches = obj.mismatches + 1;
                fprintf(obj.fid, "      CHECK: the equation above gives %s, the code used %s\n", ...
                    CalcTrace.num(fromEquation), CalcTrace.num(fromCode));
            end
        end
    end

    methods (Static, Access = private)

        function s = num(x)
            s = sprintf('%.6g', x);
        end
    end
end
