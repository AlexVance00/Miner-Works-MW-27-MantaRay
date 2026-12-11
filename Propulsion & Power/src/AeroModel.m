% Aerodynamic model of the whole aircraft. For a lift coefficient CL it
% gives the angle of attack (alphaOfCL) and drag coefficient (CDofCL), and
% it knows CLmax and the best L/D point (bestLD). Lift and drag each come
% from a source chosen when the object is made:
%   liftSource
%     'airfoil'      finite-wing lift curve from the airfoil's 2D slope,
%                    alpha = CL / a + alpha_L0. CLmax = CLmaxKnockdown *
%                    the airfoil's highest 2D c_l
%     'wingBody'     the wing-body sim table, pre-stall branch only (up to
%                    the point of max CL). CLmax = max CL in the table
%   dragSource
%     'estimate'     CD = CD0 + CL^2 / (pi e AR), CD0 and e from geom
%     'wingBodyCD0'  CD = sim CD0(CL) + CL^2 / (pi e AR), e from geom
%     'wingBody'     CD = sim total CD(CL) (CD0 + CDiSurface)
% -------------------------------------------------------------------------
% Dependencies
%   1) Airfoil.m (only when liftSource is 'airfoil')
%   2) WingBody.m (only when either source uses the wing-body sim)
% -------------------------------------------------------------------------
% Assumptions
%   1) The sim table is sorted by ascending alpha, and CL rises
%       monotonically from the first row up to its max (pre-stall branch)
%   2) Angles are in rad at this class's interface, even though the
%       Airfoil and WingBody objects store degrees
%   3) CLmaxKnockdown only applies to the airfoil's CLmax
% -------------------------------------------------------------------------
% Comments
%   1) Value class. withControlSurface() returns a modified copy
%   2) CL above CLmax returns NaN from alphaOfCL() and CDofCL(), with a
%       small relative tolerance so a CL computed at exactly stall speed
%       isn't rejected by rounding
%   3) If a sim drag source is used, the sim table has no drag above its
%       max CL, so CLmax is limited to the table max (with a warning if
%       that lowers the lift source's CLmax)
%   4) Control surface effects are a placeholder. All coefficients default
%       to 0, so they currently have no effect
% -------------------------------------------------------------------------
% Sources
%   None listed yet
% -------------------------------------------------------------------------
% Document Version 1.0
% -------------------------------------------------------------------------
% MATLAB Version R2025a, also compatible with:
%   - R2024b
% -------------------------------------------------------------------------
% Developed by Alex Vance (AlexVance00 on Github), partially with Claude
% Opus 5.5 (Medium)
% -------------------------------------------------------------------------
classdef AeroModel

    properties (Constant)
        CLTolerance = 1e-9; % relative tolerance when comparing CL to CLmax
        bestLDGridCount = 4001; % number of CL points searched by bestLD()
        bestLDCLMin = 0.05; % lowest CL searched by bestLD()
    end

    properties (SetAccess = private)
        liftSource (1,1) string
        dragSource (1,1) string
        e % Oswald efficiency factor
        AR % aspect ratio
        CD0 % parasite drag coefficient for the "estimate" drag source
        CLmaxKnockdown % factor applied to the airfoil CLmax
        airfoil % Airfoil object, [] if not used
        wingBody % WingBody object, [] if not used
        controlSurface struct % placeholder, see defaultControlSurface()
        a % finite-wing lift curve slope, 1/rad (airfoil lift only)
        alphaL0 % zero-lift angle of attack, rad (airfoil lift only)
        CLmaxAirfoil % knockdown * max 2D cl (airfoil lift only)
        simCL % sim CL, pre-stall branch
        simAlpha % sim alpha, rad, pre-stall branch
        simCD0 % sim CD0, pre-stall branch
        simCD % sim total CD, pre-stall branch
        simCDLow % parabola coefficients for CD below the lowest table CL
        simCD0Low % parabola coefficients for CD0 below the lowest table CL
    end

    properties (Dependent)
        CLmax % maximum usable CL for this model, includes control surface effect
        label % short description of the sources, for printouts
    end

    methods

        function CLmax = get.CLmax(obj)
            if obj.liftSource == "airfoil"
                CLmax = obj.CLmaxAirfoil;
            else
                CLmax = obj.simCL(end);
            end
            if startsWith(obj.dragSource, "wingBody")
                CLmax = min(CLmax, obj.simCL(end));
            end
            CLmax = CLmax + obj.controlSurface.dCLmaxPerDeg * obj.controlSurface.deflection;
        end

        function label = get.label(obj)
            label = obj.liftSource + " lift, " + obj.dragSource + " drag";
        end
    end

    methods (Access = public)

        % Constructor
        function obj = AeroModel(geom, args)
            arguments
                geom (1,1) struct
                args.liftSource (1,1) string {mustBeMember(args.liftSource, ["airfoil", "wingBody"])} = "airfoil"
                args.dragSource (1,1) string {mustBeMember(args.dragSource, ["estimate", "wingBodyCD0", "wingBody"])} = "estimate"
                args.airfoil = []
                args.wingBody = []
                args.CLmaxKnockdown (1,1) double {mustBePositive} = 1
                args.controlSurface (1,1) struct = struct()
            end

            for field = ["e", "AR", "CD0"]
                if ~isfield(geom, field)
                    error("AeroModel:missingGeomField", "geom is missing required field ""%s""", field);
                end
            end
            obj.e = geom.e;
            obj.AR = geom.AR;
            obj.CD0 = geom.CD0;
            obj.liftSource = args.liftSource;
            obj.dragSource = args.dragSource;
            obj.CLmaxKnockdown = args.CLmaxKnockdown;

            % Control surface placeholder, fill in defaults then overwrite
            % with whatever fields were passed
            cs = AeroModel.defaultControlSurface();
            passedFields = string(fieldnames(args.controlSurface));
            for k = 1:numel(passedFields)
                if ~isfield(cs, passedFields(k))
                    error("AeroModel:badControlSurfaceField", "Unknown controlSurface field ""%s"", valid fields are: %s", passedFields(k), strjoin(string(fieldnames(cs)), ", "));
                end
                cs.(passedFields(k)) = args.controlSurface.(passedFields(k));
            end
            obj.controlSurface = cs;

            usesSim = obj.liftSource == "wingBody" || startsWith(obj.dragSource, "wingBody");

            % Lift source: airfoil, finite-wing correction of the 2D slope
            if obj.liftSource == "airfoil"
                if ~(isa(args.airfoil, "Airfoil") && isscalar(args.airfoil))
                    error("AeroModel:missingAirfoil", "liftSource ""airfoil"" requires a scalar Airfoil object passed as airfoil");
                end
                obj.airfoil = args.airfoil;
                a0 = args.airfoil.a0 .* 180 ./ pi; % 1/deg to 1/rad
                obj.a = a0 / (1 + a0 / (pi * obj.e * obj.AR));
                obj.alphaL0 = args.airfoil.alpha_L0 ./ 180 .* pi; % deg to rad
                obj.CLmaxAirfoil = obj.CLmaxKnockdown * max(args.airfoil.c_l.c_l);
            end

            % Sim table, keep only the pre-stall branch (up to max CL)
            if usesSim
                if ~(isa(args.wingBody, "WingBody") && isscalar(args.wingBody))
                    error("AeroModel:missingWingBody", "A source using the sim requires a scalar WingBody object passed as wingBody");
                end
                obj.wingBody = args.wingBody;
                if ~strcmpi(obj.wingBody.elevonState, "trimmed")
                    warning("AeroModel:simNotTrimmed", "Sim ""%s"" elevon state is ""%s"", not ""trimmed"". Sim coefficients may not represent a trimmed aircraft", obj.wingBody.name, obj.wingBody.elevonState);
                end
                c = obj.wingBody.coeffs;
                CLAll = c.CL(:);
                alphaAll = c.alpha(:);
                CD0All = c.CD0(:);
                CDAll = c.CD(:);
                [~, iTop] = max(CLAll);
                if iTop < 3
                    error("AeroModel:shortSimTable", "Sim table needs at least 3 rows up to its max CL, has %d", iTop);
                end
                keep = 1:iTop;
                obj.simCL = CLAll(keep);
                obj.simAlpha = alphaAll(keep) .* pi ./ 180;
                obj.simCD0 = CD0All(keep);
                obj.simCD = CDAll(keep);
                if any(diff(obj.simCL) <= 0)
                    error("AeroModel:nonMonotonicSim", "Sim CL must rise strictly with alpha up to its max CL for ""%s""", obj.wingBody.name);
                end
                % Parabolas through the 3 lowest table points, for CL below the table
                obj.simCDLow = polyfit(obj.simCL(1:3), obj.simCD(1:3), 2);
                obj.simCD0Low = polyfit(obj.simCL(1:3), obj.simCD0(1:3), 2);

                % Drag from the table doesn't exist above its max CL
                if startsWith(obj.dragSource, "wingBody") && obj.liftSource == "airfoil" && obj.CLmaxAirfoil > obj.simCL(end)
                    warning("AeroModel:CLmaxLimitedBySim", "Airfoil CLmax %.4f is above the sim table's max CL %.4f, so CLmax is limited to the table's", obj.CLmaxAirfoil, obj.simCL(end));
                end
            end
        end

        function alpha = alphaOfCL(obj, CL)
        % Angle of attack for each CL, rad. Same shape as CL. NaN above CLmax
        % (and for NaN CL). Below the lowest sim CL, alpha is extrapolated
        % linearly
        % -----------------------------------------------------------------
            CLEff = CL - obj.controlSurface.dCLPerDeg * obj.controlSurface.deflection;
            if obj.liftSource == "airfoil"
                alpha = CLEff ./ obj.a + obj.alphaL0;
            else
                alpha = interp1(obj.simCL, obj.simAlpha, min(CLEff, obj.simCL(end)), "linear", "extrap");
            end
            alpha(obj.invalidCL(CL)) = NaN;
        end

        function CD = CDofCL(obj, CL)
        % Drag coefficient for each CL. Same shape as CL. NaN above CLmax
        % (and for NaN CL)
        % -----------------------------------------------------------------
            CDInduced = CL .^ 2 ./ (pi * obj.e * obj.AR);
            switch obj.dragSource
                case "estimate"
                    CD = obj.CD0 + CDInduced;
                case "wingBodyCD0"
                    CD = obj.simLookup(CL, obj.simCD0, obj.simCD0Low) + CDInduced;
                case "wingBody"
                    CD = obj.simLookup(CL, obj.simCD, obj.simCDLow);
            end
            CD = CD + obj.controlSurface.dCD0PerDeg * obj.controlSurface.deflection;
            CD(obj.invalidCL(CL)) = NaN;
        end

        function best = bestLD(obj)
        % Max L/D, found by searching a CL grid from bestLDCLMin to CLmax.
        % Returns struct with fields CL, CD, LD, alpha (rad), and
        % atStallLimit, true when the best L/D is at CLmax (the real optimum
        % would be above what the wing can fly at)
        % -----------------------------------------------------------------
            CL = linspace(AeroModel.bestLDCLMin, obj.CLmax, AeroModel.bestLDGridCount)';
            CD = obj.CDofCL(CL);
            [LD, i] = max(CL ./ CD);
            best = struct("CL", CL(i), "CD", CD(i), "LD", LD, ...
                "alpha", obj.alphaOfCL(CL(i)), "atStallLimit", i == numel(CL));
        end

        function newObj = withControlSurface(obj, deflection)
        % Copy of this model with the control surface deflected, deg
        % -----------------------------------------------------------------
            arguments
                obj (1,1) AeroModel
                deflection (1,1) double
            end
            newObj = obj;
            newObj.controlSurface.deflection = deflection;
        end

        function disp(obj)
            fprintf("Aero model (%s)\n" + ...
                    "\tliftSource = %s\n" + ...
                    "\tdragSource = %s\n" + ...
                    "\tCLmax = %.4f\n" + ...
                    "\tCD0 (estimate) = %.4f\n" + ...
                    "\te = %.3f\n" + ...
                    "\tAR = %.3f\n", ...
                    obj.label, obj.liftSource, obj.dragSource, obj.CLmax, obj.CD0, obj.e, obj.AR);
            if obj.liftSource == "airfoil"
                fprintf("\tCLmaxKnockdown = %.3f\n\tfinite-wing lift curve slope a = %.4f 1/rad\n", obj.CLmaxKnockdown, obj.a);
            end
            if ~isempty(obj.wingBody)
                fprintf("\tsim = %s (elevonState %s)\n", obj.wingBody.name, obj.wingBody.elevonState);
            end
        end
    end

    methods (Access = private)

        function mask = invalidCL(obj, CL)
        % True where CL is NaN or above CLmax (relative tolerance)
            mask = isnan(CL) | CL > obj.CLmax .* (1 + AeroModel.CLTolerance);
        end

        function y = simLookup(obj, CL, tableY, lowPoly)
        % Sim table value at CL. Clamped to the table's top, parabola below
        % its bottom. NaN CL gives NaN
            CLClamped = min(CL, obj.simCL(end));
            y = interp1(obj.simCL, tableY, max(CLClamped, obj.simCL(1)));
            below = CLClamped < obj.simCL(1);
            y(below) = polyval(lowPoly, CLClamped(below));
            y(isnan(CL)) = NaN;
        end
    end

    methods (Static, Access = private)

        function cs = defaultControlSurface()
        % Placeholder control surface, all coefficients 0 so it does nothing
        %   deflection   = deflection, deg
        %   dCLPerDeg    = change in CL at a given alpha per deg
        %   dCLmaxPerDeg = change in CLmax per deg
        %   dCD0PerDeg   = change in drag coefficient per deg
            cs = struct("deflection", 0, "dCLPerDeg", 0, "dCLmaxPerDeg", 0, "dCD0PerDeg", 0);
        end
    end
end