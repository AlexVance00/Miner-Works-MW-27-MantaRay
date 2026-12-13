% Calculation trace: the payload drop mission of one aero model. For each
% mode, the fraction flown with the payload, then its duration and energy
% from the payload and no-payload cases
% -------------------------------------------------------------------------
% Dependencies
%   1) CalcTrace.m, through the tracer object made in traceInputs.m
%   2) The variables of simulateConfiguration.m. This is a script, not a
%       function, so it runs in that function's workspace and sees them
% -------------------------------------------------------------------------
% Assumptions
%   1) Only run from simulateConfiguration.m with flagCalcTrace on
% -------------------------------------------------------------------------
% Comments
%   1) Run once per aero model, where section 7 builds the drop case
%   2) Variables made here start with tr_ so they don't overwrite the
%       sizing script's own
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

tracer.section("PAYLOAD DROP: " + dropCase.name);
tracer.known("tPayloadDrop", tPayloadDrop, "s", "simSettings.m, from the start of takeoff");
for tr_k = 1:numModes
    tracer.sub(modesP.name(tr_k));
    tr_dP = modesP.duration(tr_k);
    tr_dN = modesN.duration(tr_k);
    if fDrop(tr_k) == 1
        tracer.note("Ends at %s s, before the drop: flown with the payload", sprintf("%.6g", tModeStart(tr_k) + tr_dP));
        tracer.equation("E", "PPayload * t / 3600", EDrop(tr_k), "Wh", "PPayload", modesP.PAvg(tr_k), "t", tr_dP);
    elseif fDrop(tr_k) == 0
        tracer.note("After the drop: flown without the payload");
        tracer.equation("E", "PNoPayload * t / 3600", EDrop(tr_k), "Wh", "PNoPayload", modesN.PAvg(tr_k), "t", tr_dN);
    else
        tracer.equation("f", "(tDrop - tStart) / tPayload", fDrop(tr_k), "", "tDrop", tPayloadDrop, "tStart", tModeStart(tr_k), "tPayload", tr_dP);
        tracer.equation("t", "f * tPayload + (1 - f) * tNoPayload", durDrop(tr_k), "s", "f", fDrop(tr_k), "tPayload", tr_dP, "tNoPayload", tr_dN);
        tracer.equation("E", "(f * tPayload * PPayload + (1 - f) * tNoPayload * PNoPayload) / 3600", EDrop(tr_k), "Wh", ...
            "f", fDrop(tr_k), "tPayload", tr_dP, "PPayload", modesP.PAvg(tr_k), "tNoPayload", tr_dN, "PNoPayload", modesN.PAvg(tr_k));
    end
end
