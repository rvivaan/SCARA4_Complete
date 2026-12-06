function [fill, adc_code, mux_ch, taps_wet] = fill_sensor_fcn(V_vial, vial_idx, state, P)
%FILL_SENSOR_FCN  Resistive level-probe array -> ADG706 mux -> AD8606 -> 12-bit ADC -> debounce.
%   Per vial: V_exc -- R_pu --(node)-- 4-tap resistor ladder; liquid shorts the
%   wetted taps to the ground electrode through R_liq. The mux is locked to the
%   active vial while dispensing, otherwise it scans all 9. FULL is latched after
%   P.n_confirm consecutive readings <= P.code_th.
%#codegen
persistent ch dwell deb fl
if isempty(ch)
    ch = 1; dwell = 0; deb = zeros(9,1); fl = zeros(9,1);
end
if state == 3
    ch = min(9, max(1, round(vial_idx)));  dwell = 0;
else
    dwell = dwell + 1;
    if dwell >= P.mux_dwell
        dwell = 0;  ch = ch + 1;
        if ch > 9, ch = 1; end
    end
end
taps_wet = zeros(9,1);
for i = 1:9
    taps_wet(i) = sum(V_vial(i)*1e-9/P.A_vial >= P.h_tap);
end
nw = taps_wet(ch);
if nw < 0.5, R = P.R_open; else, R = P.R_seg*(P.n_tap - nw) + P.R_liq; end
v_node = P.V_exc*R/(R + P.R_pu);
fsc = 2^P.ADC_bits - 1;
adc_code = min(max(floor(v_node*P.k_att/P.ADC_FS*fsc + P.noise_lsb*randn), 0), fsc);
if adc_code <= P.code_th, deb(ch) = deb(ch) + 1; else, deb(ch) = 0; end
if deb(ch) >= P.n_confirm, fl(ch) = 1; end
fill = fl;  mux_ch = ch;
end
