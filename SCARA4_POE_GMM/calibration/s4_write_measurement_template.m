function s4_write_measurement_template(csvFile)
%S4_WRITE_MEASUREMENT_TEMPLATE  Empty CSV with the column layout for real data.
fid = fopen(csvFile, 'w');
fprintf(fid, 'q1_deg,z_mm,q2_deg,q3_deg,P1x,P1y,P1z,P2x,P2y,P2z,P3x,P3y,P3z,Ptx,Pty,Ptz\n');
fclose(fid);
fprintf('Template written: %s (positions in mm, base frame)\n', csvFile);
end
