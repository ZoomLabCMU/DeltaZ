% Octave test of the MATLAB GUI kinematics in GUI/ (deltaIK, delta_calcForward,
% forwardKinTest). Writes CSV: x,y,z,t1,t2,t3,inws,fk_ok,fx,fy,fz
% Usage: octave --no-gui -q kinematics_octave.m <GUI dir> <out csv>
args = argv();
addpath(args{1});
fid = fopen(args{2}, 'w');
fprintf(fid, 'x,y,z,t1,t2,t3,inws,fk_ok,fx,fy,fz\n');
for z = -75:5:-35
  for x = -35:5:35
    for y = -35:5:35
      r = sqrt(x*x + y*y);
      if r > 35
        continue;
      end
      [t1, t2, t3] = deltaIK(x, y, z);
      inws = forwardKinTest(t1, t2, t3, 30, -75, -35);
      fk_ok = 0; fx = NaN; fy = NaN; fz = NaN;
      try
        pos = delta_calcForward(t1, t2, t3);
        if numel(pos) == 3
          fk_ok = 1; fx = pos(1); fy = pos(2); fz = pos(3);
        end
      catch
        fk_ok = 0;
      end
      fprintf(fid, '%d,%d,%d,%.6f,%.6f,%.6f,%d,%d,%.6f,%.6f,%.6f\n', ...
              x, y, z, t1, t2, t3, inws, fk_ok, fx, fy, fz);
    end
  end
end
fclose(fid);
printf('octave: wrote %s\n', args{2});
