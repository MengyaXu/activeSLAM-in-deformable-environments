classdef triangulation
  % Minimal stand-in for MATLAB's triangulation class (not available in Octave),
  % covering what point2trimesh.m uses without point insertion:
  % ConnectivityList, Points, vertexAttachments and faceNormal.
  properties
    ConnectivityList
    Points
  end
  methods
    function obj = triangulation(faces, vertices)
      obj.ConnectivityList = faces;
      obj.Points = vertices;
    end
    function c = vertexAttachments(obj, vi)
      if nargin < 2
        vi = (1:size(obj.Points, 1))';
      end
      c = cell(numel(vi), 1);
      for k = 1:numel(vi)
        c{k} = find(any(obj.ConnectivityList == vi(k), 2))';
      end
    end
    function n = faceNormal(obj)
      f = obj.ConnectivityList;
      p = obj.Points;
      n = cross(p(f(:, 2), :) - p(f(:, 1), :), p(f(:, 3), :) - p(f(:, 1), :), 2);
      n = bsxfun(@rdivide, n, sqrt(sum(n .^ 2, 2)));
    end
  end
end
