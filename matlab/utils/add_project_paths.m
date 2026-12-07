function add_project_paths(projectRoot)
%ADD_PROJECT_PATHS Add all MATLAB source folders for this project.

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
end

addpath(genpath(fullfile(projectRoot, 'matlab')));
end

