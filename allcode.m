% Folder where your .m files are
folderPath = 'C:\Users\johna\Desktop\1 span till static deflection\before 2nd bayesian trial\recent\1 span\Manipur Bridge\SOFTX-D-22-00221-main';
outputFile = 'all_code.txt';

% Get all .m files (recursive if needed)
files = dir(fullfile(folderPath, '**', '*.m'));

% Open output file
fid_out = fopen(outputFile, 'w');

for k = 1:length(files)
    filePath = fullfile(files(k).folder, files(k).name);
    fprintf(fid_out, '%% ===== File: %s =====\n\n', files(k).name);
    
    % Read file content
    fid_in = fopen(filePath, 'r');
    txt = fread(fid_in, '*char')';
    fclose(fid_in);
    
    % Write to output
    fprintf(fid_out, '%s\n\n', txt);
end

fclose(fid_out);
disp(['All code saved to ' outputFile]);
