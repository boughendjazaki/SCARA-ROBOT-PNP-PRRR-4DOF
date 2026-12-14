%RUN_ALL_TESTS  Runs every available test and prints a summary.
%   Add one line per new test as it gets implemented (tests 3, 4, 5 come later).
clear; clc;
params('sim');
fprintf('\n--- Test 1: kinematics ---\n');
ok1 = test_kinematics();
fprintf('\n--- Test 2: trajectory generator ---\n');
ok2 = test_trajectory();

fprintf('\n=== SUMMARY ===\n');
names = {'FAIL', 'PASS'};
fprintf('Test 1 kinematics : %s\n', names{ok1 + 1});
fprintf('Test 2 trajectory : %s\n', names{ok2 + 1});
assert(ok1 && ok2, 'At least one test failed.');
