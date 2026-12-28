# CMake generated Testfile for 
# Source directory: /workspace
# Build directory: /workspace/build
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(selftest "/workspace/build/drone_decoder" "--selftest")
set_tests_properties(selftest PROPERTIES  _BACKTRACE_TRIPLES "/workspace/CMakeLists.txt;65;add_test;/workspace/CMakeLists.txt;0;")
