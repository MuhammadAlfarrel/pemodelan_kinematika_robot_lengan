# CMake generated Testfile for 
# Source directory: /home/alfarrel/tugas_akhir/magang/src/manipulator_kinematics
# Build directory: /home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(test_chain_kinematics "/usr/bin/python3" "-u" "/opt/ros/humble/share/ament_cmake_test/cmake/run_test.py" "/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics/test_results/manipulator_kinematics/test_chain_kinematics.gtest.xml" "--package-name" "manipulator_kinematics" "--output-file" "/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics/ament_cmake_gtest/test_chain_kinematics.txt" "--command" "/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics/test_chain_kinematics" "--gtest_output=xml:/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics/test_results/manipulator_kinematics/test_chain_kinematics.gtest.xml")
set_tests_properties(test_chain_kinematics PROPERTIES  LABELS "gtest" REQUIRED_FILES "/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics/test_chain_kinematics" TIMEOUT "60" WORKING_DIRECTORY "/home/alfarrel/tugas_akhir/magang/build/manipulator_kinematics" _BACKTRACE_TRIPLES "/opt/ros/humble/share/ament_cmake_test/cmake/ament_add_test.cmake;125;add_test;/opt/ros/humble/share/ament_cmake_gtest/cmake/ament_add_gtest_test.cmake;86;ament_add_test;/opt/ros/humble/share/ament_cmake_gtest/cmake/ament_add_gtest.cmake;93;ament_add_gtest_test;/home/alfarrel/tugas_akhir/magang/src/manipulator_kinematics/CMakeLists.txt;46;ament_add_gtest;/home/alfarrel/tugas_akhir/magang/src/manipulator_kinematics/CMakeLists.txt;0;")
subdirs("gtest")
