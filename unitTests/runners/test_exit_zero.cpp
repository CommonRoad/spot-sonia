////===-- unitTests/runners/test_exit_zero.cpp - test_exit_zero implementation -------*- C++ -*-===//
/////
///// \file
///// This file contains the implementation of the test runner with zero exit code
///// which is required for evaluating gcovr code coverage (will only work if
///// tests return 0)
/////
////===----------------------------------------------------------------------===//
//
//#define CATCH_CONFIG_RUNNER
//#include <catch2/catch.hpp>
//int main(int argc, char *argv[]) {
//    Catch::Session().run(argc, argv);
//    return 0;
//}