# Readme for SPOT-C++

A tool for the set-based prediction of traffic participants. **This code is for internal use only!** (A public version with license file will be released later.)

The software is written in C++ and tested on Linux. An interface to Python 3 and ROS is supported.

References: *[M. Koschi and M. Althoff, SPOT: A tool for set-based prediction of traffic participants, in Proc. of the IEEE Intelligent Vehicles Symposium, 2017](http://mediatum.ub.tum.de/doc/1379612/918437.pdf)* and further [publications](https://www6.in.tum.de/people/markus-koschi-msc/).


# Getting Started

## Requirements

The required dependencies for running spot are:

* gcc >= 7.0.0
* Boost >= 1.66.0
* CPython >= 3.6
* Pybind11 >= 2.2


## Installation SPOT with Python-Interface (using commonroad-io)

This guide demonstrates how to compile spot as dynamic library in order to use functions and objects from Python3.

1. Download the branch `develop` of [commonroad-io](https://gitlab.lrz.de/commonroad/root/tree/develop) (will be moved to https://gitlab.lrz.de/tum-cps soon).

2. Install commonroad-io as described in [README_develop.rst](https://gitlab.lrz.de/commonroad/root/blob/develop/tools/commonroad_io/Python/README_develop.rst).

3. Replace the files in the respective folders of your commonroad-io repository by the files contained in this repository in ./commonroad-io/:
```
	./commonroad-io/spot_prediction.py --> path/to/commonroad_io/Python/commonroad/prediction
	./commonroad-io/prediction.py --> path/to/commonroad_io/Python/commonroad/prediction
	./commonroad-io/file_writer.py --> path/to/commonroad_io/Python/commonroad/common
	./commonroad-io/obstacle.py --> path/to/commonroad_io/Python/commonroad/scenario
```

4. Activate your commonroad Conda environment (`source activate commonroad-py36`) and then compile the extension of spot with `python setup.py build_ext -i`. Please make sure that a valid version of gcc is set as your compiler in the setup.py file (line 19 and 20): `os.environ['CC'] = '/path/to/gcc'` 

5. Run `spot_test.py` for testing.


## Installation SPOT-Standalone

This guide demonstrates how to compile spot as standalone executable. For a given commonroad xml-file, spot calculates the occupancies of the obstacles and writes the scenario with the occupancies to a new xml-file. The resulting xml-file can be found in the folder ./Results.

1. Open CMakeLists.txt and change the value of the 5th line to: `set(PYTHON False)`.

2. Compile the project: `python3.6 setup.py build_ext -i`.

3. Run spot: `./spot_exec`.


If you need superuser rights (sudo):

Because using sudo uses a different PATH than your user environment, you need to be sure to specify that you want to use Anaconda's python interpreter rather than the system python. You can check which one is being run with the following command sudo which python. To fix this, and point to Anaconda's python interpreter, specify the full path to the correct interpreter: `sudo /path/to/anaconda/bin/python setup.py build_ext -i`.


# Development

## Running the tests

To run the spot unit-tests, change ```set(PYTHON True)``` to ```set(PYTHON False)``` in the *CMakeLists.txt* and use the *spot_test* build target to build and run the tests using 
```bash
cmake --build . --target spot_test && ./spot_test
```

## Generate test coverage report

Analogue to running the tests, make sure ```set(PYTHON True)``` is changed to ```set(PYTHON False)``` in *CMakeLists.txt*. 

*gcovr* needs to be installed on your machine. If it is installed, running `gcovr --version` should output the *gcovr* version. To install *gcovr*, run
```bash
sudo apt-get install gcovr
```

Generate the coverage report with
```bash
cmake --build . --target spot_coverage
```
Having run this successfully, you can view your coverage report by opening the *index.html* that should be located within the newly created *spot_coverage* folder.

## Running the Python interface tests

The Python interface tests are designed to verify that the interface does not make any errors during copying and casting Python input over the PyBind interface. To run these, we recommend you have the *nosetest* Python module installed. To install the module, run

```bash
pip install nose
```

With nose installed, you can execute 
```bash
nosetests python_interface_test.py
```
to run the interface tests.

## Generate automatic documentation from source code (with doxygen)
1. Open terminal in sub-directory "doc"
2. Cmd ```doxygen doxyfile.in ```
3. Output is located in same directory in folder "html": Open "index.html"

Important keywords for changes in the doxyfile: INPUT, RECURSIVE, EXCLUDE


## Branching Model

The branch `master` is always deployable. New features or fixes are developed in separate branches (e.g. `feature_ROS`) and eventually merged to `master` via pull request.

We do not use [GitLab flow](https://gitlab.lrz.de/help/workflow/gitlab_flow.md) but the more simple [GitHub flow](https://guides.github.com/introduction/flow/index.html).

## Coding Standards

We want to improve the quality of this code by consistently using a good style, namely the [LLVM Coding Standards](https://llvm.org/docs/CodingStandards.html).