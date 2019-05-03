# README #

A tool for set-based prediction of traffic participants. The tool is implemented in C++. The software is tested on Linux.

Requirements
============

The required dependencies for running spot are:

* gcc >= 8.0.0
* Boost >= 1.66.0
* CPython >= 3.6
* Pybind11 >= 2.2

Installation Python-Interface
=============================

This guide demonstrates how to compile spot as dynamic library in order to use functions and objects from Python3.

1. Download the branch https://gitlab.lrz.de/commonroad/root/tree/develop/.

2. Insert the spot_prediction.py file into the prediction folder of the commonroad repository:

	spot/automated-drving_python/spot_prediction.py --> root-develop/tools/commonroad_io/Python/commonroad/prediction

3. Follow the installation instructions of the commonroad repository (e.g. python3.6 setup.py install).

4. Compile the extension of spot for commonroad with python3.6 setup.py build_ext -i. The spot folder has to be on your path. Please make sure that a valid version of gcc is set as your compiler in the setup.py file (line 11):

	os.environ['CC'] = '/path/to/gcc' 

5. Run spot_test.py for testing.


Installation Spot-Standalone
============================

This guide demonstrates how to compile spot as standalone executable. For a given commonroad xml-file, SPOT calculates the occupancies of the obstacles and writes the scenario with the occupancies to a new xml-file. The resulting xml-file can be found in the folder <spot_base>/Results.

1. Open CMakeLists.txt and change the value of the 5th line to: set(PYTHON False).

2. Compile the project: python3.6 setup.py build_ext -i

3. Run spot: ./spot_exec


If you are an anaconda user and need superuser rights (sudo):

Because using sudo uses a different PATH than your user environment, you need to be sure to specify that you want to use Anaconda's python interpreter rather than the system python. You can check which one is being run with the following command sudo which python. To fix this, and point to Anaconda's python interpreter, specify the full path to the correct interpreter:

sudo /path/to/anaconda/bin/python setup.py build_ext -i

