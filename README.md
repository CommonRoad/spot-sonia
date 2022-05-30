# Readme for SPOT-C++

A tool for the set-based prediction of traffic participants. **This code is only for internal use in the Professorship Cyber-Physical Systems at the Technical University of Munich!** (A public version with license file will be released later.)

This readme provides information on [how to get started](#1-geting-started) and for [development](#2-development). For further information, see the [Wiki](https://gitlab.lrz.de/cps/spot-cpp/wikis/home) (and especially the [FAQ](https://gitlab.lrz.de/cps/spot-cpp/wikis/FAQ)).
You can build the doxygen documentation as described below.

The tool SPOT is introduced in the paper *[M. Koschi and M. Althoff, SPOT: A tool for set-based prediction of traffic participants, in Proc. of the IEEE Intelligent Vehicles Symposium, 2017](http://mediatum.ub.tum.de/doc/1379612/918437.pdf)*. Further relevant publications can be accessed [here](https://www6.in.tum.de/people/markus-koschi-msc/).

Note that this code has been mainly written by students. We are in the progress of improving its quality and updating it to modern C++.
The MATLAB development of SPOT has been deprecated ([here is the archived repository](https://gitlab.lrz.de/cps/spot-matlab-bitbucket-archive)). The first C++ implementation based on the MATLAB version is [archived here](https://gitlab.lrz.de/cps/spot-cpp-bitbucket-archive).

# 1. Getting Started

The software is written in C++ and tested on Linux. An interface to Python 3 (via commonroad-io) and ROS is supported, where the latter also facilitates a visualization by RVIZ.
The usage of [CLion](https://www.jetbrains.com/clion/) as IDE is strongly recommended. Project settings for CLion are included in this repository.

## Requirements

The required dependencies for running spot are:

* gcc >= 7.0.0
* Boost >= 1.66.0
* Cmake >= 3.16
* CPython >= 3.6
* Pybind11 >= 2.2

For running spot in ROS, you will additionally need:
* ROS Kinetic or ROS Melodic

## Generate doxygen documentation
1. Open a terminal, create a build folder, and navigate there:

        $ mkdir build && cd "$_"
   
2. Configure with CMake:

        $ cmake -DDOXYGEN=ON ..
   
3. Build the documentation:
   
        $ make doc_doxygen
   
3. View the documentation (e.g. in a browser) by opening `./doxygen/html/index.html`.

## Installation SPOT with Python-Interface (using commonroad-io)

This guide demonstrates how to compile spot as dynamic library in order to use its prediction from commonroad-io in Python3.

It is assumed that you have installed [Anaconda](http://www.anaconda.com/download/#download) as Python distribution. (If you already have installed commonroad-io in an environment called `commonroad-py37` and this env is activated, start with step 4.)

1. Open a terminal in the directory of your local spot-cpp repository.

2. Create a Conda environment with Python3.7 and pip:

        $ conda create -n commonroad-py37 python=3.7 pip

3. Activate your Conda environment:

        $ source activate commonroad-py37

4. Install [commonroad-io](https://pypi.org/project/commonroad-io/) with pip:

        $ pip install 'commonroad-io'

5. Compile the extension of spot:
   
   - Release configuration:
    
            $ python setup.py build_ext -i
     
   - Debug configuration:
    
            $ python setup.py build_ext -i --debug 
   
6. Alternatively Compile and Install:
    
   - Installation:
        
            $ python setup.py install

   - Test in python console:

            >>> import spot

If Python complains that it cannot find OpenMP, you might have to export the path to your clang installation. 
   - Find the respective paths:
            $ where clang
            $ where clang++
   - Export:
            $ export CC=path/to/clang
            $ export CXX=path/to/clang++
 
7. In CLion, open `./interface/python/Call_SpotInterface.py`. You can run this file for testing. It also shows you how to work with the interface. Note that you probably have to set the Python Interpreter in CLion to your Conda environment.

Optionally, if you require the handling of uncertain initial states, copy the files in `./interface/python/commonroad-io_additional_files/` to `your_path_to_anaconda3/envs/commonroad-py37/lib/python3.6/site-packages/commonroad/` (by replacing existing files with the same name).


## Installation SPOT-Standalone

This guide demonstrates how to compile spot as standalone executable. For a given CommonRoad xml-file, SPOT calculates the occupancies of the obstacles and writes the scenario with the occupancies to a new xml-file. The resulting xml-file can be found in the folder ./results.

1. Open a terminal, create a build folder, and navigate there:

        $ mkdir build && cd "$_"
   
2. Configure with CMake:

    - Release configuration (default):

            $ cmake -DCMAKE_BUILD_TYPE=Release ..

    - Debug configuration:

            $ cmake -DCMAKE_BUILD_TYPE=Debug ..
    
2. Build the executable 
   
        $ make spot_exec

3. Run spot with a specific CommonRoad xml-file (where filename includes the relative path to the file):

        $ ./spot_exec filename.xml

## Installation for ROS

#### Setting up ROS

Before being able to configure the spot package for ROS, you will need to have ROS installed and set up a catkin workspace. If you know how that is done, you can skip to **Configuring the ROS package**. We offer a quick description on the ROS setup (for Ubuntu) here, it is explained in more detail in the official ROS guides: [http://wiki.ros.org/melodic/Installation/Ubuntu](http://wiki.ros.org/melodic/Installation/Ubuntu) and [http://wiki.ros.org/catkin/Tutorials/create_a_workspace](
http://wiki.ros.org/catkin/Tutorials/create_a_workspace).

1. Install ROS

        $ sudo apt update
        $ sudo apt install ros-melodic-desktop-full
        $ sudo apt-get install python-rospkg

2. Setup your environment

        $ echo "source /opt/ros/melodic/setup.bash" >> ~/.bashrc
        $ source ~/.bashrc

3. Create a Catkin workspace

        $ mkdir -p catkin_ws/src && cd catkin_ws
        $ catkin_make


#### Configuring the ROS package

1. Configure a ROS environment.

2. Install JSK Rviz plugins:

        $ sudo apt-get install ros-melodic-jsk-rviz-plugins
   
   or

        $ sudo apt-get install ros-kinetic-jsk-rviz-plugins

3. Place this framework in the source folder of your ROS environment.

4. Open *<ROS-Env>/src/spot-cpp/interface/ros/ros.h* and set the define-values as follows:

    - `define ROS 1`
    - `define BMW 0`

5. (not always necessary) Set your C++ compiler: `export CXX=/path/to/compiler`

6. Build spot:

    - Release configuration:
    
            $ catkin_make -DVARIANT=ROS -DCMAKE_BUILD_TYPE=Release

    - Debug configuration:

            $ catkin_make -DVARIANT=ROS -DCMAKE_BUILD_TYPE=Debug

7. Source your ROS environment in every terminal: `source <ROS-Env>/devel/setup.bash`. Or add it in .bashrc.  
   If an error occurs that says setup.sh cannot be found, try to source setup.sh instead of setup.bash.

8. Start ROS:

        $ roscore

9. Go to *<ROS-Env>/src/spot-cpp* and start spot:

        $ rosrun spot spot

10. Start a talker node:

        $ rosrun spot talker.py

11. Start RVIZ and change the fixed_frame to my_frame. We need to configure rviz and can do this using the configuration file *interface/ros/rviz_config* by starting rviz with

        $ rviz -d interface/ros/rviz_config.rviz

    Alternatively, you can add the following markers manually:

    - jsk_recognition_msgs/BoundingBoxArray with topic /initial_array
    - MarkerArray with topic /occupancy_array
    - MarkerArray with topic /marker_viz
    - MarkerArray with topic /lanelet_viz

    If RVIZ gives the the error 'No tf data. Actual error: Fixed Frame [world] does not exist', start a new terminal and execute:

        $ rosrun tf static_transform_publisher 0 0 0 0 0 0 1 map my_frame 10


**Optional:** Start dynamic reconfigure to modify values of the obstacles, the calculations, and the visualization. Note, not every feature given in the dynamic_reocnfigure window is implemented for this framework yet.

# 2. Development

## Branching Model

The branch `master` is always deployable. New features or fixes are developed in separate branches (e.g. `feature_ROS`) and eventually merged to `master` via pull request.
(Thus, we do not use the [GitLab flow](https://gitlab.lrz.de/help/workflow/gitlab_flow.md) but the more simple [GitHub flow](https://guides.github.com/introduction/flow/index.html).)

## Coding Standards

We want to improve the quality of this code by consistently using a good style, namely the [LLVM Coding Standards](https://llvm.org/docs/CodingStandards.html).
Clang-format is defined accordingly for this project and included in the repository.
We also want to adhere to the [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines).

### Using Assertions

Assertions should be used extensively to verify nontrivial properties that could be wrong if we made an error in our logic/implementation.

Use exceptions to handle invalid user input.

## Running the tests

To run the spot unit-tests, use the *spot_test* build target to build the tests using:
    
    $ mkdir build && cd "$_"
    $ cmake -DBUILD_TESTS=ON ..
    $ make spot_test

Finally, run the tests with:

    $ cd unitTests && ./spot_test

Or simply use ctest:

    $ cd unitTests && ctest

## Generate report of the test coverage

1. *gcovr* needs to be installed on your machine. If it is installed, running `gcovr --version` should output the *gcovr* version. To install *gcovr*, run:

    $ sudo apt-get install gcovr

2. Create a build folder, and navigate there:

    $ mkdir build && cd "$_"
   
3. Configure (the coverage report has to be created in Debug mode with testing enabled):

    $ cmake -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTS=ON -DSPOT_CODE_COVERAGE=ON ..
    $ make spot_coverage
   
Having run this successfully, you can view your coverage report by opening the *index.html* that should be located within the newly created *spot_coverage* folder.

## Running the Python interface tests

The Python interface tests are designed to verify that the interface does not make any errors during copying and casting Python input over the PyBind interface. To run these, we recommend you have the *pytest* Python module installed. To install the module, run

    $ pip install pytest

With pytest installed, your Conda environment activated, and the Python extension for SPOT compiled, you can run the interface tests:

    $ pytest unitTests/python_interface_test.py


## Changing the doxygen documentation (automatic documentation from source code)
The doxygen documentation is configured by `cmake/modules/Doxygen.cmake`.
A list of CMake variables including their functions can be found  here:
https://cmake.org/cmake/help/latest/module/FindDoxygen.html

## Contributors (in alphabetical order by last name)
*  Batuhan Canlıtürk
*  Sebastian Kaster
*  Markus Koschi
*  Benjamin Orthen
*  Florian Schmucker
*  Lukas Streit
