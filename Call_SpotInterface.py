#Commonroad stuff (To be checked, what is needed when)
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, Obstacle
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import Union, List, Set, Dict, Tuple
from collections import defaultdict

from commonroad.planning.planning_problem import PlanningProblem


#Custom interface
#from spot import updateScenario
from spot import removeScenario
from spot import doOccupancyPrediction
from spot import registerScenario


# ------------------------------- open scenario----- ---------------------------#
scenario_name = 'DEU_Muc-3_1_T-1'
scenario_path = 'unittest_data/'  # or use path/to/commonroad_scenarios

scenario, planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
lanelets = scenario.lanelet_network.lanelets
dynamicObstacles = scenario.dynamic_obstacles
#Add here (py::list py_obstacles, py::object py_myCar, py::object py_roadNetwork, py::list py_timeInterval, int num_threads);


# --------------------------- Call spot-Interface ----------------------------------- #
count = 1


planning_list = [planning_problem]

test = registerScenario(1, lanelets, dynamicObstacles, planning_list)
print('Register Scenario finish with status:', test)


test = doOccupancyPrediction(1, 0.0, 0.1, 10.0, 2)#py::int_& ScenarioID, py::int_& StartTime, py::int_& TimeStep, py::int_& EndTime, py::int_& NumThreads);
test = doOccupancyPrediction(1, 0.0, 0.1, 10.0, 2)#py::int_& ScenarioID, py::int_& StartTime, py::int_& TimeStep, py::int_& EndTime, py::int_& NumThreads);
test = doOccupancyPrediction(1, 0.0, 0.1, 10.0, 2)#py::int_& ScenarioID, py::int_& StartTime, py::int_& TimeStep, py::int_& EndTime, py::int_& NumThreads);
#In a later step: this function returns the prediction
print('Occupancy Prediction finish with status:', test)

test = removeScenario(1)
print('Remove Scenario finish with status:', test)



