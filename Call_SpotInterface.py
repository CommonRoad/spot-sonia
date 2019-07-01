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


#Needed for Commonroad prediction
from commonroad.geometry.shape import Rectangle, Circle, ShapeGroup
from commonroad.prediction.prediction import Occupancy, SetBasedPrediction
from commonroad.geometry.shape import Polygon
from numpy import array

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

# --------------------------- Occupancy calculation ----------------------------------- #
EndTime = 0.1*30+0.00;
TimeStepSize = 0.1;
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)#py::int_& ScenarioID, py::int_& StartTime, py::int_& TimeStep, py::int_& EndTime, py::int_& NumThreads);
print('2 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)
print('2 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)
print('2 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)
print('2 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)
print('2 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 2)
print('3 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 3)
print('3 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 3)
print('3 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 3)
print('3 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 3)
print('4 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 4)
print('4 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 4)
print('4 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 4)
print('4 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 4)
print('5 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 5)
print('5 Threads')
test = doOccupancyPrediction(1, 0.0, TimeStepSize, EndTime, 5)
#print('Occupancy Prediction give back list', test)

print('Dynamic obstacles')
print(len(dynamicObstacles))
for singleObst in dynamicObstacles:
	print(singleObst.obstacle_id)

print('Number of obstacles:', len(test))
k = 0
for Obstacle in test:
	print('Output for obstacle with ID: ', Obstacle[0])
	obst = dynamicObstacles[k]

	occupancy_list = []
	#print(int(EndTime/TimeStepSize))
	for j in range(int(EndTime/TimeStepSize)):
		sh = ShapeGroup([])
		occ = Occupancy(j+1, sh)
		occupancy_list.append(occ)

	#print(len(occupancy_list))
	i = 0
	for TimeStep in Obstacle[1]:
		#print('Occupancy for timestep :',i)
		#print('Size of vertices: ', len(TimeStep[1]))
		#print(TimeStep[1])
		shape_obj = Polygon(array(TimeStep[1])) #All vertices
		#print(i)
		occupancy_list[i].shape.shapes.append(shape_obj)
		i = i+1
	obst.prediction = SetBasedPrediction(1, occupancy_list[0:])
	k = k+1


# --------------------------- display result ----------------------------------- #

plt.clf()
plt.cla()
plt.close()
fig,ax = plt.subplots(1)
draw_object(scenario)
ax.autoscale_view()
#plt.axis('off')
plt.gca().set_aspect('equal')
plt.show()


# --------------------------- remove scenario ----------------------------------- #
test = removeScenario(1)
print('Remove Scenario finish with status:', test)



