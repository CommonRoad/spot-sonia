# Commonroad stuff (To be checked, what is needed when)
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, Obstacle, ObstacleType
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import Union, List, Set, Dict, Tuple
from collections import defaultdict
from commonroad.planning.planning_problem import PlanningProblem

# Needed for Commonroad prediction
from commonroad.geometry.shape import Rectangle, Circle, Polygon, ShapeGroup
from commonroad.prediction.prediction import Occupancy, SetBasedPrediction
from commonroad.scenario.trajectory import State
import numpy as np

from Helper_SpotInterface import compute_field_of_view  # requires commonroad-collision-checker

# Custom interface
import spot
# from spot import updateScenario
# from spot import removeScenario
# from spot import doOccupancyPrediction
# from spot import registerScenario

# ------------------------------- Open commonraod (cr) scenario ----------------------------------- #
scenario_name = 'DEU_Muc-3_1_T-1'
scenario_path = 'unittest_data/'  # or use path/to/commonroad_scenarios

cr_scenario, cr_planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
cr_planning_problem_set = list(cr_planning_problem_set.planning_problem_dict.values())[0]
# Add here (py::list py_obstacles, py::object py_myCar, py::object py_roadNetwork, py::list py_timeInterval, int num_threads);

# --------------------------- (Optionally) create field-of-view of the ego vehicle ----------------------------------- #
consider_occlusion = False  # set to True if you want SPOT to create phantom obstacles
field_of_view = np.empty([0, 2], float)

if consider_occlusion:
    # sensor_area is (currently) circle with radius of sensor_range and discretization with num_measurement_points
    field_of_view = compute_field_of_view(cr_scenario, cr_planning_problem_set, sensor_range=75,
                                          num_measurement_points=360)

# --------------------------- Call SPOT-Interface ----------------------------------- #
spot_scenario_id = 1
test = spot.registerScenario(spot_scenario_id, cr_scenario.lanelet_network.lanelets, cr_scenario.dynamic_obstacles,
                             [cr_planning_problem_set], field_of_view) # Todo: use keywords like ScenarioID= ...
print('Register Scenario finish with status:', test)
if test:
    quit()

# --------------------------- Update obstacle params ----------------------------------- #
# Play around a bit with these params and see what happens..
update_dict = {
    "obstacles": {
        0: { # 0 means that all obstacles will be changed
            "a_max": 2.0,
            "compute_occ_m1": True,
            "compute_occ_m2": True,
            "compute_occ_m3": True
        }
    },
    "egoVehicle": {
        0: { # ID is ignored for ego vehicle
            "a_max": 1.0,
            "length": 30.0,
            "width": 2.0
        }
    }
}
test = spot.updateProperties(spot_scenario_id, update_dict)
print('Update Properties finished with status:', test)

# --------------------------- Occupancy calculation ----------------------------------- #
start_time = 0.0
time_step_size = 0.1
end_time = 15 * time_step_size + start_time
num_threads = 2
print('Calling SPOT prediction with ', num_threads, 'threads and for time interval [', start_time, ', ', end_time,
      '] with step size of ', time_step_size)
# py::list py_doOccupancyPrediction(py::int_ &ScenarioID, py::float_ &StartTime, py::float_ &TimeStep, py::float_ &EndTime, py::int_ &NumThreads)
test = spot.doOccupancyPrediction(spot_scenario_id, float(start_time), float(time_step_size), float(end_time), num_threads)

# copy prediction into dynamic obstacles of commonroad scenario
print('Number of predicted obstacles:', len(test))
k = 0  # iterator over cr_dynamic_obstacles
phantom_obstacles_id_begin = 50000000  # to avoid non-unique ids in cr_scenario
for cpp_obstacle in test:
    # print('Copying output for obstacle with ID ', cpp_obstacle[0], 'to CommonRoad scenario')

    # initialise
    occupancy_list = []
    # print(int(end_time/time_step_size))
    for i in range(int(end_time / time_step_size) + 1):
        # ToDo: check if is correct that len(cpp_obstacle[1]) == (end_time / scenario.dt) + 1
        occ = Occupancy(i + 1, ShapeGroup([]))
        occupancy_list.append(occ)
    # print(len(occupancy_list))

    # all occupancy polygons (cpp_obstacle[1]) are stored in one list; thus, we need to separate each polygon
    i = 0  # iterator over occupancy_list
    for vertices_at_time_step in cpp_obstacle[1]:
        # print('Occupancy for timestep :',i)
        # print('Size of vertices: ', len(vertices_at_time_step[1]))
        # print(vertices_at_time_step[1])
        j = 1  # iterator over vertices_at_time_step
        b = 0  # index to select vertices_at_time_step that are the start of a new polygon
        while j < len(vertices_at_time_step[1]):
            compare_vertice = vertices_at_time_step[1][b]  # first vertice of next polygon
            if compare_vertice[0] == vertices_at_time_step[1][j][0] and compare_vertice[1] == \
                    vertices_at_time_step[1][j][1]:
                if (j + 1) - b < 3:  # polygon has less than 3 vertices
                    print('Warning: one duplicated vertice skipped when copying predicted occupancies to CommonRoad')
                    b += 1  # try next vertice as first vertice (in case of equal vertices directly after each other)
                else:
                    shape_obj = Polygon(np.array(vertices_at_time_step[1][b:j + 1]))
                    occupancy_list[i].shape.shapes.append(shape_obj)
                    j += 1
                    b = j
            j += 1
        assert b == j - 1, ('Last polygon not closed (at time_step = ', i, ', b = ', b)
        i += 1

    # for phantom object from spot, create new cr_obstacle
    if k >= len(cr_scenario.dynamic_obstacles):
        cr_scenario.add_objects(DynamicObstacle(k + 1 + phantom_obstacles_id_begin, ObstacleType.UNKNOWN,
                                                Rectangle(0, 0), State(position=np.array([0, 0]), orientation=0,
                                                                       time_step=0)))

    # set occupancy as prediction of cr_obstacle
    cr_scenario.dynamic_obstacles[k].prediction = SetBasedPrediction(spot_scenario_id, occupancy_list[0:])
    k += 1

# --------------------------- write and display result ----------------------------------- #
test = spot.writeScenarioToXML(spot_scenario_id, "DEU_Muc-3_1_S-1.xml")
print('write Spot Scenario to XML finished with status:', test)

plt.clf()
plt.cla()
plt.close()
fig, ax = plt.subplots(1)
draw_object(cr_scenario)
draw_object(cr_planning_problem_set)
if consider_occlusion:
    x, y = field_of_view.T
    plt.plot(x, y, 'r')
ax.autoscale_view()
# plt.axis('off')
plt.gca().set_aspect('equal')
plt.show()

# --------------------------- remove cpp scenario ----------------------------------- #
test = spot.removeScenario(spot_scenario_id)
print('Remove Spot Scenario finished with status:', test)
