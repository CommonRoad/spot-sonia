# Commonroad stuff (To be checked, what is needed when)
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, Obstacle
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import Union, List, Set, Dict, Tuple
from collections import defaultdict
from commonroad.planning.planning_problem import PlanningProblem

# Needed for Commonroad prediction
from commonroad.geometry.shape import Rectangle, Circle, ShapeGroup
from commonroad.prediction.prediction import Occupancy, SetBasedPrediction
from commonroad.geometry.shape import Polygon
from numpy import array

# Custom interface
import spot

# from spot import updateScenario
# from spot import removeScenario
# from spot import doOccupancyPrediction
# from spot import registerScenario

# ------------------------------- open commonraod (cr) scenario ----------------------------------- #
scenario_name = 'DEU_Muc-3_1_T-1'
scenario_path = 'unittest_data/'  # or use path/to/commonroad_scenarios

cr_scenario, cr_planning_problem_set = CommonRoadFileReader(
    scenario_path + scenario_name + '.xml'
).open()
cr_planning_problem_set = list(cr_planning_problem_set.planning_problem_dict.values())[
    0
]
cr_planning_list = [cr_planning_problem_set]
cr_lanelets = cr_scenario.lanelet_network.lanelets
cr_dynamic_obstacles = cr_scenario.dynamic_obstacles
# Add here (py::list py_obstacles, py::object py_myCar, py::object py_roadNetwork, py::list py_timeInterval, int num_threads);

# --------------------------- Call spot-Interface ----------------------------------- #
spot_scenario_id = 1
test = spot.registerScenario(
    spot_scenario_id, cr_lanelets, cr_dynamic_obstacles, cr_planning_list
)
print('Register Scenario finish with status:', test)

# --------------------------- Update obstacle params ----------------------------------- #
# Play around a bit with these params and see what happens..
update_dict = {
    "obstacles": {
        2: {
            "v_max": 100.0,
            "compute_occ_m1": True,
            "compute_occ_m2": True,
            "compute_occ_m3": True,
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
print(
    'Calling SPOT prediction with ',
    num_threads,
    'threads and for time interval [',
    start_time,
    ', ',
    end_time,
    '] with step size of ',
    time_step_size,
)
# py::list py_doOccupancyPrediction(py::int_ &ScenarioID, py::float_ &StartTime, py::float_ &TimeStep, py::float_ &EndTime, py::int_ &NumThreads)
test = spot.doOccupancyPrediction(
    spot_scenario_id, start_time, time_step_size, end_time, num_threads
)

print('Number of obstacles:', len(test))
k = 0  # iterator over cr_dynamic_obstacles
for cpp_obstacle in test:
    print('Output for obstacle with ID ', cpp_obstacle[0])
    cr_occupancy_list = []
    # print(int(end_time/time_step_size))
    for j in range(int(end_time / time_step_size)):
        sh = ShapeGroup([])
        occ = Occupancy(j + 1, sh)
        cr_occupancy_list.append(occ)

    # print(len(cr_occupancy_list))
    i = 0  # iterator over cr_occupancy_list
    for vertices_at_time_step in cpp_obstacle[1]:
        # print('Occupancy for timestep :',i)
        # print('Size of vertices: ', len(vertices_at_time_step[1]))
        # print(vertices_at_time_step[1])
        j = 1  # iterator over vertices_at_time_step
        b = 0  # index to select non-duplicated vertices_at_time_step
        while b < len(vertices_at_time_step[1]):
            compare_vertice = vertices_at_time_step[1][b]
            if (
                compare_vertice[0] == vertices_at_time_step[1][j][0]
                and compare_vertice[1] == vertices_at_time_step[1][j][1]
            ):
                shape_obj = Polygon(array(vertices_at_time_step[1][b : j + 1]))
                cr_occupancy_list[i].shape.shapes.append(shape_obj)
                j += 1
                b = j
            j += 1
        i += 1
    cr_dynamic_obstacles[k].prediction = SetBasedPrediction(
        spot_scenario_id, cr_occupancy_list[0:]
    )
    k += 1

# --------------------------- write and display result ----------------------------------- #
test = spot.writeScenarioToXML(spot_scenario_id, "DEU_Muc-3_1_S-1.xml")
print('write Spot Scenario to XML finished with status:', test)

plt.clf()
plt.cla()
plt.close()
fig, ax = plt.subplots(1)
draw_object(cr_scenario)
ax.autoscale_view()
# plt.axis('off')
plt.gca().set_aspect('equal')
plt.show()

# --------------------------- remove cpp scenario ----------------------------------- #
test = spot.removeScenario(spot_scenario_id)
print('Remove Spot Scenario finished with status:', test)
