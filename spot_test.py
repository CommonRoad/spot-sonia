from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, Obstacle
from commonroad.prediction.spot_prediction import SpotPrediction
from spot import *
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import Union, List, Set, Dict, Tuple
from collections import defaultdict


def next_scenario(time_step, scenario):
    next_scenario_ = Scenario(scenario.dt, scenario.benchmark_id)
    next_scenario_.add_objects(scenario.lanelet_network)
    next_scenario_.add_objects(scenario.static_obstacles)
    for do in scenario.dynamic_obstacles:
        if time_step == do.initial_state.time_step:
            initial_state_dynamic_obstacle = do.initial_state
            initial_state_dynamic_obstacle.time_step = 0
        elif do.prediction is not None:
            traj = do.prediction.trajectory
            initial_state_dynamic_obstacle = traj.state_at_time_step(time_step)
            if initial_state_dynamic_obstacle is not None:
                initial_state_dynamic_obstacle.time_step = 0
            else:
                continue
        else:
            continue
        dynamic_obstacle = DynamicObstacle(obstacle_id=do.obstacle_id,
                                           obstacle_type=do.obstacle_type,
                                           obstacle_shape=do.obstacle_shape,
                                           initial_state=initial_state_dynamic_obstacle)
        next_scenario_.add_objects(dynamic_obstacle)
    return next_scenario_



# ------------------------------- open scenario----- ---------------------------#

scenario_name = 'DEU_Muc-3_1_T-1'
scenario_path = 'unittest_data/'  # or use path/to/commonroad_scenarios

scenario, planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
lanelets = scenario.lanelet_network.lanelets

# scenario = next_scenario(next_time_step, scenario)  # to obtain the obstacles at the next_time_step


# --------------------------- configure spot ----------------------------------- #

prediction_size_time_steps = 0.1
prediction_horizon_time_steps = 10
s = SpotPrediction(0, prediction_horizon_time_steps, prediction_size_time_steps)

num_threads = 4  # set number of threads for OpenMP

s.createRoadNetwork(lanelets)  # create lanes from lanelets

s.setEgoVehicle(planning_problem, -6.0, 4.0, 4.5, 1.8)  # set egoVehicle with a_min, a_max, length, and width
# s.cpp_myCar.useShapeAsRef(True)

s.setObstacles(scenario)

# s.setAmaxOfVehicles(5.0)
# s.setAminLongOfVehicles(-0.5)
# s.setAmaxLongOfVehicles(0.5)

# s.setSpeedingFactorOfVehicles(1.0)
# s.setVsOfVehicles(7)
# s.setVmaxOfVehicles(14)
#
# s.setComputeM1(False)
# s.setComputeM2(False)
# s.setComputeM3(True)
# s.setOnlyInLaneOfVehicles(False)  # calculate occupancies only for lanes of current position

# s.setAmaxOfPedestrians(0.6)
# s.setAstopOfPedestrians(0.6)
# s.setVmaxOfPedestrians(3.0)

# s.setComputeOccDynamicBasedOfPedestrians(False)
# s.setComputeOccRuleBasedOfPedestrians(False)
# s.setComputeBstop(False)
# s.setComputeBperp(False)
# s.setComputeBslack(False)
#
# s.setbCrossOfPedestrians(False)
# s.setbStopOfPedestrians(False)
# s.setbSlackOfPedestrians(False)

# s.setdPerpOfPedestrians(3.0)
# s.setdSlackOfPedestrians(0.7)
# s.setNotOnRoad(False)
# s.setAlpha_perp(1.3)


# --------------------------- run spot ----------------------------------- #

# run_unittests()  # run unit-test to test if spot is ok

s.calcOccupancies(num_threads, 1)  # run prediction (with second argument for verbose mode)

print("num_threads: ", num_threads)
print("received elapsed time: ", s.elapsed_time)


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