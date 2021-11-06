import io
import os
import sys
from io import StringIO
from typing import List, Tuple, Union
import numpy as np
import copy
import warnings
import psutil

import shapely.geometry as sgeom
from commonroad.prediction.prediction import TrajectoryPrediction, Prediction, SetBasedPrediction, \
    Occupancy
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, PhantomObstacle, \
    EnvironmentObstacle, Obstacle
from commonroad.scenario.scenario import Scenario
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.trajectory import State
from commonroad.visualization.draw_dispatch_cr import draw_object
from commonroad.common.validity import is_natural_number

# commonroad-drivability-checker
# (install from https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker)
from commonroad_dc.collision.collision_detection.pycrcc_collision_dispatch import \
    create_collision_checker
from commonroad_dc.collision.visualization.draw_dispatch import draw_object as draw_object_cc
from line_profiler_pycharm import profile
from shapely.ops import unary_union


class CppStdOutDiscarder:
    def __init__(self):
        sys.stdout.flush()
        # sys.stderr.flush()
        self.logpath_out = os.devnull
        # self.logpath_err = os.devnull

        self.logfile_out = os.open(self.logpath_out, os.O_WRONLY | os.O_TRUNC | os.O_CREAT)
        # self.logfile_err = os.open(self.logpath_err, os.O_WRONLY | os.O_TRUNC | os.O_CREAT)

    def __enter__(self):
        self.orig_stdout = os.dup(1)
        # self.orig_stderr = os.dup(2)
        self.new_stdout = os.dup(1)
        # self.new_stderr = os.dup(2)
        os.dup2(self.logfile_out, 1)
        # os.dup2(self.logfile_err, 2)
        sys.stdout = os.fdopen(self.new_stdout, 'w')
        # sys.stderr = os.fdopen(self.new_stderr, 'w')

    def __exit__(self, exc_type, exc_val, exc_tb):
        sys.stdout.flush()
        # sys.stderr.flush()

        os.dup2(self.orig_stdout, 1)
        # os.dup2(self.orig_stderr, 2)
        os.close(self.orig_stdout)
        # os.close(self.orig_stderr)

        os.close(self.logfile_out)
        # os.close(self.logfile_err)
        sys.stdout = sys.__stdout__


class SPOTException(RuntimeError):
    def __init__(self, message):
        self.message = message


def parse_num_threads(num_threads: int = 1) -> int:
    assert isinstance(num_threads, int) and num_threads > 0, \
        "The number of threads must be a positive integer!"

    # src: https://stackoverflow.com/questions/1006289/how-to-find-out-the-number-of-cpus-using-python
    num_available_threads = len(psutil.Process().cpu_affinity())

    if num_threads > num_available_threads:
        num_threads = num_available_threads
        warnings.warn(f"The num_threads set to the maximal available threads: {num_threads}!")

    return num_threads


@profile
def compute_filed_of_view_in_state_at_time_step(scenario: Scenario, ego_state: State, time_step: int = 0,
                                                sensor_range: float = 50,
                                                num_measurement_points: int = 360, do_plot: bool = False) -> np.ndarray:
    """
    Create sensor_area as circle with radius of sensor_range and discretization with
    num_measurement_points

    Parameters
    ----------
    scenario
    ego_state
    time_step
    sensor_range
    num_measurement_points
    do_plot

    Returns
    -------
    An area that can be observed from the ego vehicle, i.e. where the sensor points are not blocked by
    obstacles
    """
    assert isinstance(scenario, Scenario), '<SpotInterface>: Provided scenario is not valid!'
    assert isinstance(ego_state, State), '<SpotInterface>: Provided planning_problem is not valid!'

    # create sensor_area as circle with radius of sensor_range and discretization with
    # num_measurement_points
    central_angle = 2 * np.pi / num_measurement_points
    sensor_area = np.empty([num_measurement_points + 1, 2], float)
    for i in range(num_measurement_points + 1):  # clock-wise oder of vertices
        sensor_area[i][0] = sensor_range * np.sin(i * central_angle + ego_state.orientation) + \
                            ego_state.position[0]
        sensor_area[i][1] = sensor_range * np.cos(i * central_angle + ego_state.orientation) + \
                            ego_state.position[1]

    # create collision_checker from obstacles in scenario
    collision_checker = create_collision_checker(scenario)

    if do_plot:
        from matplotlib import do_plot as plt
        x, y = sensor_area.T  # only for plotting
        plt.plot(x, y, 'b')

        draw_object_cc(collision_checker.time_slice(time_step))
        draw_object(ego_state)

    # compute area that can be observed from the ego vehicle,
    #   i.e. where the sensor points are not blocked by obstacles
    field_of_view = np.empty([sensor_area.shape[0], 2], float)
    for i in range(sensor_area.shape[0]):
        # colliding_segment is the part of the line ego_position - sensor_area[i] that collides
        colliding_segment = collision_checker.time_slice(time_step).raytrace(
            ego_state.position[0],
            ego_state.position[1],
            sensor_area[i][0], sensor_area[i][1], True)
        if colliding_segment:
            # select vertex that is behind the obstacle (i.e. further away from ego initial position)
            if np.linalg.norm([colliding_segment[0][0] - ego_state.position[0],
                               colliding_segment[0][1] - ego_state.position[1]]) <= \
                    np.linalg.norm([colliding_segment[0][2] - ego_state.position[0],
                                    colliding_segment[0][3] - ego_state.position[1]]):
                field_of_view[i][0] = colliding_segment[0][2]
                field_of_view[i][1] = colliding_segment[0][3]
            else:
                field_of_view[i][0] = colliding_segment[0][0]
                field_of_view[i][1] = colliding_segment[0][1]

            # plt.plot(field_of_view[i][0], field_of_view[i][1], 'rx')  # only for plotting

            # TODO: for i-1 on first and i+1 on last colliding_segment, rotate colliding_segment[2]
            #  and [3] by central_angle to over-approximate the obstacles optionally, on this i-1 and
            #  i+1, also append field_of_view with sensor_area[i] (to have straight edges)
        else:
            field_of_view[i][0] = sensor_area[i][0]
            field_of_view[i][1] = sensor_area[i][1]

    if do_plot:
        x, y = field_of_view.T  # only for plotting
        plt.plot(x, y, 'r')
        plt.autoscale()
        plt.axis('equal')
        plt.show(block=False)

    return field_of_view


def compute_field_of_view(scenario: Scenario, planning_problem: PlanningProblem,
                          sensor_range: float = 50,
                          num_measurement_points: int = 360) -> np.ndarray:
    return compute_filed_of_view_in_state_at_time_step(scenario=scenario,
                                                       ego_state=planning_problem.initial_state,
                                                       time_step=0,
                                                       sensor_range=sensor_range,
                                                       num_measurement_points=num_measurement_points)


@profile
def get_polygons_from_spot_lane_occupancy_vertices_list(struct_polygon_at_time_step):
    j = 1  # iterator over struct_polygon_at_time_step
    b = 0  # index to select struct_polygon_at_time_step that are the start of a new polygon
    poly_obj_list = []
    # shape_obj_list = []
    while j < len(struct_polygon_at_time_step):
        compare_vertice = struct_polygon_at_time_step[b]  # first vertice of next polygon
        if compare_vertice[0] == struct_polygon_at_time_step[j][0] and compare_vertice[1] == \
                struct_polygon_at_time_step[j][1]:
            if (j + 1) - b < 3:  # polygon has less than 3 vertices
                print('Warning: one duplicated vertice skipped when copying predicted occupancies '
                      'to CommonRoad')
                b += 1  # try next vertice as first vertice (in case of equal vertices directly after
                # each other)
            else:
                # polygon has at least 3 vertices
                poly_obj = sgeom.Polygon(struct_polygon_at_time_step[b:j + 1])
                # shape_obj = crgs.Polygon(np.array(occupancy_vertices_list[b:j + 1]))
                # update list
                poly_obj_list.append(poly_obj)
                # shape_obj_list.append(shape_obj)
                j += 1
                b = j
        j += 1
    assert b == j - 1, ('Last polygon not closed (b = ', b)
    # assert len(poly_obj_list) == num_of_lanes, "<SPOT Result Processing> bad number of got polygons"
    return poly_obj_list


def get_unary_polygon(poly_list: List[sgeom.Polygon], increment: float = 1e-5) -> Tuple[sgeom.Polygon, int]:
    unary_polygon = unary_union(poly_list)
    iteration_counter = 0
    while isinstance(unary_polygon, sgeom.MultiPolygon):
        poly_list = [poly.buffer(increment) for poly in poly_list]
        unary_polygon = unary_union(poly_list)
        if iteration_counter > 100:
            raise SPOTException(
                f"<SPOTInterface/get_unary_polygon> could not create unary_polygon!")

        iteration_counter = iteration_counter + 1

    return unary_polygon, iteration_counter


@profile
def occupancy_set_time_step_shift_to_zero(occ_set: List[Occupancy],
                                          from_time_step: int,
                                          time_delta: int):
    assert isinstance(occ_set, List) and len(occ_set) > 0 and isinstance(occ_set[0], Occupancy), \
        '<SpotInterface/occupancy_set_time_step_shift_to_zero>: Provided occ_set is not a ' \
        'list of occupancies or it is an empty list!'

    # prediction/occupancy_set
    del_occ_index = []
    for idx, occ in enumerate(occ_set):
        if occ.time_step < from_time_step:
            del_occ_index.append(idx)
        else:
            occ.time_step = occ.time_step - time_delta

    for del_idx in sorted(del_occ_index, reverse=True):
        del occ_set[del_idx]


@profile
def trajectory_prediction_time_step_shift_to_zero(trajectory_prediction: TrajectoryPrediction,
                                                  from_time_step: int,
                                                  time_delta: int):
    assert isinstance(trajectory_prediction, TrajectoryPrediction), \
        '<SpotInterface/trajectory_prediction_time_step_shift_to_zero>: Provided prediction is not a ' \
        'TrajectoryPrediction!'
    assert from_time_step > 0 and isinstance(from_time_step, int), \
        '<SpotInterface/trajectory_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a positive integer (greater than 0)!'
    assert isinstance(time_delta, int), \
        '<SpotInterface/trajectory_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'an integer!'

    # prediction
    pred = trajectory_prediction

    # prediction/trajectory
    pred.trajectory.initial_time_step = max(pred.trajectory.initial_time_step - time_delta, 1)

    del_traj_state_index = []
    for idx, traj_state in enumerate(pred.trajectory.state_list):
        if traj_state.time_step < from_time_step:
            del_traj_state_index.append(idx)
        else:
            traj_state.time_step = traj_state.time_step - time_delta

    for del_idx in sorted(del_traj_state_index, reverse=True):
        del pred.trajectory.state_list[del_idx]

    # prediction/occupancy_set
    occupancy_set_time_step_shift_to_zero(pred.occupancy_set, from_time_step, time_delta)

    # prediction
    pred.initial_time_step = max(pred.initial_time_step - time_delta, 1)
    pred.final_time_step = max(pred.final_time_step - time_delta, 0)


@profile
def set_based_prediction_time_step_shift_to_zero(set_based_prediction: SetBasedPrediction,
                                                 from_time_step: int,
                                                 time_delta: int):
    assert isinstance(set_based_prediction, SetBasedPrediction), \
        '<SpotInterface/set_based_prediction_time_step_shift_to_zero>: Provided prediction is not a ' \
        'SetBasedPrediction!'
    assert from_time_step > 0 and isinstance(from_time_step, int), \
        '<SpotInterface/set_based_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a positive integer (greater than 0)!'
    assert isinstance(time_delta, int), \
        '<SpotInterface/set_based_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'an integer!'

    # prediction
    pred = set_based_prediction

    # prediction/occupancy_set
    occupancy_set_time_step_shift_to_zero(pred.occupancy_set, from_time_step, time_delta)

    # prediction
    pred.initial_time_step = pred.initial_time_step - time_delta


@profile
def scenario_time_step_shift_to_zero(scenario: Scenario, from_time_step: int,
                                     custom_obstacles: Union[List[Obstacle], None] = None) -> Scenario:
    """
    The function shifts the scenario's to_

    Parameters
    ----------
    scenario
    from_time_step
    custom_obstacles    if this given, then remove all obstacles from the scenario and use only these

    Returns
    -------

    """

    assert isinstance(scenario, Scenario), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided scenario is not valid!'

    assert is_natural_number(from_time_step), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a natural number!'

    # modified_scenario = copy.deepcopy(scenario)

    modified_scenario = Scenario(scenario.dt, scenario.scenario_id, scenario.author, scenario.tags,
                                 scenario.affiliation, scenario.source,
                                 scenario.location, scenario.benchmark_id)
    # lanelet network is not changed so it does not need to be copied
    modified_scenario.add_objects(scenario.lanelet_network)

    obstacles_to_modify = scenario.obstacles if custom_obstacles is None else custom_obstacles

    if from_time_step == 0:
        # warnings.warn("<SpotInterface/scenario_time_step_shift_to_zero> no shift happened!")
        modified_scenario.add_objects(obstacles_to_modify)
        return modified_scenario

    obstacles_to_add = []
    converted_obs = []

    for obs in obstacles_to_modify:
        if isinstance(obs, StaticObstacle):
            # we do not have to do anything, because its initial timestep stays the same
            # theoretically it is always 0
            obstacles_to_add.append(copy.deepcopy(obs))
            continue
        elif isinstance(obs, DynamicObstacle):
            if not hasattr(obs, 'prediction'):
                # modified_scenario.remove_obstacle(obs)
                continue
            elif isinstance(obs.prediction, TrajectoryPrediction):
                initial_time_step = obs.initial_state.time_step
                pred_horizon = len(obs.prediction.occupancy_set)
                end_time_step = initial_time_step + pred_horizon
                final_time_step = obs.prediction.final_time_step

                if from_time_step > final_time_step:
                    # modified_scenario.remove_obstacle(obs)
                    continue
                # we can shift
                else:
                    obs = copy.deepcopy(obs)
                    # shift downward
                    if from_time_step <= initial_time_step:
                        if from_time_step < initial_time_step:
                            time_delta = abs(initial_time_step - from_time_step)
                        else:
                            time_delta = from_time_step

                        # initial state - do not have to be replaced
                        obs.initial_state.time_step = obs.initial_state.time_step - time_delta

                        trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                                                                      from_time_step=from_time_step,
                                                                      time_delta=time_delta)

                    # shift upward
                    else:
                        time_delta = abs(initial_time_step - from_time_step)

                        # initial state - have to be replaced
                        obs.initial_state = copy.deepcopy(obs.prediction.trajectory.state_at_time_step(
                            from_time_step))
                        obs.initial_state.time_step = 0

                        trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                                                                      from_time_step=from_time_step,
                                                                      time_delta=time_delta)
                    obstacles_to_add.append(obs)

            elif isinstance(obs.prediction, SetBasedPrediction):
                initial_time_step = obs.initial_state.time_step
                pred_horizon = len(obs.prediction.occupancy_set)
                end_time_step = initial_time_step + pred_horizon
                final_time_step = end_time_step

                if from_time_step > final_time_step:
                    # modified_scenario.remove_obstacle(obs)
                    continue
                # we can shift
                else:
                    obs = copy.deepcopy(obs)
                    # shift downward
                    # but only if from_time_step <= initial_time_step
                    # otherwise convert to Phantom obstacle ( we lose the initial state)
                    if from_time_step <= initial_time_step:
                        if from_time_step < initial_time_step:
                            time_delta = abs(initial_time_step - from_time_step)
                        else:
                            time_delta = from_time_step

                        # initial state - do not have to be replaced
                        obs.initial_state.time_step = obs.initial_state.time_step - time_delta

                        set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                                     from_time_step=from_time_step,
                                                                     time_delta=time_delta)
                        obstacles_to_add.append(obs)
                    # shift upward
                    else:
                        time_delta = - abs(initial_time_step - from_time_step)
                        sbp = copy.deepcopy(obs.prediction)

                        set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                                     from_time_step=from_time_step,
                                                                     time_delta=time_delta)
                        phantom_obstacle = PhantomObstacle(obs.obstacle_id, sbp)

                        # modified_scenario.remove_obstacle(obs)
                        converted_obs.append(phantom_obstacle)

        elif isinstance(obs, PhantomObstacle):
            initial_time_step = obs.initial_state.time_step
            pred_horizon = len(obs.prediction.occupancy_set)
            end_time_step = initial_time_step + pred_horizon
            final_time_step = end_time_step

            if from_time_step > final_time_step:
                # modified_scenario.remove_obstacle(obs)
                continue
            # we can shift
            else:
                obs = copy.deepcopy(obs)
                # shift downward
                if from_time_step < initial_time_step:
                    time_delta = abs(initial_time_step - from_time_step)
                elif from_time_step == initial_time_step:
                    time_delta = from_time_step
                # shift upward
                else:
                    time_delta = - abs(initial_time_step - from_time_step)

                set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                             from_time_step=from_time_step,
                                                             time_delta=time_delta)
                obstacles_to_add.append(obs)

        elif isinstance(obs, EnvironmentObstacle):
            continue

    if obstacles_to_add:
        modified_scenario.add_objects(obstacles_to_add)

    if converted_obs:
        modified_scenario.add_objects(converted_obs)

    return modified_scenario


@profile
def scenario_with_spot_obstacles_at_time_step(scenario: Scenario, from_time_step: int,
                                              custom_obstacles: Union[List[Obstacle], None] = None) -> Scenario:
    """
    The function shifts the scenario's to_
    !!! spot only needs the initial states for prediction !!!

    Parameters
    ----------
    scenario
    from_time_step
    custom_obstacles    if this given, then remove all obstacles from the scenario and use only these

    Returns
    -------

    """

    assert isinstance(scenario, Scenario), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided scenario is not valid!'

    assert is_natural_number(from_time_step), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a natural number!'

    # modified_scenario = copy.deepcopy(scenario)

    modified_scenario = Scenario(scenario.dt, scenario.scenario_id, scenario.author, scenario.tags,
                                 scenario.affiliation, scenario.source,
                                 scenario.location, scenario.benchmark_id)
    # lanelet network is not changed so it does not need to be copied
    modified_scenario.add_objects(scenario.lanelet_network)

    # spot can handle only obstacles with initial state (dynamic and static)
    obstacles_to_modify = scenario.dynamic_obstacles + scenario.static_obstacles if custom_obstacles is None else custom_obstacles

    # if from_time_step == 0:
    #     # warnings.warn("<SpotInterface/scenario_time_step_shift_to_zero> no shift happened!")
    #     modified_scenario.add_objects(obstacles_to_modify)
    #     return modified_scenario

    obstacles_to_add = []
    converted_obs = []

    for obs in obstacles_to_modify:
        if isinstance(obs, StaticObstacle):
            # we do not have to do anything, because its initial timestep stays the same
            # theoretically it is always 0
            obstacles_to_add.append(copy.deepcopy(obs))
            continue
        elif isinstance(obs, DynamicObstacle):
            if not hasattr(obs, 'prediction'):
                # modified_scenario.remove_obstacle(obs)
                continue
            elif isinstance(obs.prediction, TrajectoryPrediction):
                initial_time_step = obs.initial_state.time_step
                pred_horizon = len(obs.prediction.occupancy_set)
                end_time_step = initial_time_step + pred_horizon
                final_time_step = obs.prediction.final_time_step

                # if from_time_step == 0:
                #     initial_state = copy.deepcopy(obs.initial_state)
                # else:
                #     # initial state - have to be replaced
                #     initial_state = copy.deepcopy(obs.prediction.trajectory.state_at_time_step(
                #         from_time_step))
                # if initial_state is not None:
                #     obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape, initial_state)
                #     obs.initial_state.time_step = 0
                #     obstacles_to_add.append(obs)

                if from_time_step > final_time_step:
                    # modified_scenario.remove_obstacle(obs)
                    continue
                # we can shift
                else:
                    # shift downward
                    if from_time_step < initial_time_step:
                        # spot does not check the time_step value, if there is an initial state then it predicts
                        continue
                        # if from_time_step < initial_time_step:
                        #     time_delta = abs(initial_time_step - from_time_step)
                        # else:
                        #     time_delta = from_time_step
                        #
                        # # initial state - do not have to be replaced
                        # initial_state = copy.deepcopy(obs.initial_state)
                        # obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape, initial_state)
                        # obs.initial_state.time_step = obs.initial_state.time_step - time_delta

                        # spot only needs the initial states for prediction!!
                        # trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                        #                                               from_time_step=from_time_step,
                        #                                               time_delta=time_delta)

                    elif from_time_step == initial_time_step:
                        initial_state = copy.deepcopy(obs.initial_state)
                        obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape, initial_state)
                        obs.initial_state.time_step = 0
                    # shift upward
                    else:
                        # time_delta = abs(initial_time_step - from_time_step)

                        # initial state - have to be replaced
                        initial_state = copy.deepcopy(obs.prediction.trajectory.state_at_time_step(
                            from_time_step))
                        if initial_state is not None:
                            obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape, initial_state)
                            obs.initial_state.time_step = 0

                        # spot only needs the initial states for prediction!!
                        # trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                        #                                               from_time_step=from_time_step,
                        #                                               time_delta=time_delta)

                    obstacles_to_add.append(obs)

            elif isinstance(obs.prediction, SetBasedPrediction):
                continue
                # # TODO needs to be tested
                # initial_time_step = obs.initial_state.time_step
                # pred_horizon = len(obs.prediction.occupancy_set)
                # end_time_step = initial_time_step + pred_horizon
                # final_time_step = end_time_step
                #
                # # TODO: use simply
                # # occupancy_at_time_step
                #
                # if from_time_step > final_time_step:
                #     # modified_scenario.remove_obstacle(obs)
                #     continue
                # # we can shift
                # else:
                #     obs = copy.deepcopy(obs)
                #     # shift downward
                #     # but only if from_time_step <= initial_time_step
                #     # otherwise convert to Phantom obstacle ( we lose the initial state)
                #     if from_time_step <= initial_time_step:
                #         if from_time_step < initial_time_step:
                #             time_delta = abs(initial_time_step - from_time_step)
                #         else:
                #             time_delta = from_time_step
                #
                #         # initial state - do not have to be replaced
                #         obs.initial_state.time_step = obs.initial_state.time_step - time_delta
                #
                #         set_based_prediction_time_step_shift_to_zero(obs.prediction,
                #                                                      from_time_step=from_time_step,
                #                                                      time_delta=time_delta)
                #         obstacles_to_add.append(obs)
                #     # shift upward
                #     else:
                #         time_delta = - abs(initial_time_step - from_time_step)
                #         sbp = copy.deepcopy(obs.prediction)
                #
                #         set_based_prediction_time_step_shift_to_zero(obs.prediction,
                #                                                      from_time_step=from_time_step,
                #                                                      time_delta=time_delta)
                #         phantom_obstacle = PhantomObstacle(obs.obstacle_id, sbp)
                #
                #         # modified_scenario.remove_obstacle(obs)
                #         converted_obs.append(phantom_obstacle)

        elif isinstance(obs, PhantomObstacle):
            continue
            # # TODO needs to be tested
            # initial_time_step = obs.initial_state.time_step
            # pred_horizon = len(obs.prediction.occupancy_set)
            # end_time_step = initial_time_step + pred_horizon
            # final_time_step = end_time_step
            #
            # if from_time_step > final_time_step:
            #     # modified_scenario.remove_obstacle(obs)
            #     continue
            # # we can shift
            # else:
            #     obs = copy.deepcopy(obs)
            #     # shift downward
            #     if from_time_step < initial_time_step:
            #         time_delta = abs(initial_time_step - from_time_step)
            #     elif from_time_step == initial_time_step:
            #         time_delta = from_time_step
            #     # shift upward
            #     else:
            #         time_delta = - abs(initial_time_step - from_time_step)
            #
            #     set_based_prediction_time_step_shift_to_zero(obs.prediction,
            #                                                  from_time_step=from_time_step,
            #                                                  time_delta=time_delta)
            #     obstacles_to_add.append(obs)

        elif isinstance(obs, EnvironmentObstacle):
            continue

    if obstacles_to_add:
        modified_scenario.add_objects(obstacles_to_add)

    if converted_obs:
        modified_scenario.add_objects(converted_obs)

    return modified_scenario


def update_planning_problem(planning_problem: PlanningProblem,
                            ego_state_in_scenario_time_step: State) -> PlanningProblem:
    modified_planning_problem = copy.deepcopy(planning_problem)
    # TODO: finish function

    return modified_planning_problem
