__author__ = "Daniel Tar"
__copyright__ = ""
__credits__ = [""]
__version__ = "0.0.1"
__maintainer__ = "TODO"
__email__ = "TODO"
__status__ = "Development"

import copy
import logging
import os
import sys
from typing import List, Tuple, Union

import numpy as np
import psutil
import shapely.geometry as sgeom
from commonroad.scenario.state import InitialState
from shapely.ops import unary_union

from commonroad.common.validity import is_natural_number
from commonroad.geometry.shape import Rectangle
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.prediction.prediction import TrajectoryPrediction, SetBasedPrediction, \
    Occupancy
from commonroad.scenario.obstacle import StaticObstacle, DynamicObstacle, PhantomObstacle, \
    EnvironmentObstacle, Obstacle
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.trajectory import State
from commonroad.visualization.mp_renderer import MPRenderer

LOGGER = logging.getLogger(__name__)

try:
    # commonroad-drivability-checker
    # (install from https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker)
    from commonroad_dc.collision.collision_detection.pycrcc_collision_dispatch import \
        create_collision_checker
    from commonroad_dc.collision.visualization.drawing import draw_collision_collisionchecker
except ImportError:
    LOGGER.warning("CommonRoad-Drivability-Checker could not be imported!")


class CppStdOutDiscarder:
    """
    A class for discarding the console/logging messages from the C++ codebase.
    """

    def __init__(self):
        try:
            sys.stdout.flush()
            # sys.stderr.flush()
        except OSError:
            pass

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
        try:
            sys.stdout.flush()
            # sys.stderr.flush()
        except OSError:
            pass

        os.dup2(self.orig_stdout, 1)
        # os.dup2(self.orig_stderr, 2)
        os.close(self.orig_stdout)
        # os.close(self.orig_stderr)

        os.close(self.logfile_out)
        # os.close(self.logfile_err)
        sys.stdout = sys.__stdout__


class SPOTException(RuntimeError):
    """
    Generic SPOT Exception to depict that the error comes from the C++ code.
    """

    def __init__(self, message):
        self.message = message


def parse_num_threads(num_threads: int = 1) -> int:
    """
    Limits the number of threads to the maximum available.

    :param num_threads: Desired number of threads.
    :return: The desired number of threads if it doesn't exceed the maximal available threads,
            the maximum number of threads otherwise.
    """

    assert isinstance(num_threads, int) and num_threads > 0, \
        "The number of threads must be a positive integer!"

    # src: https://stackoverflow.com/questions/1006289/how-to-find-out-the-number-of-cpus-using-python
    num_available_threads = len(psutil.Process().cpu_affinity())

    if num_threads > num_available_threads:
        num_threads = num_available_threads
        LOGGER.info(f"The num_threads set to the maximal available threads: {num_threads}!")

    return num_threads


def compute_filed_of_view_in_state_at_time_step(scenario: Scenario, ego_state: State, time_step: int = 0,
                                                sensor_range: float = 50,
                                                num_measurement_points: int = 360,
                                                do_plot: bool = False) -> np.ndarray:
    """
    Create sensor_area as circle with radius of sensor_range and discretization with
    num_measurement_points

    :param scenario: A scenario to compute.
    :param ego_state: The state from where to compute.
    :param time_step: For which time_step in the scenario to compute.
    :param sensor_range: Range of the sensor.
    :param num_measurement_points: The number of measurements taken within a whole 360 degree rotation.
    If num_measurement_points = 360, then at every 1 degree a measurement is performed.
    :param do_plot: Set to true, to plot the resulting area.

    :return: An area that can be observed from the ego vehicle, i.e. where the sensor points are not blocked by
            obstacles
    """

    assert isinstance(scenario, Scenario), '<SpotInterface>: Provided scenario is not valid!'
    assert isinstance(ego_state, State), '<SpotInterface>: Provided planning_problem is not valid!'
    assert is_natural_number(time_step)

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
        from matplotlib import pyplot as plt
        x, y = sensor_area.T  # only for plotting
        plt.plot(x, y, 'b')

        renderer = MPRenderer()
        draw_collision_collisionchecker(collision_checker.time_slice(time_step), renderer)

        def draw_state(mp_renderer: MPRenderer, state: State, color='#ee6c4d'):
            occ_state = Rectangle(4.0, 2.0, state.position, state.orientation)
            occ_state.draw(mp_renderer, draw_params={'shape': {'rectangle': {'facecolor': f'{color}'}}})

        draw_state(renderer, ego_state)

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
    """
    Wrapper function for computing the field of view in the sceanrio at time_step = 0,
    with ego_state = planning_problem.initial_state

    :param scenario: A scenario.
    :param planning_problem: A planning problem for the scenario.
    :param sensor_range: Range of the sensor.
    :param num_measurement_points: The number of measurements taken within a whole 360 degree rotation.
    If num_measurement_points = 360, then at every 1 degree a measurement is performed.
    :return: An area that can be observed from the ego vehicle, i.e. where the sensor points are not blocked by
    obstacles
    """

    return compute_filed_of_view_in_state_at_time_step(scenario=scenario,
                                                       ego_state=planning_problem.initial_state,
                                                       time_step=0,
                                                       sensor_range=sensor_range,
                                                       num_measurement_points=num_measurement_points)


def get_polygons_from_spot_lane_occupancy_vertices_list(struct_polygon_at_time_step) -> List[sgeom.Polygon]:
    """
    Restores a list of polygons from the list of points the SPOT returned.
    :param struct_polygon_at_time_step: List of points in a form of [[x1,y1], [x2,y2], ... [xn,yn]]
    :return: A list of restured shapely.geometry.Polygon's.
    """

    j = 1  # iterator over struct_polygon_at_time_step
    b = 0  # index to select struct_polygon_at_time_step that are the start of a new polygon
    poly_obj_list = []
    # shape_obj_list = []
    while j < len(struct_polygon_at_time_step):
        compare_vertice = struct_polygon_at_time_step[b]  # first vertice of next polygon
        if compare_vertice[0] == struct_polygon_at_time_step[j][0] and compare_vertice[1] == \
                struct_polygon_at_time_step[j][1]:
            if (j + 1) - b < 3:  # polygon has less than 3 vertices
                LOGGER.debug('Warning: one duplicated vertice skipped when copying predicted occupancies '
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


def get_unary_polygon(poly_list: List[sgeom.Polygon], increment: float = 1e-3) -> Tuple[sgeom.Polygon, int]:
    """
    Increase the area of the polygons by the increment value in the polygon list until their union will
    result in a simple polygon.
    :param poly_list: list of `shapely.geometry.Polygon`
    :param increment: the value to buffer the polygon with, default 1[mm]
    :return: The union of the buffered polygons, and the required iteration number
    """
    assert increment > 0.0, "The increment must be positive!"

    unary_polygon = unary_union(poly_list)
    iteration_counter = 0
    while isinstance(unary_polygon, sgeom.MultiPolygon):
        poly_list = [poly.buffer(increment) for poly in poly_list]
        unary_polygon = unary_union(poly_list)
        if iteration_counter > 100:
            raise SPOTException(
                f"<SPOTInterface/get_unary_polygon> could not create unary_polygon!")

        iteration_counter += 1

    return unary_polygon, iteration_counter


def occupancy_set_time_step_shift_to_zero(occ_set: List[Occupancy],
                                          from_time_step: int) -> None:
    """
    Shifts the occupancy lists' time step values from the given time step `from_time_step`
    to zero. Discard the occupancies where the `time_step` value is below `from_time_step`.
    :param occ_set: List of `Occupancy`.
    :param from_time_step: The time step we would like to shift to zero.
    :return:
    """
    assert isinstance(occ_set, List) and len(occ_set) > 0 and isinstance(occ_set[0], Occupancy), \
        '<SpotInterface/occupancy_set_time_step_shift_to_zero>: Provided occ_set is not a ' \
        'list of occupancies or it is an empty list!'
    assert is_natural_number(from_time_step)

    # prediction/occupancy_set
    del_occ_index = []
    for idx, occ in enumerate(occ_set):
        if occ.time_step < from_time_step:
            del_occ_index.append(idx)
        else:
            occ.time_step -= from_time_step

    for del_idx in sorted(del_occ_index, reverse=True):
        del occ_set[del_idx]


def trajectory_prediction_time_step_shift_to_zero(trajectory_prediction: TrajectoryPrediction,
                                                  from_time_step: int) -> None:
    """
    Shifts the trajectory prediction's time step values from the given time step `from_time_step`
    to zero. Discard the parts of trajectory where the `time_step` value is below `from_time_step`.
    :param trajectory_prediction: Trajectory Prediction
    :param from_time_step: The time step we would like to shift to zero.
    :return:
    """
    assert isinstance(trajectory_prediction, TrajectoryPrediction), \
        '<SpotInterface/trajectory_prediction_time_step_shift_to_zero>: Provided prediction is not a ' \
        'TrajectoryPrediction!'
    assert is_natural_number(from_time_step), \
        '<SpotInterface/trajectory_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a positive integer (greater than 0)!'

    # prediction
    pred = trajectory_prediction

    # prediction/trajectory
    pred.trajectory.initial_time_step = max(pred.trajectory.initial_time_step - from_time_step, 1)

    del_traj_state_index = []
    for idx, traj_state in enumerate(pred.trajectory.state_list):
        if traj_state.time_step < from_time_step:
            del_traj_state_index.append(idx)
        else:
            traj_state.time_step -= from_time_step

    for del_idx in sorted(del_traj_state_index, reverse=True):
        del pred.trajectory.state_list[del_idx]

    # prediction/occupancy_set
    occupancy_set_time_step_shift_to_zero(pred.occupancy_set, from_time_step)

    # prediction
    pred.initial_time_step = max(pred.initial_time_step - from_time_step, 1)
    pred.final_time_step = max(pred.final_time_step - from_time_step, 1)


def set_based_prediction_time_step_shift_to_zero(set_based_prediction: SetBasedPrediction,
                                                 from_time_step: int) -> None:
    """
    Shifts the trajectory prediction's time step values from the given time step `from_time_step`
    to zero. Discard the parts of trajectory where the `time_step` value is below `from_time_step`.
    :param set_based_prediction: Trajectory Prediction
    :param from_time_step: The time step we would like to shift to zero.
    :return:
    """

    assert isinstance(set_based_prediction, SetBasedPrediction), \
        '<SpotInterface/set_based_prediction_time_step_shift_to_zero>: Provided prediction is not a ' \
        'SetBasedPrediction!'
    assert is_natural_number(from_time_step), \
        '<SpotInterface/set_based_prediction_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a positive integer (greater than 0)!'

    # prediction
    pred = set_based_prediction

    # prediction/occupancy_set
    occupancy_set_time_step_shift_to_zero(pred.occupancy_set, from_time_step)

    # prediction
    pred.initial_time_step -= from_time_step

def extract_obstacles_from_time_step(scenario: Scenario, time_step: int):
    modified_scenario = Scenario(scenario.dt, scenario.scenario_id, scenario.author, scenario.tags,
        scenario.affiliation, scenario.source,
        scenario.location)
    # lanelet network is not changed so it does not need to be copied
    modified_scenario.add_objects(scenario.lanelet_network)
    modified_scenario.add_objects(scenario.static_obstacles)

    for obstacle in scenario.dynamic_obstacles:
        obstacle_state = obstacle.state_at_time(time_step)
        if obstacle_state is not None: # add it to the new scenario
            obstacle_state = InitialState(
                position=obstacle_state.position,
                orientation=obstacle_state.orientation,
                velocity=obstacle_state.velocity,
                time_step=obstacle_state.time_step,
                yaw_rate=0.0,
                slip_angle=0.0,
            )
            new_obstacle = DynamicObstacle(
                obstacle_id=obstacle.obstacle_id,
                obstacle_type=obstacle.obstacle_type,
                obstacle_shape=obstacle.obstacle_shape,
                initial_state=obstacle_state
            )
            modified_scenario.add_objects(new_obstacle)

    return modified_scenario



def scenario_time_step_shift_to_zero(scenario: Scenario, from_time_step: int,
                                     custom_obstacles: Union[List[Obstacle], None] = None) -> Scenario:
    """
    The function shifts the scenario's time_step values will all of its information
    :param scenario: CommonRoad Scenario
    :param from_time_step: Which time set will be the new zero time step, states before this timestep
                                will be deleted.
    :param custom_obstacles: if this given, then remove all obstacles from the scenario and use only these
    :return: The modified Scenario.
    """
    assert isinstance(scenario, Scenario), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided scenario is not valid!'

    assert is_natural_number(from_time_step), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a natural number!'

    # modified_scenario = copy.deepcopy(scenario)

    modified_scenario = Scenario(scenario.dt, scenario.scenario_id, scenario.author, scenario.tags,
                                 scenario.affiliation, scenario.source,
                                 scenario.location)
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
                    # shift whole trajectory
                    if from_time_step <= initial_time_step:

                        # initial state - do not have to be replaced
                        obs.initial_state.time_step -= from_time_step
                        assert obs.initial_state.time_step >= 0

                        trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                                                                      from_time_step=from_time_step)

                    # shift part trajectory
                    else:

                        # initial state - have to be replaced
                        obs.initial_state = copy.deepcopy(obs.prediction.trajectory.state_at_time_step(
                            from_time_step))
                        obs.initial_state.time_step = 0

                        trajectory_prediction_time_step_shift_to_zero(obs.prediction,
                                                                      from_time_step=from_time_step)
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
                    # shift whole trajectory
                    # but only if from_time_step <= initial_time_step
                    # otherwise convert to Phantom obstacle ( we lose the initial state)
                    if from_time_step <= initial_time_step:

                        # initial state - do not have to be replaced
                        obs.initial_state.time_step -= from_time_step

                        set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                                     from_time_step=from_time_step)
                        obstacles_to_add.append(obs)
                    # shift part trajectory
                    else:
                        sbp = copy.deepcopy(obs.prediction)

                        set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                                     from_time_step=from_time_step)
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

                set_based_prediction_time_step_shift_to_zero(obs.prediction,
                                                             from_time_step=from_time_step)
                obstacles_to_add.append(obs)

        elif isinstance(obs, EnvironmentObstacle):
            continue

    if obstacles_to_add:
        modified_scenario.add_objects(obstacles_to_add)

    if converted_obs:
        modified_scenario.add_objects(converted_obs)

    return modified_scenario


def scenario_with_spot_obstacles_at_time_step(
        scenario: Scenario, time_step: int,
        custom_obstacles: Union[List[Obstacle], None] = None) -> Scenario:
    """
    SPOT needs a scenario with a list of obstacles. However, it can only predict for the 0th time_step of the
    scenario. To allow predicting for other time_step's than 0, the function gets the obstacles' states at the
    new `time_step` and set their time_step value to 0. Other states will be discarded, hence they are not
    needed for the SPOT computation.
    !!! spot only needs the initial states for prediction !!!

    :param scenario:    CommonRoad Scenario
    :param time_step:   Time step to select from the scenario.
    :param custom_obstacles:    If a list of custom obstacles is given, then it only considers their states.
    :return: The modified scenario.
    """

    assert isinstance(scenario, Scenario), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided scenario is not valid!'

    assert is_natural_number(time_step), \
        '<SpotInterface/scenario_time_step_shift_to_zero>: Provided time_step has to be ' \
        'a natural number!'

    modified_scenario = Scenario(scenario.dt, scenario.scenario_id, scenario.author, scenario.tags,
                                 scenario.affiliation, scenario.source,
                                 scenario.location)
    # lanelet network is not changed so it does not need to be copied
    modified_scenario.add_objects(scenario.lanelet_network)

    # spot can handle only obstacles with initial state (dynamic and static)
    obstacles_to_modify = scenario.dynamic_obstacles + scenario.static_obstacles if custom_obstacles is None \
        else custom_obstacles

    obstacles_to_add = []

    for obs in obstacles_to_modify:
        if isinstance(obs, StaticObstacle):
            # we do not have to do anything, because its initial timestep stays the same
            # theoretically it is always 0
            obstacles_to_add.append(copy.deepcopy(obs))
            continue
        elif isinstance(obs, DynamicObstacle):
            if not hasattr(obs, 'prediction') or obs.prediction is None:
                initial_time_step = obs.initial_state.time_step

                if time_step == initial_time_step:
                    initial_state = copy.deepcopy(obs.initial_state)
                    obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape,
                                          initial_state)
                    obs.initial_state.time_step = 0
                    obstacles_to_add.append(obs)

            elif isinstance(obs.prediction, TrajectoryPrediction):
                initial_time_step = obs.initial_state.time_step

                if time_step == initial_time_step:
                    initial_state = copy.deepcopy(obs.initial_state)
                else:
                    # initial state - have to be replaced
                    initial_state = copy.deepcopy(obs.prediction.trajectory.state_at_time_step(
                        time_step))

                if initial_state is not None:
                    initial_state = InitialState(
                        position=initial_state.position,
                        orientation=initial_state.orientation,
                        velocity=initial_state.velocity,
                        time_step=initial_state.time_step,
                        yaw_rate=0.0,
                        slip_angle=0.0,
                    )
                    obs = DynamicObstacle(obs.obstacle_id, obs.obstacle_type, obs.obstacle_shape,
                                          initial_state)
                    obs.initial_state.time_step = 0
                    obstacles_to_add.append(obs)

    if obstacles_to_add:
        modified_scenario.add_objects(obstacles_to_add)

    return modified_scenario


def update_planning_problem(planning_problem: PlanningProblem,
                            ego_state_in_scenario_time_step: State) -> PlanningProblem:
    """
    The SPOT gets the ego vehicle's state from the planning problem. In order to provide the current state
    of the ego vehicle the planning problem has to be updated.
    :param planning_problem: PlanningProblem to be updated.
    :param ego_state_in_scenario_time_step: The state of the ego vehicle in the time step of the prediction.
    :return: The modified planning problem.
    """
    modified_planning_problem = copy.deepcopy(planning_problem)
    # update only position, velocity, orientation - because the spot pybinding interface is only using
    # these attributes
    modified_planning_problem.initial_state.position = ego_state_in_scenario_time_step.position
    modified_planning_problem.initial_state.velocity = ego_state_in_scenario_time_step.velocity
    modified_planning_problem.initial_state.orientation = ego_state_in_scenario_time_step.orientation
    return modified_planning_problem
