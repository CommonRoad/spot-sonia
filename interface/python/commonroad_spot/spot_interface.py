__author__ = "Daniel Tar"
__copyright__ = ""
__credits__ = [""]
__version__ = "0.0.1"
__maintainer__ = "TODO"
__email__ = "TODO"
__status__ = "Development"

import copy
import io
import logging
import sys
from contextlib import redirect_stdout, redirect_stderr
from typing import Union, List, Tuple, Dict

import numpy as np

from commonroad.common.validity import is_natural_number
from line_profiler_pycharm import profile

import matplotlib.pyplot as plt

import spot as pyspot
import commonroad.geometry.shape as crgs
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.prediction.prediction import Occupancy, SetBasedPrediction
from commonroad.scenario.lanelet import LaneletNetwork
from commonroad.scenario.obstacle import Obstacle, StaticObstacle, DynamicObstacle, PhantomObstacle, \
    EnvironmentObstacle
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.trajectory import State
from commonroad.visualization.mp_renderer import MPRenderer

from commonroad_spot.configurations import SPOTConfiguration
from commonroad_spot.util import compute_field_of_view, \
    scenario_time_step_shift_to_zero, \
    update_planning_problem, get_polygons_from_spot_lane_occupancy_vertices_list, get_unary_polygon, \
    SPOTException, parse_num_threads, CppStdOutDiscarder, scenario_with_spot_obstacles_at_time_step, \
    extract_obstacles_from_time_step

LOGGER = logging.getLogger(__name__)


class SPOTInterface:
    """
    Class to help to manage SPOT predictions for ego vehicles.
    REMARKS:
        - the interface only supports one scenario and one ego_vehicle
    """

    def __init__(self, scenario: Scenario, planning_problem: PlanningProblem,
                 spot_config: Union[SPOTConfiguration, None] = None,
                 # initial_scenario_time_step: int = 0,
                 debug_mode: Union[bool, None] = None):

        self._cn = __class__.__name__
        assert isinstance(scenario, Scenario), f'<{self._cn}>: Provided scenario is not valid!'
        assert isinstance(planning_problem, PlanningProblem), \
            f'<{self._cn}>: Provided planning_problem is not valid!'

        if spot_config is not None:
            assert isinstance(spot_config, SPOTConfiguration), f"<{self._cn}> not valid " \
                                                               f"SPOTConfiguration!"
        else:
            spot_config: SPOTConfiguration = SPOTConfiguration.get_default_configuration()

        # assert is_natural_number(initial_scenario_time_step), \
        #     f'<{self._cn}>: scenario_time_step has to be greater or equal to zero!'

        self._spot_scenario_id = 0
        self._scenario = scenario
        self._planning_problem = planning_problem

        self._scenario_registered = False

        self.spot_config = spot_config
        if debug_mode is not None and self.spot_config.debug_mode != debug_mode:
            LOGGER.info(f"<{self._cn}> debug_mode given in SPOTConfiguration is overwritten with "
                        f"{debug_mode}!")
            self.spot_config.debug_mode = debug_mode

        self._last_predicted_scenario_time_step = -1
        self._last_predicted_ego_state = None
        self._initial_field_of_view = np.empty([0, 2], float)

        self._last_occ_pred_result_by_obstacles_dict = {}
        self._occ_pred_result_by_scenario_time_step_dict = {}

        self._last_sbp_result_by_obstacles_dict = {}
        self._sbp_result_by_scenario_time_step_dict = {}

    def register_scenario(self, lanelet_network: Union[LaneletNetwork, None] = None,
                          obstacles: Union[List[Union[
                              Obstacle, StaticObstacle, DynamicObstacle, PhantomObstacle, EnvironmentObstacle]], None] = None,
                          planning_problem_list: Union[List[PlanningProblem], None] = None,
                          field_of_view: Union[np.ndarray, None] = None) -> None:
        """
        Registers the scenario with the given settings. Actually it does not have to be called
        explicitly hence the `do_occupancy_prediction()` function takes care of it implicitly.
        """

        if lanelet_network is None:
            lanelet_network = self._scenario.lanelet_network
        if obstacles is None:
            obstacles = self._scenario.obstacles
        if planning_problem_list is None:
            planning_problem_list = [self._planning_problem]
        if field_of_view is None:
            field_of_view = self._initial_field_of_view

        with CppStdOutDiscarder():
            res = pyspot.registerScenario(self._spot_scenario_id,
                                          lanelet_network,
                                          obstacles,
                                          planning_problem_list,
                                          field_of_view)

        if 0 != res:
            _fn = self.register_scenario.__name__
            raise SPOTException(f"<{self._cn}/{_fn}> could not register scenario with "
                                f"ID: {self._spot_scenario_id}")

        if self.spot_config.debug_mode:
            res = "success" if res == 0 else "failure"
            _fn = self.register_scenario.__name__
            LOGGER.info(f"<{self._cn}/{_fn}> scenario registered with status: {res}")

        self._scenario_registered = True

    def update_properties(self, update_dict: dict) -> None:
        """
        Update scenario properties
        :param update_dict: Updates the properties with this dictionary. (See `Scenario::updateProperties()`
            for details)
        """
        with CppStdOutDiscarder():
            res = pyspot.updateProperties(self._spot_scenario_id, update_dict)

        if 0 != res:
            _fn = self.update_properties.__name__
            LOGGER.warning(f"<{self._cn}/{_fn}> could not update the properties of "
                           f"scenario with ID: {self._spot_scenario_id}")

        if self.spot_config.debug_mode:
            res = "success" if res == 0 else "failure"
            _fn = self.update_properties.__name__
            LOGGER.info(f"<{self._cn}/{_fn}> Update Properties finished with status: {res}")

    @profile
    def re_register_scenario(self, scenario_time_step: int,
                             ego_state_in_scenario_time_step: Union[None, State] = None,
                             with_obstacles: Union[None, List[Obstacle]] = None) -> None:
        """
        Re-registers scenario with the given parameters.

        :param scenario_time_step: The time_step in the scenario where the obstacles states got from.
        :param ego_state_in_scenario_time_step: The state of the ego vehicle in this `scenario_time_step`.
        :param with_obstacles: If this parameter is set, then only uses the given list of obstacles for
            the prediction.
        :return:
        """
        # free up cpp allocated memory
        self.de_register_scenario()

        modified_scenario = scenario_with_spot_obstacles_at_time_step(self._scenario, scenario_time_step,
                                                                      custom_obstacles=with_obstacles)

        if ego_state_in_scenario_time_step is None:
            if self._last_predicted_ego_state is None:
                self._last_predicted_ego_state = self._planning_problem.initial_state
                modified_planning_problem = self._planning_problem
            else:
                modified_planning_problem = update_planning_problem(self._planning_problem,
                                                                    self._last_predicted_ego_state)
        else:
            modified_planning_problem = update_planning_problem(self._planning_problem,
                                                                ego_state_in_scenario_time_step)

        if self.spot_config.consider_occlusion:
            modified_field_of_view = compute_field_of_view(modified_scenario, modified_planning_problem,
                                                           self.spot_config.occlusion_config.sensor_range,
                                                           self.spot_config.occlusion_config.num_measurement_points)
        else:
            modified_field_of_view = None

        self.register_scenario(modified_scenario.lanelet_network,
                               modified_scenario.dynamic_obstacles,
                               [modified_planning_problem],
                               modified_field_of_view)

    @profile
    def do_occupancy_prediction(self, scenario_time_step: int = 0,
                                prediction_start_time_step: int = 0,
                                prediction_horizon: int = 8,
                                num_threads: int = 4,
                                ego_state_in_scenario_time_step: Union[None, State] = None,
                                update_dict: Union[None, dict] = None,
                                for_obstacles: Union[None, List[Obstacle]] = None,
                                auto_de_register_scenario: bool = True) -> Tuple[dict, int, dict, dict]:
        """
        Performs an occupancy prediction step for the scenario with the given parameters.

        :param scenario_time_step: The base time step of the scenario where the obstacle states are got from.
        :param prediction_start_time_step: The relative start time step of the prediction from the
            `scenario_time_step` parameter.
        :param prediction_horizon: The length of the prediction horizon in `time_step`'s. (The `dt`
            is got from the `scenario.dt` attribute.)
        :param num_threads: The number of threads used for the prediction.
        :param ego_state_in_scenario_time_step: The state of the ego vehicle in this time step.
        :param update_dict: The update properties for the scenario.
        :param for_obstacles: If this parameter is given, then the prediction will be only performed for
            the the list of the given obstacles.
        :param auto_de_register_scenario: After a prediction a scenario is de-registered automatically.
            (Typically either another `scenario_time_step` will be used next time or another scenario.)
        :return: A tuple in the form of:
            (prediction result by `obstacle_id`,
            the base `scenario_time_step`,
            occupancy polygon dictionary:
                {obstacle_id: {relative_time_step: [occupancy_polygon]}},
            velocity interval dictionary:
                {obstacle_id: {relative_time_step: (min_velocity, max_velocity)}}
            )

            Inside the result another dictionary can be found, where the `id` is the relative time step from
            the base `scenario_time_step`+1. So for example for the `id=2` belongs the prediction for
            relative time step 3 from the base `scenario_time_step`.

        """

        assert isinstance(prediction_start_time_step, int)
        assert isinstance(prediction_horizon, int) and prediction_horizon > 0

        # ================ check cpu threads ================ #
        num_threads = parse_num_threads(num_threads)

        # ================ re-register scenario if needed ================ #
        re_register_condition_1 = scenario_time_step != self._last_predicted_scenario_time_step
        re_register_condition_2 = ego_state_in_scenario_time_step is not None and \
                                  (self._last_predicted_ego_state is None or \
                                   ego_state_in_scenario_time_step != self._last_predicted_ego_state)
        re_register_and_manipulate_scenario = re_register_condition_1 or re_register_condition_2

        if re_register_and_manipulate_scenario or for_obstacles is not None:
            self.re_register_scenario(scenario_time_step,
                                      ego_state_in_scenario_time_step, with_obstacles=for_obstacles)

        # ================ update properties if needed ================ #

        if update_dict is not None:
            self.update_properties(update_dict)

        # ================ predict occupancies ================ #
        dt = self._scenario.dt
        start_time = prediction_start_time_step * dt
        end_time = start_time + prediction_horizon * dt

        if self.spot_config.debug_mode:
            _fn = self.do_occupancy_prediction.__name__
            LOGGER.info(
                f"<{self._cn}/{_fn}> calling SPOT prediction with {num_threads} "
                f"threads and for time step horizon: [{prediction_start_time_step},"
                f"{prediction_start_time_step + prediction_horizon}) with time step size of {dt} [s]. "
                f"The scenarios time step is set to {scenario_time_step}.")

        with CppStdOutDiscarder():
            res = pyspot.doOccupancyPrediction(self._spot_scenario_id,
                                               float(start_time), float(dt), float(end_time),
                                               num_threads)

        if self.spot_config.debug_mode:
            _fn = self.do_occupancy_prediction.__name__
            LOGGER.info(f"<{self._cn}/{_fn}> Number of predicted obstacles: {len(res)}")

        # ================ process result ================ #
        prediction_result_by_obstacle_dict = self.process_results(scenario_time_step,
                                                                  prediction_start_time_step, res)

        # occupancy_dict = {veh_id: pred_dict['occupancy_dict'] for veh_id, pred_dict in
        #                   prediction_result_by_obstacle_dict.items()}
        vel_interval_dict = {veh_id: pred_dict['velocity_interval_dict'] for veh_id, pred_dict in
                             prediction_result_by_obstacle_dict.items()}
        occ_poly_list_dict = {veh_id: pred_dict['occ_poly_list'] for veh_id, pred_dict in
                              prediction_result_by_obstacle_dict.items()}

        if auto_de_register_scenario:
            self.de_register_scenario()

        return prediction_result_by_obstacle_dict, scenario_time_step, occ_poly_list_dict, vel_interval_dict

    @profile
    def do_occupancy_prediction_fixed_M3(self, scenario_time_step: int = 0,
                                prediction_start_time_step: int = 0,
                                prediction_horizon: int = 8,
                                num_threads: int = 4,
                                ego_state_in_scenario_time_step: Union[None, State] = None,
                                update_dict: Union[None, dict] = None,
                                for_obstacles: Union[None, List[Obstacle]] = None,
                                auto_de_register_scenario: bool = True) -> Tuple[dict, int, dict, dict]:
        """
        Performs an occupancy prediction step for the scenario with the given parameters.

        :param scenario_time_step: The base time step of the scenario where the obstacle states are got from.
        :param prediction_start_time_step: The relative start time step of the prediction from the
            `scenario_time_step` parameter.
        :param prediction_horizon: The length of the prediction horizon in `time_step`'s. (The `dt`
            is got from the `scenario.dt` attribute.)
        :param num_threads: The number of threads used for the prediction.
        :param ego_state_in_scenario_time_step: The state of the ego vehicle in this time step.
        :param update_dict: The update properties for the scenario.
        :param for_obstacles: If this parameter is given, then the prediction will be only performed for
            the the list of the given obstacles.
        :param auto_de_register_scenario: After a prediction a scenario is de-registered automatically.
            (Typically either another `scenario_time_step` will be used next time or another scenario.)
        :return: A tuple in the form of:
            (prediction result by `obstacle_id`,
            the base `scenario_time_step`,
            occupancy polygon dictionary:
                {obstacle_id: {relative_time_step: [occupancy_polygon]}},
            velocity interval dictionary:
                {obstacle_id: {relative_time_step: (min_velocity, max_velocity)}}
            )

            Inside the result another dictionary can be found, where the `id` is the relative time step from
            the base `scenario_time_step`+1. So for example for the `id=2` belongs the prediction for
            relative time step 3 from the base `scenario_time_step`.

        """

        assert isinstance(prediction_start_time_step, int)
        assert isinstance(prediction_horizon, int) and prediction_horizon > 0

        # ================ check cpu threads ================ #
        num_threads = parse_num_threads(num_threads)

        # ================ re-register scenario if needed ================ #
        re_register_condition_1 = scenario_time_step != self._last_predicted_scenario_time_step
        re_register_condition_2 = ego_state_in_scenario_time_step is not None and \
                                  (self._last_predicted_ego_state is None or \
                                   ego_state_in_scenario_time_step != self._last_predicted_ego_state)
        re_register_and_manipulate_scenario = re_register_condition_1 or re_register_condition_2

        if re_register_and_manipulate_scenario or for_obstacles is not None:
            self.re_register_scenario(scenario_time_step,
                                      ego_state_in_scenario_time_step, with_obstacles=for_obstacles)

        # ================ update properties if needed ================ #
        if update_dict is not None:
            update_dict["Vehicle"][0].update({
                "compute_occ_m1": True,
                "compute_occ_m2": True,
                "compute_occ_m3": True, # for t<0.3s setting compute_occ_m3 to True will still not compute M3
            })
        else:
            update_dict = {
                "Vehicle": {
                    0: {
                        "compute_occ_m1": True,
                        "compute_occ_m2": True,
                        "compute_occ_m3": True,
                    }
                }
            }
        self.update_properties(update_dict)

        # ================ predict M1M2 occupancies ================ #
        dt = self._scenario.dt
        start_time = prediction_start_time_step * dt
        end_time = start_time + prediction_horizon * dt

        with CppStdOutDiscarder():
            res_M1M2 = pyspot.doOccupancyPrediction(self._spot_scenario_id, float(start_time), float(dt),
                                                    float(end_time), num_threads)

        self.re_register_scenario(scenario_time_step,
                                  ego_state_in_scenario_time_step, with_obstacles=for_obstacles)
        if update_dict is not None:
            update_dict["Vehicle"][0].update({
                "compute_occ_m1": False,
                "compute_occ_m2": False,
                "compute_occ_m3": True,
            })
        else:
            update_dict = {
                "Vehicle": {
                    0: {
                        "compute_occ_m1": False,
                        "compute_occ_m2": False,
                        "compute_occ_m3": True,
                    }
                }
            }
        self.update_properties(update_dict)

        # # ================ predict M3 occupancies ================ #
        # dt = self._scenario.dt
        # start_time = prediction_start_time_step * dt
        # end_time = start_time + prediction_horizon * dt

        # with CppStdOutDiscarder():
        res_M3 = pyspot.doOccupancyPrediction(self._spot_scenario_id, float(start_time), float(dt),
                                              float(end_time), num_threads)

        # ================ process result ================ #
        prediction_result_by_obstacle_dict = {}

        for obstacle_id_M1M2, list_occ_polygons_and_vel_intervals_M1M2 in res_M1M2:
            for obstacle_id_M3, list_occ_polygons_and_vel_intervals_M3 in res_M3:
                # struct_obstacle[0] := obstacle ID
                # struct_obstacle[1] := list of vertices of occupancy polygon
                if obstacle_id_M1M2 == obstacle_id_M3:
                    obstacle_id = obstacle_id_M1M2
                    prediction_result_by_obstacle_dict[obstacle_id_M1M2] = {
                        "velocity_interval_dict": {},
                        "occ_poly_list": {},
                    }

                    velocity_interval_dict_for_obstacle = prediction_result_by_obstacle_dict[obstacle_id][
                        "velocity_interval_dict"]
                    poly_list_dict_for_obstacle = prediction_result_by_obstacle_dict[obstacle_id]["occ_poly_list"]

                    for time_step_inc, (velocity_interval_lists_M1M2, occupancy_vertices_list_M1M2) in enumerate(
                            list_occ_polygons_and_vel_intervals_M1M2):
                        curr_pred_time_step = prediction_start_time_step + time_step_inc

                        if time_step_inc < len(list_occ_polygons_and_vel_intervals_M3):
                            velocity_interval_lists_M3, occupancy_vertices_list_M3 = \
                                list_occ_polygons_and_vel_intervals_M3[time_step_inc]
                        else:
                            # M3 not computed for obstacles that currently locate in front of the ego vehicle
                            velocity_interval_lists_M3, occupancy_vertices_list_M3 = [], []

                        # velocity_interval_lists = [[lane_id, min_vel, max_vel]]
                        merged_velocity_interval_lists = velocity_interval_lists_M1M2 + velocity_interval_lists_M3
                        velocity_interval_dict_for_obstacle[curr_pred_time_step] = \
                            (min(np.array(merged_velocity_interval_lists)[:, 1]),
                             max(np.array(merged_velocity_interval_lists)[:, 2]))

                        if len(occupancy_vertices_list_M1M2) > 0:
                            poly_list_M1M2 = get_polygons_from_spot_lane_occupancy_vertices_list(occupancy_vertices_list_M1M2)
                        else:
                            poly_list_M1M2 = []
                        if len(occupancy_vertices_list_M3) > 0:
                            poly_list_M3 = get_polygons_from_spot_lane_occupancy_vertices_list(occupancy_vertices_list_M3)
                        else:
                            poly_list_M3 = []

                        poly_list = []
                        for poly_M1M2 in poly_list_M1M2:
                            if len(poly_list_M3) == 0:
                                poly_list.append(poly_M1M2)
                            else:
                                for poly_M3 in poly_list_M3:
                                    poly_list.append(poly_M1M2.difference(poly_M3)) # M3 is actually M3 complement
                                    # poly_list.append(poly_M1M2.intersection(poly_M3))
                        poly_list_dict_for_obstacle[curr_pred_time_step] = poly_list

        self._occ_pred_result_by_scenario_time_step_dict[scenario_time_step] = \
            self._last_occ_pred_result_by_obstacles_dict = prediction_result_by_obstacle_dict

        vel_interval_dict = {veh_id: pred_dict['velocity_interval_dict'] for veh_id, pred_dict in
                             prediction_result_by_obstacle_dict.items()}
        occ_poly_list_dict = {veh_id: pred_dict['occ_poly_list'] for veh_id, pred_dict in
                              prediction_result_by_obstacle_dict.items()}

        if auto_de_register_scenario:
            self.de_register_scenario()

        return prediction_result_by_obstacle_dict, scenario_time_step, occ_poly_list_dict, vel_interval_dict

    # ================ other helper methods ================ #
    @profile
    def process_results(self, scenario_time_step, prediction_start_time_step, res) -> Dict[int, dict]:
        """
        Post-processes the do_occupancy_prediction() results. The

        :param scenario_time_step: The base time step of the scenario where the obstacle states are got from.
        :param prediction_start_time_step: The relative start time step of the prediction from the
            `scenario_time_step` parameter.
        :param res: result from SPOT pybind's `doOccupancyPrediction()` function.
        :return: A result dictionary by obstacle id.
        """

        prediction_result_by_obstacle_dict = {}

        for obstacle_id, list_occ_polygons_and_vel_intervals in res:
            # struct_obstacle[0] := obstacle ID
            # struct_obstacle[1] := list of vertices of occupancy polygon
            prediction_result_by_obstacle_dict[obstacle_id] = {
                # "occupancy_dict": {},
                "velocity_interval_dict": {},
                "occ_poly_list": {},
            }
            # occupancy_dict_for_obstacle = prediction_result_by_obstacle_dict[obstacle_id]["occupancy_dict"]
            velocity_interval_dict_for_obstacle = prediction_result_by_obstacle_dict[obstacle_id][
                "velocity_interval_dict"]
            poly_list_dict_for_obstacle = prediction_result_by_obstacle_dict[obstacle_id]["occ_poly_list"]

            for time_step_inc, (velocity_interval_lists, occupancy_vertices_list) in enumerate(
                    list_occ_polygons_and_vel_intervals):
                curr_pred_time_step = prediction_start_time_step + time_step_inc

                # velocity_interval_lists = [[lane_id, min_vel, max_vel]]
                min_velocities_in_lanes = np.array(velocity_interval_lists)[:, 1]
                max_velocities_in_lanes = np.array(velocity_interval_lists)[:, 2]

                velocity_interval = (min(min_velocities_in_lanes), max(max_velocities_in_lanes))
                velocity_interval_dict_for_obstacle[curr_pred_time_step] = velocity_interval

                if len(occupancy_vertices_list) > 0:
                    poly_list = get_polygons_from_spot_lane_occupancy_vertices_list(occupancy_vertices_list)

                    poly_list_dict_for_obstacle[curr_pred_time_step] = poly_list

                    # for poly in poly_list:
                    #     polly = np.array(poly.exterior.xy)
                    #     draw_object(crgs.Polygon(polly.T))

                    # # TODO do union operation in postprocessing
                    # # set increment to 1[cm]
                    # unary_polygon, iterations = get_unary_polygon(poly_list, increment=1e-2)
                    #
                    # if self.spot_config.debug_mode:
                    #     _fn = self.process_results.__name__
                    #     LOGGER.debug(f"<{self._cn}/{_fn}> timestep: {curr_pred_time_step}, "
                    #           f"unary polygon_iterations {iterations}")
                    #
                    # # CommonRoad Polygon can only be constructed from the boundary vertices
                    # exterior_vertices = np.array(unary_polygon.exterior.xy)
                    # unary_cr_polygon = crgs.Polygon(exterior_vertices.T)
                    #
                    # occupancy_dict_for_obstacle[curr_pred_time_step] = Occupancy(curr_pred_time_step,
                    #                                                              unary_cr_polygon)
                    # draw_object(occupancy_dict_for_obstacle[curr_pred_time_step])
                    # plt.show(block=False)
                elif self.spot_config.debug_mode:
                    _fn = self.process_results.__name__
                    LOGGER.debug(f"<{self._cn}/{_fn}> NO occupancy vertices for obstacle ID {obstacle_id} at "
                                 f"time step: {curr_pred_time_step}")

        self._last_occ_pred_result_by_obstacles_dict = prediction_result_by_obstacle_dict
        self._occ_pred_result_by_scenario_time_step_dict[
            scenario_time_step] = prediction_result_by_obstacle_dict

        return prediction_result_by_obstacle_dict

    @profile
    def create_occupancy_from_occ_poly_list_dict(self,
                                                 occ_poly_list_dict,
                                                 increment=1e-3) -> Dict[int, Occupancy]:
        """
        Creates a unified occupancy from the list of occupancy polygons by taking the unary union of the
        polygons. If the unary union of the polygons is not a single polygon, then the size of the polygons
        are incremented with the parameter `increment` until the unary union operation results in a single
        polygon.

        Remark:
        In the ISS repo was a previous implementation, which used `ShapeGroup` for the occupancy and stored
        multiple polygons in the occupancy.

        :param occ_poly_list_dict: Dictionary in the form of: {time_step: [occupancy_polygon]}
        :param increment: The size increment factor. (Default: 1[mm])
        :return: Returns a dictionary in the form of: {time_step: Occupancy}
        """
        occ_dict = {}
        # from shapely.geometry.collection import GeometryCollection
        for time_step, poly_list in occ_poly_list_dict.items():
            valid_poly_list = []
            for poly in poly_list:
                if poly.area > 1e-2:
                    valid_poly_list.append(poly)
            if len(valid_poly_list) == 0:
                continue
            # set increment to 1[cm]
            unary_polygon, iterations = get_unary_polygon(valid_poly_list, increment=increment)
            # try:
            #     unary_polygon, iterations = get_unary_polygon(valid_poly_list, increment=increment)
            # except:
            #     import matplotlib.pyplot as plt
            #     import geopandas as gpd
            #     plt.figure()
            #     for poly in valid_poly_list:
            #         p = gpd.GeoSeries(poly)
            #         p.plot()
            #     plt.show()

            if self.spot_config.debug_mode:
                _fn = self.create_occupancy_from_occ_poly_list_dict.__name__
                LOGGER.debug(f"<{self._cn}/{_fn}> timestep: {time_step}, "
                             f"unary polygon_iterations {iterations}")

            # CommonRoad Polygon can only be constructed from the boundary vertices
            exterior_vertices = np.array(unary_polygon.exterior.xy)
            unary_cr_polygon = crgs.Polygon(exterior_vertices.T)

            occ_dict[time_step] = Occupancy(time_step, unary_cr_polygon)

        return occ_dict

    @profile
    def postprocess_results(self, scenario_time_step: int,
                            prediction_result_by_obstacle_dict: Union[Dict[int, dict], None] = None,
                            increment=1e-3) -> Dict[int, Obstacle]:
        """
        Postprocess the results, by creating one simple occupancy from the list of polygons by taking the
        union of them. The function also updates the private `_scenario` attribute, and adds the newly
        created phantom obstacles to that - if they are created.

        :param scenario_time_step: The base time step of the scenario where the obstacle states are got from.
        :param prediction_result_by_obstacle_dict: A dictionary of the processed SPOT prediction result.
        :param increment: The size increment factor for increasing the polygons. (Default: 1[mm])
        :return: A dictionary of modified obstacles, where the prediction is the set based prediction.
        """

        assert isinstance(scenario_time_step, int) and scenario_time_step >= 0

        # use previous prediction result if parameter prediction_result_by_obstacle_dict is not available
        if prediction_result_by_obstacle_dict is None:
            try:
                prediction_result_by_obstacle_dict = self._occ_pred_result_by_scenario_time_step_dict[
                    scenario_time_step]
            except KeyError:
                _fn = self.postprocess_results.__name__
                assert self._last_occ_pred_result_by_obstacles_dict is not None, \
                    f"<{self._cn}/{_fn}> please do prediction first!"
                prediction_result_by_obstacle_dict = self._last_occ_pred_result_by_obstacles_dict

        # getting a deepcopy of the obstacles from the scenario which exists in the result dictionary
        # shift the original scenario to the scenario_time_step to get the right initial states for
        # the obstacles
        modified_scenario = extract_obstacles_from_time_step(self._scenario, scenario_time_step)
        sbp_obstacles_dict = {obs.obstacle_id: copy.deepcopy(obs) for obs in modified_scenario.obstacles
                              if obs.obstacle_id in prediction_result_by_obstacle_dict.keys()}

        for obstacle_id, occ_and_vel_int_dict in prediction_result_by_obstacle_dict.items():

            occ_poly_list_dict = occ_and_vel_int_dict["occ_poly_list"]

            prediction_result_by_obstacle_dict[obstacle_id]["occupancy_dict"] \
                = self.create_occupancy_from_occ_poly_list_dict(occ_poly_list_dict, increment=increment)
            if len(occ_poly_list_dict) == 0:
                continue
            initial_time_step = min(occ_poly_list_dict.keys())
            occupancy_set = [Occupancy(shape=occ.shape, time_step=occ.time_step+scenario_time_step) for occ in occ_and_vel_int_dict["occupancy_dict"].values()]
            set_based_prediction = SetBasedPrediction(initial_time_step+scenario_time_step, occupancy_set)
            try:
                sbp_obstacles_dict[obstacle_id].prediction = set_based_prediction
            except KeyError:
                # if the key is not exists then it is a phantom obstacle created by spot
                # so create one and add to the scenario
                # same phantom obstacle in different time_step has to get a different obstacle_id in
                # the scenario because one phantom obstacle can only store one set-based-prediction
                # which belongs to one time step
                new_obs_id = self._scenario.generate_object_id()
                while new_obs_id == obstacle_id:
                    new_obs_id = self._scenario.generate_object_id()

                new_phantom_obs = PhantomObstacle(new_obs_id, set_based_prediction)
                self._scenario.add_objects(new_phantom_obs)
                sbp_obstacles_dict[new_obs_id] = copy.deepcopy(new_phantom_obs)

        # caches the results
        self._last_sbp_result_by_obstacles_dict = sbp_obstacles_dict
        self._sbp_result_by_scenario_time_step_dict[scenario_time_step] = sbp_obstacles_dict

        return sbp_obstacles_dict

    def update_scenario_with_results(self, set_based_prediction_obstacles_dict: Dict[int, Obstacle],
                                     scenario_to_update: Union[Scenario, None] = None) -> Scenario:
        """
        Returns an updated scenario where the obstacles' predictions are updated with the set based
        predictions. (In case of dynamic obstacles, the trajectory predictions will be replaced with set
        based predictions.)
        :param set_based_prediction_obstacles_dict: Set based predictions dictionary by obstacle id.
        :param scenario_to_update: The scenario to be updated. If none, then the private `_scenario`
        attribute is deep-copied and updated.
        :return: The updated scenario.
        """
        if scenario_to_update is None:
            scenario_to_update = copy.deepcopy(self._scenario)

        sbp_obs_ids = set_based_prediction_obstacles_dict.keys()

        for obs in scenario_to_update.obstacles:
            obs_id = obs.obstacle_id
            if obs_id in sbp_obs_ids:
                obs.prediction = set_based_prediction_obstacles_dict[obs_id].prediction

        return scenario_to_update

    def write_scenario_to_xml(self) -> None:
        """
        Saves the scenario into an XML file. See further documentation in the function:
        `Spot::writeScenarioToXML(const int &ScenarioID, const std::string &FileName)`.
        :return:
        """
        # this function does not make much sense if the SPOT can only predict for the 0th timestep,
        # it will save the modified scenario, which was registered

        with CppStdOutDiscarder():
            res = pyspot.writeScenarioToXML(self._spot_scenario_id, str(self._scenario.scenario_id))

        if 0 != res:
            _fn = self.write_scenario_to_xml.__name__
            LOGGER.warning(f"<{self._cn}/{_fn}> writing SPOT Sceanrio to XML failed!")

        if self.spot_config.debug_mode:
            res = "success" if res == 0 else "failure"
            _fn = self.write_scenario_to_xml.__name__
            LOGGER.info(f"<{self._cn}/{_fn}> writing SPOT Scenario to XML finished with "
                        f"status: {res}")

    def de_register_scenario(self) -> None:
        """
        De-registers the scenario from the SPOT, and frees up the memory.
        :return:
        """

        _fn = self.de_register_scenario.__name__

        if self._scenario_registered:
            with CppStdOutDiscarder():
                res = pyspot.removeScenario(self._spot_scenario_id)

            if res == 0:
                self._scenario_registered = False

            if self.spot_config.debug_mode:
                res = "success" if res == 0 else "failure"
                LOGGER.info(f"<{self._cn}/{_fn}> Remove Spot Scenario finished with "
                            f"status: {res}")
        else:
            if self.spot_config.debug_mode:
                LOGGER.debug(f"<{self._cn}/{_fn}> scenario can not be de-registered because it was not "
                             f"registered at all!")

    def plot_scenario_and_prediction_at_time_step(self, renderer: MPRenderer, scenario_time_step: int = 0,
                                                  sbp_dict_at_time_step: Union[dict, None] = None,
                                                  field_of_view=None) -> None:
        """
        Plots the scenario and the prediction at the given time step.
        :param renderer: MPRenderer
        :param scenario_time_step: The time step to plot.
        :param sbp_dict_at_time_step: The set based prediction dictionary at that time step.
        :param field_of_view: (Optional) Field of view array.
        :return:
        """
        _fn = self.plot_scenario_and_prediction_at_time_step.__name__
        assert is_natural_number(scenario_time_step), f"<{self._cn}/{_fn}> " \
                                                      f"scenario_time_step has to be greater or equal " \
                                                      f"zero!"

        self._scenario.draw(renderer, draw_params={'time_begin': scenario_time_step})
        self._planning_problem.draw(renderer)
        if field_of_view is not None:
            x, y = field_of_view.T
            plt.plot(x, y, 'r', zorder=40)

        # TODO because here plotting happens without draw_params, that is why it works, but otherwise the
        #  original time step values should be shifted back
        for sbp_obs in sbp_dict_at_time_step.values():
            sbp_obs.draw(renderer)
        plt.gca().set_aspect('equal')
        plt.tight_layout()
        plt.autoscale()

    def set_logging_mode(self, print_debugging_information: bool = False) -> None:
        """
        Enables or desables logging in the C++ code.
        :param print_debugging_information: bool parameter to enable/disable logging.
        :return:
        """
        logging_mode = 1 if print_debugging_information else 0
        with CppStdOutDiscarder():
            pyspot.setLoggingMode(logging_mode)

        if self.spot_config.debug_mode:
            _fn = self.set_logging_mode.__name__
            LOGGER.info(f"<{self._cn}/{_fn}> SPOT Logging Mode set to: {logging_mode}")
