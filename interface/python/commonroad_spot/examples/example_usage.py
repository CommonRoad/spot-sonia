__author__ = "Daniel Tar"
__copyright__ = ""
__credits__ = [""]
__version__ = "0.0.1"
__maintainer__ = "TODO"
__email__ = "TODO"
__status__ = "Development"

import itertools
import logging
import random

import matplotlib
import matplotlib.pyplot as plt

from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_spot.util import compute_field_of_view, \
    scenario_time_step_shift_to_zero, compute_filed_of_view_in_state_at_time_step
from commonroad_spot.spot_interface import SPOTInterface

from commonroad.visualization.mp_renderer import MPRenderer

LOGGER = logging.getLogger("commonroad_spot.examples.example_usage")

# scenario_name = 'DEU_Ffb-2_2_T-1'
# scenario_name = 'USA_US101-3_5_T-1'
# scenario_name = 'RUS_Bicycle-4_1_T-1'
scenario_name = 'DEU_LocationALower-48_26_T-1'
scenario_path = 'unitTests/unittest_data/'

from_time_step_shift_val = 15
prediction_start_time_step = 0
prediction_horizon = 15
num_threads = 8

log_and_print_debbuging_information = False  # whether you want SPOT to print the debug logs
update_obstacle_parameters = True  # whether you want to modify the default prediction parameters
consider_occlusion = False  # whether you want SPOT to create phantom obstacles

print_results = True  # whether you want SPOT to print the prediction results
write_output_to_xml = True  # whether you want SPOT to create an xml file in ./results


def main():
    # --------------------------- Open CommonRoad (cr) scenario --------------------------- #
    cr_scenario, cr_planning_problem_set = CommonRoadFileReader(
        scenario_path + scenario_name + '.xml').open()
    cr_planning_problem = list(cr_planning_problem_set.planning_problem_dict.values())[0]

    # --------------------------- Create SPOT-Interface --------------------------- #
    # create interface from scenario, planning problem and optionally spot config
    spot_interface = SPOTInterface(cr_scenario, cr_planning_problem,
                                   # initial_scenario_time_step=-1,
                                   debug_mode=log_and_print_debbuging_information)

    # --------------------------- (Opt.) create FOV of the ego vehicle --------------------------- #
    # sensor_area is (currently) circle with radius of sensor_range and discretization with
    # num_measurement_points
    if consider_occlusion:
        # field_of_view = compute_field_of_view(cr_scenario, cr_planning_problem, sensor_range=75,
        #                                       num_measurement_points=360)
        field_of_view = compute_filed_of_view_in_state_at_time_step(cr_scenario,
                                                                    cr_planning_problem.initial_state,
                                                                    from_time_step_shift_val,
                                                                    sensor_range=75,
                                                                    num_measurement_points=360)

    else:
        field_of_view = None

    # --------------------------- Register scenario --------------------------- #
    spot_interface.register_scenario(field_of_view=field_of_view)

    # --------------------------- Update parameters --------------------------- #
    if update_obstacle_parameters:
        # Play around a bit with these params and see what happens..
        # (see Scenario::updateProperties() for details)
        update_dict = {
            "Vehicle": {
                0: {  # 0 means that all vehicles will be changed
                    "a_max": 6.0,
                    "v_max": 20.0,
                    "compute_occ_m1": True,
                    "compute_occ_m2": True,
                    "compute_occ_m3": True,
                    "onlyInLane": True
                }
            },
            "EgoVehicle": {
                0: {  # ID is ignored for ego vehicle (which is created based on cr_planning problem)
                    "a_max": 1.0,
                    "length": 5.0,
                    "width": 2.0
                }
            }
        }
        spot_interface.update_properties(update_dict)
    else:
        update_dict = None

    # --------------------------- (Optionally) switch on debug mode --------------------------- #
    # default is false (unless compile configuration is DEBUG)
    spot_interface.set_logging_mode(log_and_print_debbuging_information)

    # --------------------------- Predict Occupancies --------------------------- #
    # prediction_dict, scenario_time_step, occ_poly_list_dict, vel_interval_dict = \
    #     spot_interface.do_occupancy_prediction(
    #         scenario_time_step=from_time_step_shift_val,
    #         prediction_start_time_step=prediction_start_time_step,
    #         prediction_horizon=prediction_horizon,
    #         num_threads=num_threads,
    #         update_dict=update_dict)

    predict_only_for_obstacles = random.sample(cr_scenario.obstacles,
                                               random.randint(1, len(cr_scenario.obstacles)))
    predict_only_for_obstacles = None

    prediction_dict, scenario_time_step, occ_poly_list_dict, vel_interval_dict = \
        spot_interface.do_occupancy_prediction(
            scenario_time_step=from_time_step_shift_val,
            prediction_start_time_step=prediction_start_time_step,
            prediction_horizon=prediction_horizon,
            num_threads=num_threads,
            update_dict=update_dict,
            for_obstacles=predict_only_for_obstacles)

    if print_results:
        LOGGER.debug(f"Occupancy prediction result for scenario time step"
                     f" {scenario_time_step}:\n{prediction_dict}")

    # --------------------------- Postprocess Results --------------------------- #
    set_based_prediction_dict = spot_interface.postprocess_results(scenario_time_step,
                                                                   prediction_dict,
                                                                   increment=1e-2)
    if print_results:
        LOGGER.debug(f"Set-Based-Prediction result for scenario time step"
                     f" {scenario_time_step}:\n{set_based_prediction_dict}")
    # --------------------------- Write and display result --------------------------- #
    if write_output_to_xml:
        spot_interface.write_scenario_to_xml()

    # for plotting we have to update the original scenario or just plot the set-based-predictions
    #   it is not updated as default, because doing so removes the trajectory prediction from the
    #   scenario

    # version 1 - update scenario
    # updated_scenario = spot_interface.update_scenario_with_results(set_based_prediction_dict)
    #
    # plt.clf()
    # plt.cla()
    # plt.close()
    # fig, ax = plt.subplots(1)
    # draw_object(updated_scenario)
    # draw_object(cr_planning_problem)
    # if consider_occlusion:
    #     x, y = field_of_view.T
    #     plt.plot(x, y, 'r', zorder=40)
    # ax.autoscale_view()
    # # plt.axis('off')
    # plt.gca().set_aspect('equal')
    # plt.tight_layout()
    # plt.autoscale()
    # plt.show()

    # version 2 - plot results onto the scenario
    renderer = MPRenderer()
    spot_interface.plot_scenario_and_prediction_at_time_step(renderer, scenario_time_step,
                                                             set_based_prediction_dict,
                                                             field_of_view)
    renderer.render()
    plt.show()
    # --------------------------- Remove Cpp Scenario --------------------------- #
    spot_interface.de_register_scenario()


if __name__ == "__main__":
    # try:
    #     matplotlib.use('Qt5Agg')
    # except ImportError:
    #     matplotlib.use('TkAgg')
    main()
