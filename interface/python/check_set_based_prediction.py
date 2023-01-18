"""Sanity check if real occupancies are enclosed by predicted occupancies"""
import os
import copy
import glob
import datetime
import pickle
import multiprocessing
from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_spot.spot_interface import SPOTInterface
from commonroad_spot.configurations import SPOTConfiguration
from omegaconf import OmegaConf

from commonroad.visualization.mp_renderer import MPRenderer
from commonroad.visualization.draw_params import MPDrawParams, OccupancyParams
from commonroad_iss.data_structure.commonroad_iss_configurations import VehicleConfiguration


def create_spot_interface(scenario, planning_problem, spot_config):

    spot_interface = SPOTInterface(scenario, planning_problem, spot_config=spot_config)

    return spot_interface


def compute_spot_prediction(spot_interface, vehicle_config, spot_config, ego_state, obstacles=None):

    update_dict = {
        "Vehicle": {
            0: {  # 0 means that all obstacles will be changed
                "a_max": float(vehicle_config.other.a_max),
                "v_max": float(vehicle_config.other.v_lon_max),
                "compute_occ_m1": spot_config.compute_assumption_m1,
                "compute_occ_m2": spot_config.compute_assumption_m2,
                "compute_occ_m3": False, # spot_config.compute_assumption_m3,
                "onlyInLane": spot_config.compute_only_in_lane,
            }
        },
        "EgoVehicle": {
            0: {  # ID is ignored for ego vehicle
                "a_max": float(vehicle_config.ego.a_max),
                "length": float(vehicle_config.ego.length),
                "width": float(vehicle_config.ego.width),
            }
        }
    }

    prediction_dict_by_obstacle_id, _, _, _ = spot_interface.do_occupancy_prediction(
        scenario_time_step=ego_state.time_step,
        prediction_start_time_step=0, # relative
        prediction_horizon=51, # 2s
        num_threads=8,
        ego_state_in_scenario_time_step=ego_state,
        update_dict=update_dict,
        for_obstacles=obstacles
    )

    return spot_interface.postprocess_results(
        ego_state.time_step, prediction_dict_by_obstacle_id, increment=1e-2
    )


def check_result(set_based_prediction_dict, scenario, visualization=False):
    enclose_result = {}
    benchmark_id = str(scenario.scenario_id)
    for obstacle_id, predicted_obstacle in set_based_prediction_dict.items():
        enclose_result[obstacle_id] = {}
        real_obstacle = scenario.obstacle_by_id(obstacle_id)
        current_time_step = predicted_obstacle.initial_state.time_step

        if current_time_step == 50 and obstacle_id == 14:
            bla = 1

        for predicted_occupancy in predicted_obstacle.prediction.occupancy_set:
            time_step = predicted_occupancy.time_step
            predicted_shape = predicted_occupancy.shape.shapely_object
            real_shape = real_obstacle.occupancy_at_time(time_step)

            if real_shape is not None:
                if visualization and obstacle_id == 14:
                    os.makedirs(benchmark_id, exist_ok=True)
                    draw_params = MPDrawParams()
                    draw_params.dynamic_obstacle.show_label = True
                    draw_params.time_begin = current_time_step
                    draw_params.time_end = current_time_step

                    real_occupancy_params = OccupancyParams()
                    real_occupancy_params.shape.facecolor = "black"
                    real_occupancy_params.shape.opacity = 0.3
                    real_occupancy_params.shape.zorder = 50

                    pred_occupancy_params = OccupancyParams()
                    pred_occupancy_params.shape.facecolor = "#d95558"
                    pred_occupancy_params.shape.opacity = 0.3
                    pred_occupancy_params.shape.zorder = 30

                    # visualize
                    rnd = MPRenderer(figsize=(20, 5))
                    scenario.lanelet_network.draw(rnd, draw_params=draw_params)
                    real_obstacle.draw(rnd, draw_params=draw_params)
                    real_shape.draw(rnd, draw_params=real_occupancy_params)
                    predicted_occupancy.draw(rnd, draw_params=pred_occupancy_params)
                    rnd.render(filename=f"{benchmark_id}/{benchmark_id}_ts_"
                                        f"{current_time_step}_obs_{obstacle_id}_pred_ts_{time_step}.svg")

                enclosement = predicted_shape.convex_hull.buffer(0.01).contains(real_shape.shape.shapely_object)
                if not enclosement:
                    # current lane
                    future_lane_ids = real_obstacle.prediction.shape_lanelet_assignment[time_step]
                    current_lane_ids = real_obstacle.prediction.shape_lanelet_assignment[current_time_step]
                    if not future_lane_ids.issubset(current_lane_ids):
                        enclose_result[obstacle_id][time_step] = True # vehicle goes out of current lane
                    else:
                        enclose_result[obstacle_id][time_step] = False
            else:
                enclose_result[obstacle_id][time_step] = True
    return enclose_result


def main(file_path, config_path, num_processes):
    fns = sorted(glob.glob(os.path.join(file_path, "*.xml")))
    spot_config_path = os.path.join(config_path, "spot.yaml")
    vehicle_config_path = os.path.join(config_path, "vehicle.yaml")

    config = OmegaConf.create()
    config["spot"] = OmegaConf.load(spot_config_path)
    config["vehicle"] = OmegaConf.load(vehicle_config_path)
    spot_config = SPOTConfiguration(config)
    vehicle_config = VehicleConfiguration(config)
    
    # spot prediction ofr all vehicles
    if num_processes > 1:
        with multiprocessing.Pool(processes=num_processes) as pool:
            results = pool.starmap(
                check_for_scenario,
                [
                    (scenario_path, spot_config, vehicle_config) for scenario_path in fns
                ]
            )
    else:
        results = []
        for scenario_path in fns:
            results.append(check_for_scenario(scenario_path, spot_config, vehicle_config))

    merged_result = {}
    for result in results:
        merged_result.update(result)

    with open(f"spot_check_result_{datetime.datetime.now()}.pickle", "wb") as f:
        pickle.dump(merged_result, f)


def check_for_scenario(scenario_path, spot_config, vehicle_config):

    scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open(lanelet_assignment=True)
    planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
    episode_length = max(s.time_step.end for s in planning_problem.goal.state_list)

    spot_interface = create_spot_interface(scenario, planning_problem, spot_config)

    benchmark_id = str(scenario.scenario_id)
    print(f"Checking for scenario {benchmark_id}")
    enclose_result = {benchmark_id: {}}

    for time_step in range(0, episode_length, 10):
        ego_state = copy.deepcopy(planning_problem.initial_state)
        ego_state.time_step = time_step
        try:
            set_based_prediction_dict = compute_spot_prediction(spot_interface, vehicle_config, spot_config, ego_state)
            enclose_result[benchmark_id][time_step] = check_result(set_based_prediction_dict, scenario, visualization=False)
        except Exception as e:
            enclose_result[benchmark_id][time_step] = e

    print(f"Scenario {benchmark_id} finished")
    return enclose_result


def visualize_wrong_predictions(scenario_path, spot_config, vehicle_config, wrong_scenario_result):

    scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open(lanelet_assignment=True)
    planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
    spot_interface = create_spot_interface(scenario, planning_problem, spot_config)

    benchmark_id = str(scenario.scenario_id)

    draw_params = MPDrawParams()
    draw_params.dynamic_obstacle.show_label = True

    real_occupancy_params = OccupancyParams()
    real_occupancy_params.shape.facecolor = "black"
    real_occupancy_params.shape.opacity = 0.3
    real_occupancy_params.shape.zorder = 50

    pred_occupancy_params = OccupancyParams()
    pred_occupancy_params.shape.facecolor = "#d95558"
    pred_occupancy_params.shape.opacity = 0.3
    pred_occupancy_params.shape.zorder = 30

    for time_step, wrong_ts_result in wrong_scenario_result.items():
        draw_params.time_begin = time_step
        draw_params.time_end = time_step

        ego_state = copy.deepcopy(planning_problem.initial_state)
        ego_state.time_step = time_step
        wrong_obstacles = {}
        for obs_id, wrong_obs_result in wrong_ts_result.items():
            if len(wrong_obs_result) > 0:
                # obstacle = scenario.obstacle_by_id(obs_id)
                wrong_obstacles[obs_id] = [ts for ts, res in wrong_obs_result.items() if not res]
        if len(wrong_obstacles) > 0:
            os.makedirs(benchmark_id, exist_ok=True)
            obstacles = [scenario.obstacle_by_id(obs_id) for obs_id in wrong_obstacles.keys()]
            wrong_prediction = compute_spot_prediction(
                spot_interface, vehicle_config, spot_config, ego_state, obstacles=obstacles)

            for obs_id, wrong_ts in wrong_obstacles.items():
                obs = scenario.obstacle_by_id(obs_id)
                for ts in wrong_ts:
                    real_occ = obs.occupancy_at_time(ts)
                    pred_occ = wrong_prediction[obs_id].occupancy_at_time(ts)
                    # tmp = pred_occ.shape.shapely_object.contains(real_occ.shape.shapely_object)
                    # tmp2 = pred_occ.shape.shapely_object.convex_hull.contains(real_occ.shape.shapely_object)
                    # tmp3 = pred_occ.shape.shapely_object.convex_hull.buffer(0.01).contains(real_occ.shape.shapely_object)
                    # # import matplotlib.pyplot as plt
                    # # plt.figure()
                    # # plt.plot(pred_occ.shape.vertices[:, 0], pred_occ.shape.vertices[:, 1], "x")
                    # # plt.show()
                    # #
                    # # plt.figure()
                    # # shape = pred_occ.shape.shapely_object.convex_hull
                    # # plt.plot(shape.exterior.xy[0], shape.exterior.xy[1], "x")
                    # # plt.show()

                    # visualize
                    rnd = MPRenderer(figsize=(20, 5))
                    scenario.lanelet_network.draw(rnd, draw_params=draw_params)
                    obs.draw(rnd, draw_params=draw_params)
                    real_occ.draw(rnd, draw_params=real_occupancy_params)
                    pred_occ.draw(rnd, draw_params=pred_occupancy_params)
                    rnd.render(filename=f"{benchmark_id}/{benchmark_id}_ts_{time_step}_obs_{obs_id}_pred_ts_{ts}.svg")


if __name__ == "__main__":
    import sys
    import numpy as np
    try:
        file_path = sys.argv[1]
        config_path = sys.argv[2]
        num_processes = int(sys.argv[3])
    except:
        file_path = "/home/xiao/projects/tmp/safe-rl-iss/safe_rl_iss/output/scenarios/parameterization"
        config_path = "/home/xiao/projects/tmp/safe-rl-iss/safe_rl_iss/configurations/defaults"
        num_processes = 1

    main(file_path, config_path, num_processes)

    # with open("spot_check_result_discard_lane_change.pickle", "rb") as f:
    #     data = pickle.load(f)
    #
    # num_scenario, num_error = 0, 0
    # wrong_prediction_results = {}
    # wrong_scenario = 0
    # for scenario_id, scenario_result in data.items():
    #     wrong_scenario_result = {}
    #     scenario_is_wrong = False
    #     for time_step, ts_result in scenario_result.items():
    #         wrong_scenario_result[time_step] = {}
    #         for obstacle_id, obs_result in ts_result.items():
    #             num_scenario += 1
    #             wrong_scenario_result[time_step][obstacle_id] = {}
    #             if not np.all(np.array(list(obs_result.values()))):
    #                 num_error += 1
    #                 scenario_is_wrong = True
    #                 wrong_scenario_result[time_step][obstacle_id] = obs_result
    #                 # print(f"scenario {scenario_id} time_step {time_step}, obstacle {obstacle_id}")
    #     wrong_scenario += int(scenario_is_wrong)
    #     if scenario_is_wrong:
    #         wrong_prediction_results[scenario_id] = wrong_scenario_result
    #
    # print(f"Num wrong scenarios {wrong_scenario}, Error predictions {num_error}/{num_scenario}, {num_error/num_scenario*100}%")
    #
    # # with open(f"wrong_prediction_result_{datetime.datetime.now()}.pickle", "wb") as f:
    # with open(f"wrong_prediction_result_discard_lane_change.pickle", "wb") as f:
    #     pickle.dump(wrong_prediction_results, f)

    # with open(f"wrong_prediction_result_discard_lane_change.pickle", "rb") as f:
    #     wrong_prediction_results = pickle.load(f)
    #
    # spot_config_path = os.path.join(config_path, "spot.yaml")
    # vehicle_config_path = os.path.join(config_path, "vehicle.yaml")
    #
    # config = OmegaConf.create()
    # config["spot"] = OmegaConf.load(spot_config_path)
    # config["vehicle"] = OmegaConf.load(vehicle_config_path)
    # spot_config = SPOTConfiguration(config)
    # vehicle_config = VehicleConfiguration(config)
    #
    # """
    # for scenario_id, wrong_scenario_result in wrong_prediction_results.items():
    #     scenario_path = os.path.join(file_path, f"{scenario_id}.xml")
    #     visualize_wrong_predictions(scenario_path, spot_config, vehicle_config, wrong_scenario_result)
    # """
    #
    # # spot prediction ofr all vehicles
    # with multiprocessing.Pool(processes=num_processes) as pool:
    #     results = pool.starmap(
    #         visualize_wrong_predictions,
    #         [
    #             (os.path.join(file_path, f"{scenario_id}.xml"), spot_config, vehicle_config, wrong_scenario_result)
    #             for scenario_id, wrong_scenario_result in wrong_prediction_results.items()
    #         ]
    #     )

