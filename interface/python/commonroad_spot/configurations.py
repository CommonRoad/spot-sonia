__author__ = "Daniel Tar"
__copyright__ = ""
__credits__ = [""]
__version__ = "0.0.1"
__maintainer__ = "TODO"
__email__ = "TODO"
__status__ = "Development"

from typing import Union

from commonroad_spot.util import parse_num_threads
from omegaconf import ListConfig, DictConfig
from omegaconf import OmegaConf


class OcclusionConfig:
    def __init__(self, consider_occlusion: bool, occlusion_settings: dict):
        self.consider_occlusion = consider_occlusion
        self.sensor_range = occlusion_settings["sensor_range"]
        self.num_measurement_points = occlusion_settings["num_measurement_points"]


class SPOTConfiguration:
    def __init__(self, config: Union[ListConfig, DictConfig]):
        config_relevant = config.config_spot

        self.prediction_start_time_step = config_relevant.prediction_start_time_step
        self.prediction_horizon = config_relevant.prediction_horizon

        self.iss_horizon = config_relevant.iss_horizon
        self.time_steps_computation_extra = config_relevant.time_steps_computation_extra

        self.compute_assumption_m1 = config_relevant.compute_assumption_m1
        self.compute_assumption_m2 = config_relevant.compute_assumption_m2
        self.compute_assumption_m3 = config_relevant.compute_assumption_m3
        self.compute_only_in_lane = config_relevant.only_in_lane

        self.num_threads = parse_num_threads(config_relevant.num_threads)

        self.consider_occlusion = config_relevant.consider_occlusion
        self.occlusion_config = OcclusionConfig(self.consider_occlusion, config_relevant.occlusion_settings)

        self.update_obstacle_parameters = config_relevant.update_obstacle_parameters

        self.debug_mode = config_relevant.debug_mode

        self.print_operation_status = config_relevant.print_operation_status
        self.print_predicted_velocity_intervals = config_relevant.print_predicted_velocity_intervals

    @staticmethod
    def create_default_config_dict() -> dict:
        default_config_dict = {
            "config_spot": {
                'prediction_start_time_step': 0,
                'prediction_horizon': 8,

                'iss_horizon': 1,
                'time_steps_computation_extra': 9,

                'compute_assumption_m1': True,
                'compute_assumption_m2': True,
                'compute_assumption_m3': True,
                'only_in_lane': True,

                'num_threads': 8,

                'consider_occlusion': False,

                'occlusion_settings': {
                    'sensor_range': 75,
                    'num_measurement_points': 360,
                },

                'update_obstacle_parameters': False,

                'debug_mode': True,

                'print_operation_status': False,
                'print_predicted_velocity_intervals': False,
            }
        }

        return default_config_dict

    @classmethod
    def get_default_configuration(cls) -> 'SPOTConfiguration':
        cfg = OmegaConf.create(SPOTConfiguration.create_default_config_dict())
        return cls(cfg)
