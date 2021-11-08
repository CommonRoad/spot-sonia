import os
import warnings
import yaml
import logging
import logging.config

# TODO: filter only matplotlib user warnings
warnings.filterwarnings("ignore", category=UserWarning)
# warnings.filterwarnings("ignore", category=UserWarning, module='matplotlib')

# create ISS default logger
logger_conf_file = os.path.join(os.path.dirname(__file__), 'logger_conf.yaml')
with open(logger_conf_file, "rt") as fin:
    logger_dict_config = yaml.load(fin, Loader=yaml.SafeLoader)
logging.config.dictConfig(logger_dict_config)
loggers = logging.getLogger(__name__)
