#!/usr/bin/env python3

import numpy as np
import yaml
import os

# When no parameter file is provided (file_path == 'no_file'):

#     self.file_given = False.
#     self.file_content is never initialized.
#     Later, the code tries to access self.file_content, which raises the AttributeError.

# When a non-existent file is provided:

#     self.file_given = False.
#     Same issue: self.file_content is not set, but the code expects it to exist.

# The offending lines:

# self.default_params = self.file_content.get('controller_server').get('ros__parameters').get('FollowPath')

# This line assumes self.file_content exists and has a specific structure, which is not true if the file is missing or not provided.

class ParameterReader:

    def __init__(self, file_path, default_file_path, logger):
        self.logger = logger

        # Load provided file if it exists
        if file_path == 'no_file':
            self.file_given = False
            self.logger.info('Parameter "params_file" isn\'t given. The default parameters will be used.')
            self.file_content = {}
        elif not os.path.exists(file_path):
            self.file_given = False
            self.logger.warn('The given path to the parameter file doesn\'t exist. The default parameters will be used.')
            self.file_content = {}
            # Load default parameters
            with open(default_file_path, 'r') as stream:
                self.default_file_content = yaml.safe_load(stream)
                self.logger.info('Had to take parameter from default_params.yaml.')
            self.default_params = self.default_file_content.get('controller_server', {}).get('ros__parameters', {}).get('FollowPath', {})

        else:
            self.file_given = True
            with open(file_path, 'r') as stream:
                self.file_content = yaml.safe_load(stream)
                self.logger.info(f'Loading parameters from {file_path} successful.')
            self.params = self.file_content.get('controller_server', {}).get('ros__parameters', {}).get('FollowPath', {})

    # Retrieve parameters

    def get_param(self, param_name):
        if self.file_given and (param_name in self.params):
            self.logger.info(f'Loaded {param_name} from navigation_mpc.yaml.')
            return self.params.get(param_name)
        else:
            self.logger.info(f'Had to take parameter {param_name} from default_params.yaml.')
            return self.default_params.get(param_name)

    def get_controller_frequency(self):
        if self.file_given:
            return self.file_content.get('controller_server', {}).get('ros__parameters', {}).get('controller_frequency', None)
        return self.default_file_content.get('controller_server', {}).get('ros__parameters', {}).get('controller_frequency', None)
