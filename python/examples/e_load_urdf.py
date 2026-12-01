#!/usr/bin/python
#
# Copyright 2020 Google LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import tds_data  # the data folder: a checkout's, or pip's pytinydiffsim_data
import pytinydiffsim as dp
urdf_parser = dp.TinyUrdfParser()
urdf_data = urdf_parser.load_urdf(tds_data.data_path("laikago", "laikago_toes_zup.urdf"))
print("robot_name=",urdf_data.robot_name)