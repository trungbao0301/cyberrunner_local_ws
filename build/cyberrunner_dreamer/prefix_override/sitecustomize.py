import sys
if sys.prefix == '/home/tbt589/micromamba/envs/cyberrunner_ros':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/tbt589/cyberrunner_local_ws/install/cyberrunner_dreamer'
