import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/bxnchxchi/4sem1/openArmRos_ws/install/CameraNode'
