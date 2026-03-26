import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/yassine/robotics/CREATE3_TP2/install/create3_boundary'
