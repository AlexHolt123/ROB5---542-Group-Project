import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/alexanderholt/Desktop/TactileHand/ROB5---542-Group-Project/ROB5-feature/TH_sensor_input/install/TH_sensor_input'
