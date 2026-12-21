import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/alfarrel/tugas_akhir/magang/install/Manipulator_Pro_Gripper_Parent_description'
