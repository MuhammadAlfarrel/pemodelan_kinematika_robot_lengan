import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/alfarrel/tugas_akhir/magang/install/manipulator_twin'
