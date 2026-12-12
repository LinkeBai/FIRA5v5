import importlib.util
import numpy as np
from pathlib import Path
s=importlib.util.spec_from_file_location('c','tools/auto_calib/auto_calib.py');c=importlib.util.module_from_spec(s);s.loader.exec_module(c)
assert c.auto_seed_priors(np.zeros((1200,1920),np.uint8),lambda x:None) is None
try:c.detect_frame(np.zeros((1200,1920,3),np.uint8),lambda x:None)
except RuntimeError:pass
else:raise AssertionError('blank frame accepted')
print('PASS: blank frame rejected; no invalid calibration bypass')
