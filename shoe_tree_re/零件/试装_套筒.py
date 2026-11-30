import sys; sys.path.insert(0,'.'); sys.path.insert(0,'../tools')
from step_check import load_parts
import importlib.util
spec=importlib.util.spec_from_file_location('tt','黑套筒.py'); tt=importlib.util.module_from_spec(spec); spec.loader.exec_module(tt)
shell=load_parts(sys.argv[1])[0][1]
s,_=tt.build()
tt.write([('黑壳_螺母侧_01',shell),('黑套筒',s)],'试装_01壳+套筒.step')
