# The synthetic_demo actuator package as numpy (the robot image has no torch), plus a torch reference step
# for models_node.py --check. Run with the motor-control conda env, from anywhere:
#   ~/miniconda3/envs/motor-control/bin/python convert_weights.py nssm_synthetic.npz nssm_ref.npz
import sys, json, numpy as np, torch
sys.path.insert(0, '/home/jcjcjc/Desktop/screamlab/six_leg_robot')
from actuator_model.package import load_package
pkg_dir = '/home/jcjcjc/Desktop/screamlab/six_leg_robot/actuator_model/models/synthetic_demo'
sd = torch.load(pkg_dir + '/weights.pt', map_location='cpu')
np.savez(sys.argv[1], **{k: v.numpy() for k, v in sd.items()})
print('keys:', sorted(sd.keys())[:6], '...', len(sd), 'tensors')
pkg = load_package(pkg_dir)
m = pkg.module
n = 24
g = torch.Generator().manual_seed(0)
args = [torch.randn(n, generator=g) * s for s in (0.3, 1.0)] + [torch.full((n,), 100.0), torch.full((n,), 5.0), torch.zeros(n)] + [torch.randn(n, generator=g) * s for s in (0.3, 1.0)]
st = m.initial_state(n)
with torch.no_grad():
    out, mot, st2 = m(*args, st)
np.savez(sys.argv[2], args=np.stack([a.numpy() for a in args]), out=out.numpy(), mot=mot.numpy(), st2=st2.numpy())
print('reference step saved; tau_output[:3] =', out[:3].numpy())
