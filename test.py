
import smplx_util

param = smplx_util.genDefaultParameters()

models = smplx_util.genModels()

param['betas'][0][3] = 2.0
param['betas'][0][3] = -2.0

param['betas'][0][3] = 0
param['betas'][0][2] = 4.0
param['betas'][0][2] = -4.0

out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)

mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)

di = DrawInterface()

out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
mesh.translate(fv(-1.4, 0, 0))
di.addObject(mesh)


for idx in range(8):
    param['betas'][0][idx] = 3.0
    out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
    mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
    mesh.translate(fv(1.4*idx, 0, 0))
    di.addObject(mesh)
    param['betas'][0][idx] = 0.0

from irsl_robots.hrp4c_model import HRP4C

./docker/irsl_docker_irsl_system/run.sh --no-gpu -w $(pwd) --image smplx
source /irsl_venv/bin/activate

def objective(param):
    <比較>

import numpy as np
from scipy.optimize import minimize

# 例: 2変数関数の最小化（勾配の定義は不要）
def objective(x):
    return (x[0] - 1.5) ** 2 + (x[1] + 2.0) ** 2 + 3.0

x0 = np.array([0.0, 0.0])

res_nm = minimize(objective, x0, method="Nelder-Mead")
res_pw = minimize(objective, x0, method="Powell")

print("Nelder-Mead:", res_nm.x, "最小値:", res_nm.fun)
print("Powell:     ", res_pw.x, "最小値:", res_pw.fun)

